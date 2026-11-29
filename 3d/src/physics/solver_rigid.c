/*
 * Rigid + modal dynamics, for bodies too stiff for the soft-body solver
 * to resolve at its step (at realistic sizes: almost every solid).
 *
 * Each rigid body has a centre of mass, an orientation, a velocity and
 * an angular velocity; its inertia comes from the same lumped node
 * masses the rest of the engine uses, so its kinetic energy matches the
 * nodes' exactly. Motion is integrated in substeps with XPBD rigid-body
 * dynamics (Mueller, Macklin, Chentanez, Jeschke, Kim: "Detailed Rigid
 * Body Simulation with Extended Position Based Dynamics", 2020):
 * positional contact constraints with generalized inverse masses,
 * static friction as a positional constraint, dynamic friction and
 * restitution in a velocity pass, and the gyroscopic term.
 *
 * Elasticity: the body's vibration modes are far above the step rate,
 * so each mode is quasi-static: q = phi^T f / omega^2 under the contact
 * forces of the step (uniform gravity does not deform a free body's
 * modes). The deflection is added when the nodes are written.
 *
 * The node arrays remain the state everything else reads (energy books,
 * heat, guard, sound): the rigid state is re-fitted from the nodes at
 * the start of each step (centre, polar decomposition, momentum) and
 * written back at the end.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "physics/modal.h"
#include "physics/solver.h"
#include "physics/thermal.h"

/* ---------------------------------------------------------------- */
/* Quaternions and helpers                                            */
/* ---------------------------------------------------------------- */

static Quat quat_normalize_safe(Quat q)
{
    float length = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);

    if (length <= 0.0f)
        return quat_identity();

    float inverse = 1.0f / length;

    return (Quat){q.x * inverse, q.y * inverse, q.z * inverse, q.w * inverse};
}

static Quat quat_conjugate(Quat q)
{
    return (Quat){-q.x, -q.y, -q.z, q.w};
}

static Mat3 quat_matrix(Quat q)
{
    return mat3_columns(quat_rotate(q, vec3(1, 0, 0)), quat_rotate(q, vec3(0, 1, 0)), quat_rotate(q, vec3(0, 0, 1)));
}

/* q <- q + 1/2 [w, 0] q (small rotation by the vector w). */
static Quat quat_add_rotation(Quat q, Vec3 w)
{
    Quat spin = {w.x, w.y, w.z, 0.0f};
    Quat d = quat_mul(spin, q);

    return quat_normalize_safe((Quat){q.x + 0.5f * d.x, q.y + 0.5f * d.y, q.z + 0.5f * d.z, q.w + 0.5f * d.w});
}

/* q <- exp(1/2 [w, 0]) q: exact rotation by the vector w (angle |w|). */
static Quat quat_rotate_exact(Quat q, Vec3 w)
{
    float angle = vec3_length(w);

    if (angle < 1.0e-12f)
        return q;

    float s = sinf(0.5f * angle) / angle;
    Quat r = {w.x * s, w.y * s, w.z * s, cosf(0.5f * angle)};

    return quat_normalize_safe(quat_mul(r, q));
}

/* Rotation vector of the relative rotation d (exact logarithm). */
static Vec3 quat_log(Quat d)
{
    if (d.w < 0.0f)
        d = (Quat){-d.x, -d.y, -d.z, -d.w};

    float s = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);

    if (s < 1.0e-12f)
        return vec3(2.0f * d.x, 2.0f * d.y, 2.0f * d.z);

    float angle = 2.0f * atan2f(s, d.w);

    return vec3_scale(vec3(d.x, d.y, d.z), angle / s);
}

/* Speed at which deep overlaps are pushed out, m/s. */
#define RIGID_MAX_DEPENETRATION 1.0f

static bool is_rigid(const PhysicsWorld *world, int body)
{
    return body >= 0 && world->bodies[body].dynamics == PHYSICS_DYNAMICS_RIGID;
}

static int contact_other_body(const PhysicsWorld *world, const PhysicsContact *c)
{
    return c->kind == PHYSICS_CONTACT_TRIANGLE ? world->triangleBody[c->triangle] : -1;
}

float physics_contact_soft_compliance(const PhysicsWorld *world, const PhysicsContact *c)
{
    int nodeBody = world->nodeBody[c->node];
    int other = contact_other_body(world, c);
    bool rigidNode = is_rigid(world, nodeBody);
    bool rigidOther = is_rigid(world, other);

    if (rigidNode == rigidOther || other < 0)
        return 0.0f;

    /* Local stiffness of the soft side: E times its element size. */
    int softBody = rigidNode ? other : nodeBody;
    const PhysicsBody *sb = &world->bodies[softBody];
    const PhysicsMaterial *m = physics_material_get(sb->material);
    double volume = 0.0;

    for (int t = sb->firstTet; t < sb->firstTet + sb->tetCount; ++t)
        volume += world->restVolumeReference[t];

    float size = cbrtf(6.0f * (float)(volume / (sb->tetCount > 0 ? sb->tetCount : 1)));

    return 1.0f / (m->youngModulus * size);
}

bool physics_contact_rigid_owned(const PhysicsWorld *world, const PhysicsContact *c)
{
    if (!is_rigid(world, world->nodeBody[c->node]))
        return false;

    int other = contact_other_body(world, c);

    return other < 0 || is_rigid(world, other);
}

/*
 * World inverse inertia R I^-1 R^T, cached per body and refreshed once
 * per substep (the orientation moves little within one substep's
 * contact solve).
 */
static Mat3 cachedInverseInertia[PHYSICS_MAX_BODIES];

static Mat3 compute_inverse_inertia(const PhysicsRigidState *r)
{
    Mat3 rotation = quat_matrix(r->orientation);

    return mat3_mul(mat3_mul(rotation, r->inverseInertia), mat3_transpose(rotation));
}

static void refresh_inertia(const PhysicsWorld *world, int body)
{
    cachedInverseInertia[body] = compute_inverse_inertia(&world->rigid[body]);
}

static Mat3 world_inverse_inertia_of(const PhysicsWorld *world, int body)
{
    (void)world;
    return cachedInverseInertia[body];
}

/* ---------------------------------------------------------------- */
/* Fit from nodes / write to nodes                                    */
/* ---------------------------------------------------------------- */

static void fit_from_nodes(PhysicsWorld *world, int body)
{
    const PhysicsBody *b = &world->bodies[body];
    PhysicsRigidState *r = &world->rigid[body];

    /*
     * Sums in double: ~1000 node velocities of order |w r| summed in
     * float drift the centre's velocity by ~1e-5 m/s per step.
     */
    double c[3] = {0, 0, 0}, v[3] = {0, 0, 0}, total = 0.0;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        double m = world->mass[i];

        c[0] += m * world->position[i].x; c[1] += m * world->position[i].y; c[2] += m * world->position[i].z;
        v[0] += m * world->velocity[i].x; v[1] += m * world->velocity[i].y; v[2] += m * world->velocity[i].z;
        total += m;
    }

    Vec3 centre = vec3((float)(c[0] / total), (float)(c[1] / total), (float)(c[2] / total));
    Vec3 velocity = vec3((float)(v[0] / total), (float)(v[1] / total), (float)(v[2] / total));

    /*
     * Orientation: the rotation part of A = sum m (x - c) X^T, by the
     * robust iteration of Mueller, Bender, Chentanez, Macklin (2016),
     * warm-started from the previous orientation. Thin bodies (a 3 mm
     * sheet) make A nearly rank 2; a polar decomposition by Newton
     * iteration then loses the rotation about the thin axis (or returns
     * a reflection), and the sheet's rotation went wrong.
     */
    Mat3 a = mat3_zero();

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        a = mat3_add(a, mat3_scale(mat3_outer(vec3_sub(world->position[i], centre), world->restOffset[i]),
                                   world->mass[i]));

    Vec3 a0 = mat3_column(a, 0), a1 = mat3_column(a, 1), a2 = mat3_column(a, 2);
    Quat q = r->orientation;

    for (int iteration = 0; iteration < 30; ++iteration)
    {
        Vec3 r0 = quat_rotate(q, vec3(1, 0, 0));
        Vec3 r1 = quat_rotate(q, vec3(0, 1, 0));
        Vec3 r2 = quat_rotate(q, vec3(0, 0, 1));

        Vec3 torque = vec3_add(vec3_add(vec3_cross(r0, a0), vec3_cross(r1, a1)), vec3_cross(r2, a2));
        float align = fabsf(vec3_dot(r0, a0) + vec3_dot(r1, a1) + vec3_dot(r2, a2)) + 1.0e-12f;
        Vec3 omega = vec3_scale(torque, 1.0f / align);
        float angle = vec3_length(omega);

        if (angle < 1.0e-9f)
            break;

        q = quat_rotate_exact(q, omega);
    }

    r->centre = centre;
    r->velocity = velocity;
    r->orientation = q;

    /* Angular velocity from the angular momentum. */
    double l[3] = {0, 0, 0};

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        Vec3 term = vec3_scale(vec3_cross(vec3_sub(world->position[i], centre), vec3_sub(world->velocity[i], velocity)),
                               world->mass[i]);

        l[0] += term.x; l[1] += term.y; l[2] += term.z;
    }

    Vec3 momentum = vec3((float)l[0], (float)l[1], (float)l[2]);

    r->angularVelocity = mat3_mul_vec(compute_inverse_inertia(r), momentum);
}

/* Body-frame offset of a node including thermal expansion and modal deflection. */
static Vec3 node_offset(const PhysicsWorld *world, int body, int node, float expansion)
{
    const PhysicsRigidState *r = &world->rigid[body];
    Vec3 offset = vec3_scale(world->restOffset[node], expansion);
    int local = node - world->bodies[body].firstNode;

    for (int m = 0; m < r->modeCount; ++m)
    {
        const float *phi = &r->shape[m][3 * local];
        offset = vec3_madd(offset, vec3(phi[0], phi[1], phi[2]), r->modal[m]);
    }

    return offset;
}

static float body_expansion(const PhysicsWorld *world, int body)
{
    if (!world->thermal.enabled)
        return 1.0f;

    const PhysicsMaterial *m = physics_material_get(world->bodies[body].material);
    float temperature = physics_thermal_body_temperature(world, body);

    return 1.0f + m->thermalExpansion * (temperature - world->thermal.ambient);
}

void physics_rigid_write_nodes(PhysicsWorld *world)
{
    for (int body = 0; body < world->bodyCount; ++body)
    {
        if (!is_rigid(world, body))
            continue;

        const PhysicsBody *b = &world->bodies[body];
        const PhysicsRigidState *r = &world->rigid[body];
        Mat3 rotation = quat_matrix(r->orientation);
        float expansion = body_expansion(world, body);

        for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        {
            Vec3 arm = mat3_mul_vec(rotation, node_offset(world, body, i, expansion));

            world->position[i] = vec3_add(r->centre, arm);
            world->velocity[i] = vec3_add(r->velocity, vec3_cross(r->angularVelocity, arm));
        }
    }
}

/* ---------------------------------------------------------------- */
/* Dynamics selection                                                 */
/* ---------------------------------------------------------------- */

static void init_rigid(PhysicsWorld *world, int body)
{
    const PhysicsBody *b = &world->bodies[body];
    PhysicsRigidState *r = &world->rigid[body];

    memset(r, 0, sizeof(*r));
    r->orientation = quat_identity();

    /* Inertia about the centre, rest frame, from the lumped masses. */
    Mat3 inertia = mat3_zero();

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        Vec3 x = world->restOffset[i];
        Mat3 term = mat3_add(mat3_scale(mat3_identity(), vec3_dot(x, x)), mat3_scale(mat3_outer(x, x), -1.0f));

        inertia = mat3_add(inertia, mat3_scale(term, world->mass[i]));
    }

    r->inertia = inertia;
    r->inverseInertia = mat3_inverse(inertia);

    /* The lowest vibration modes, for quasi-static deflection. */
    const BodyModes *modes = physics_world_body_modes(world, body);

    if (modes != NULL)
        for (int m = 0; m < modes->modeCount && r->modeCount < PHYSICS_RIGID_MODES; ++m)
        {
            float omega = 2.0f * 3.14159265f * modes->frequency[m];

            r->omegaSquared[r->modeCount] = omega * omega;
            r->shape[r->modeCount] = modes->shape[m];
            r->modeCount++;
        }

    fit_from_nodes(world, body);
}

void physics_rigid_resolve(PhysicsWorld *world)
{
    for (int body = 0; body < world->bodyCount; ++body)
    {
        PhysicsBody *b = &world->bodies[body];

        PhysicsDynamics wanted = b->requested == PHYSICS_DYNAMICS_AUTO
            ? physics_world_auto_dynamics(world, body)
            : b->requested;

        if (wanted == PHYSICS_DYNAMICS_RIGID && b->dynamics != PHYSICS_DYNAMICS_RIGID)
        {
            b->dynamics = PHYSICS_DYNAMICS_RIGID;
            init_rigid(world, body);
        }
        else if (wanted != PHYSICS_DYNAMICS_RIGID)
        {
            b->dynamics = PHYSICS_DYNAMICS_SOFT;
        }
    }
}

bool physics_world_has_dynamics(const PhysicsWorld *world, PhysicsDynamics dynamics)
{
    for (int body = 0; body < world->bodyCount; ++body)
        if (world->bodies[body].dynamics == dynamics)
            return true;

    return false;
}

/* ---------------------------------------------------------------- */
/* Substepped XPBD rigid dynamics                                     */
/* ---------------------------------------------------------------- */

typedef struct
{
    int index;              /* in world->contacts                       */
    int bodyA;              /* the node's body, -1 = soft (fixed point) */
    int bodyB;              /* the triangle's body, -1 = wall or soft   */

    /*
     * Soft partners are fixed points for the rigid step, behind a
     * compliance from the soft material's local stiffness (the soft
     * solver then deforms the soft body around the rigid one).
     */
    bool softA;
    bool softB;
    Vec3 fixedA;            /* soft node position                       */
    Vec3 fixedB;            /* soft triangle anchor (with thickness)    */
    float compliance;       /* m/N, 0 = hard                            */

    Vec3 restA;             /* node, rest frame of A                    */
    Vec3 restB;             /* anchor, rest frame of B                  */
    Vec3 normalB;           /* contact normal, rest frame of B          */
    float wall;             /* plane: n . x at the wall                 */

    float lambda;           /* normal, this substep                     */
    float lambdaSum;        /* over the step                            */
    float normalVelocity;   /* before the substep's position solve      */
    float slipSum;
    float frictionWork;     /* J over the step                          */
    bool touched;

} RigidContact;

static RigidContact *contacts;
static int contactCapacity;

static Vec3 point_a(const PhysicsWorld *world, const RigidContact *c, Vec3 *arm)
{
    if (c->softA)
    {
        *arm = vec3(0, 0, 0);
        return c->fixedA;
    }

    const PhysicsRigidState *r = &world->rigid[c->bodyA];

    *arm = quat_rotate(r->orientation, c->restA);

    return vec3_add(r->centre, *arm);
}

static Vec3 point_b(const PhysicsWorld *world, const RigidContact *c, Vec3 pointA, Vec3 *arm, Vec3 *normal)
{
    if (c->softB)
    {
        *arm = vec3(0, 0, 0);
        *normal = c->normalB;
        return c->fixedB;
    }

    if (c->bodyB < 0)
    {
        *arm = vec3(0, 0, 0);
        *normal = c->normalB;

        /* Projection of the node onto the wall plane. */
        return vec3_madd(pointA, c->normalB, c->wall - vec3_dot(pointA, c->normalB));
    }

    const PhysicsRigidState *r = &world->rigid[c->bodyB];

    *arm = quat_rotate(r->orientation, c->restB);
    *normal = quat_rotate(r->orientation, c->normalB);

    return vec3_add(r->centre, *arm);
}

/* Generalized inverse mass of a body for an impulse along `direction` at `arm`. */
static float generalized_inverse_mass(const PhysicsWorld *world, int body, Vec3 arm, Vec3 direction)
{
    if (body < 0)
        return 0.0f;

    Vec3 rn = vec3_cross(arm, direction);

    return 1.0f / world->bodies[body].mass + vec3_dot(rn, mat3_mul_vec(world_inverse_inertia_of(world, body), rn));
}

static void apply_position_impulse(PhysicsWorld *world, int body, Vec3 arm, Vec3 impulse)
{
    if (body < 0)
        return;

    PhysicsRigidState *r = &world->rigid[body];

    r->centre = vec3_madd(r->centre, impulse, 1.0f / world->bodies[body].mass);
    r->orientation = quat_add_rotation(r->orientation, mat3_mul_vec(world_inverse_inertia_of(world, body), vec3_cross(arm, impulse)));
}

static void apply_velocity_impulse(PhysicsWorld *world, int body, Vec3 arm, Vec3 impulse)
{
    if (body < 0)
        return;

    PhysicsRigidState *r = &world->rigid[body];

    r->velocity = vec3_madd(r->velocity, impulse, 1.0f / world->bodies[body].mass);
    r->angularVelocity = vec3_add(r->angularVelocity,
                                  mat3_mul_vec(world_inverse_inertia_of(world, body), vec3_cross(arm, impulse)));
}

static Vec3 point_velocity(const PhysicsWorld *world, int body, Vec3 arm)
{
    if (body < 0)
        return vec3(0, 0, 0);

    const PhysicsRigidState *r = &world->rigid[body];

    return vec3_add(r->velocity, vec3_cross(r->angularVelocity, arm));
}

static void gather_contacts(PhysicsWorld *world, int *count)
{
    *count = 0;

    if (world->contactCount > contactCapacity)
    {
        int capacity = world->contactCount * 2;
        RigidContact *grown = realloc(contacts, sizeof(RigidContact) * (size_t)capacity);

        if (grown == NULL)
            return;

        contacts = grown;
        contactCapacity = capacity;
    }

    for (int i = 0; i < world->contactCount; ++i)
    {
        PhysicsContact *pc = &world->contacts[i];

        int nodeBody = world->nodeBody[pc->node];
        int other = contact_other_body(world, pc);
        bool rigidNode = is_rigid(world, nodeBody);
        bool rigidOther = is_rigid(world, other);

        /* Soft against soft (or soft against a wall) is the soft solver's alone. */
        if (!rigidNode && !rigidOther)
            continue;

        RigidContact *c = &contacts[(*count)++];

        memset(c, 0, sizeof(*c));
        c->index = i;
        c->bodyA = rigidNode ? nodeBody : -1;
        c->bodyB = rigidOther ? other : -1;
        c->softA = !rigidNode;
        c->softB = !rigidOther && other >= 0;

        if (c->softA || c->softB)
            c->compliance = physics_contact_soft_compliance(world, pc);

        if (c->softA)
        {
            c->fixedA = world->position[pc->node];
        }
        else
        {
            const PhysicsRigidState *ra = &world->rigid[c->bodyA];

            c->restA = quat_rotate(quat_conjugate(ra->orientation), vec3_sub(world->position[pc->node], ra->centre));
        }

        if (other < 0)
        {
            c->normalB = pc->normal;
            c->wall = vec3_dot(pc->normal, pc->normal.x + pc->normal.y + pc->normal.z > 0.0f
                                               ? world->boundsMin : world->boundsMax) +
                      world->settings.contactThickness;
            continue;
        }

        const int *t = world->triangles[pc->triangle];
        Vec3 anchor = vec3(0, 0, 0);

        for (int k = 0; k < 3; ++k)
            anchor = vec3_madd(anchor, world->position[t[k]], pc->bary[k]);

        /* The anchor sits `thickness` in front of the surface. */
        anchor = vec3_madd(anchor, pc->normal, world->settings.contactThickness);

        if (c->softB)
        {
            c->fixedB = anchor;
            c->normalB = pc->normal;
        }
        else
        {
            const PhysicsRigidState *rb = &world->rigid[c->bodyB];
            Quat inverse = quat_conjugate(rb->orientation);

            c->restB = quat_rotate(inverse, vec3_sub(anchor, rb->centre));
            c->normalB = quat_rotate(inverse, pc->normal);
        }
    }
}

static void solve_positions(PhysicsWorld *world, RigidContact *list, int count, const Vec3 *startA,
                            const Vec3 *startB, float h)
{
    for (int k = 0; k < count; ++k)
    {
        RigidContact *c = &list[k];
        PhysicsContact *pc = &world->contacts[c->index];
        Vec3 armA, armB, normal;
        Vec3 pa = point_a(world, c, &armA);
        Vec3 pb = point_b(world, c, pa, &armB, &normal);

        float gap = vec3_dot(vec3_sub(pa, pb), normal);

        c->lambda = 0.0f;

        if (gap >= 0.0f)
            continue;

        float w = generalized_inverse_mass(world, c->bodyA, armA, normal) +
                  generalized_inverse_mass(world, c->bodyB, armB, normal);

        if (w <= 0.0f)
            continue;

        /*
         * Overlap beyond the contact margin is pushed out at most at
         * RIGID_MAX_DEPENETRATION (a deep overlap found late, through
         * a thin wall or a fast rotation, would otherwise turn into a
         * violent velocity); touching contacts are corrected fully.
         */
        float depth = -gap;
        float limit = RIGID_MAX_DEPENETRATION * h + world->settings.contactThickness;

        if (depth > limit)
            depth = limit;

        /* XPBD compliance (soft partners): alpha~ = alpha / h^2. */
        float lambda = depth / (w + c->compliance / (h * h));

        apply_position_impulse(world, c->bodyA, armA, vec3_scale(normal, lambda));
        apply_position_impulse(world, c->bodyB, armB, vec3_scale(normal, -lambda));

        c->lambda = lambda;
        c->touched = true;

        /* Static friction: undo the tangential motion of the contact points while it holds. */
        if (!world->settings.friction)
            continue;

        pa = point_a(world, c, &armA);
        pb = point_b(world, c, pa, &armB, &normal);

        Vec3 motion = vec3_sub(vec3_sub(pa, startA[k]), vec3_sub(pb, startB[k]));
        Vec3 tangential = vec3_sub(motion, vec3_scale(normal, vec3_dot(motion, normal)));
        float slide = vec3_length(tangential);

        if (slide <= 1.0e-9f || slide > pc->staticFriction * lambda * w)
            continue;

        Vec3 direction = vec3_scale(tangential, 1.0f / slide);
        float wt = generalized_inverse_mass(world, c->bodyA, armA, direction) +
                   generalized_inverse_mass(world, c->bodyB, armB, direction);

        if (wt <= 0.0f)
            continue;

        float lambdaT = slide / wt;

        apply_position_impulse(world, c->bodyA, armA, vec3_scale(direction, -lambdaT));
        apply_position_impulse(world, c->bodyB, armB, vec3_scale(direction, lambdaT));
    }
}

static void solve_velocities(PhysicsWorld *world, RigidContact *list, int count, float h)
{
    float gravity = vec3_length(world->gravity);

    for (int k = 0; k < count; ++k)
    {
        RigidContact *c = &list[k];
        PhysicsContact *pc = &world->contacts[c->index];

        if (c->lambda <= 0.0f)
            continue;

        Vec3 armA, armB, normal;
        Vec3 pa = point_a(world, c, &armA);

        point_b(world, c, pa, &armB, &normal);

        Vec3 relative = vec3_sub(point_velocity(world, c->bodyA, armA), point_velocity(world, c->bodyB, armB));
        float vn = vec3_dot(relative, normal);
        Vec3 vt = vec3_sub(relative, vec3_scale(normal, vn));
        float slip = vec3_length(vt);

        Vec3 change = vec3(0, 0, 0);

        /*
         * Dynamic friction: the tangential impulse is at most mu_k times
         * the normal one (lambda / h over the substep), i.e. a change of
         * slip speed of at most mu_k (lambda / h) w_t.
         */
        if (world->settings.friction && slip > 1.0e-9f)
        {
            Vec3 tangent = vec3_scale(vt, 1.0f / slip);
            float wt = generalized_inverse_mass(world, c->bodyA, armA, tangent) +
                       generalized_inverse_mass(world, c->bodyB, armB, tangent);
            float limit = pc->kineticFriction * (c->lambda / h) * wt;
            float reduction = fminf(limit, slip);

            change = vec3_scale(vt, -reduction / slip);
            c->frictionWork += pc->kineticFriction * (c->lambda / h) * slip * h * (reduction / slip);
        }

        c->slipSum += slip;

        /* Restitution (none for slow, resting contacts: |vn| < 2 g h). */
        float restitution = world->settings.restitution ? pc->restitution : 0.0f;

        /* Soft partners bounce through their own elasticity (the compliance). */
        if (fabsf(c->normalVelocity) <= 2.0f * gravity * h || c->softA || c->softB)
            restitution = 0.0f;

        float target = fmaxf(-restitution * c->normalVelocity, 0.0f);

        change = vec3_madd(change, normal, target - vn);

        float magnitude = vec3_length(change);

        if (magnitude <= 1.0e-9f)
            continue;

        Vec3 direction = vec3_scale(change, 1.0f / magnitude);
        float w = generalized_inverse_mass(world, c->bodyA, armA, direction) +
                  generalized_inverse_mass(world, c->bodyB, armB, direction);

        if (w <= 0.0f)
            continue;

        Vec3 impulse = vec3_scale(change, 1.0f / w);

        apply_velocity_impulse(world, c->bodyA, armA, impulse);
        apply_velocity_impulse(world, c->bodyB, armB, vec3_neg(impulse));
    }
}

/* Drag spring on a rigid body: compliant positional constraint plus damping. */
static void solve_drag(PhysicsWorld *world, float h, bool velocities)
{
    if (!world->drag.active || !is_rigid(world, world->drag.body))
        return;

    int body = world->drag.body;
    PhysicsRigidState *r = &world->rigid[body];
    const int *t = world->triangles[world->drag.triangle];
    Vec3 rest = vec3(0, 0, 0);

    for (int k = 0; k < 3; ++k)
        rest = vec3_madd(rest, world->restOffset[t[k]], world->drag.bary[k]);

    Vec3 arm = quat_rotate(r->orientation, rest);
    Vec3 point = vec3_add(r->centre, arm);

    if (!velocities)
    {
        Vec3 offset = vec3_sub(point, world->drag.target);
        float distance = vec3_length(offset);

        if (distance <= 1.0e-9f || world->drag.stiffness <= 0.0f)
            return;

        Vec3 direction = vec3_scale(offset, 1.0f / distance);
        float w = generalized_inverse_mass(world, body, arm, direction);
        float compliance = 1.0f / (world->drag.stiffness * h * h);

        apply_position_impulse(world, body, arm, vec3_scale(direction, -distance / (w + compliance)));
        return;
    }

    Vec3 velocity = point_velocity(world, body, arm);
    float speed = vec3_length(velocity);

    if (speed <= 1.0e-9f)
        return;

    Vec3 direction = vec3_scale(velocity, 1.0f / speed);
    float w = generalized_inverse_mass(world, body, arm, direction);
    float fraction = fminf(world->drag.damping * h * w, 1.0f);

    apply_velocity_impulse(world, body, arm, vec3_scale(direction, -fraction * speed / w));
}

void physics_rigid_step(PhysicsWorld *world, float dt)
{
    for (int body = 0; body < world->bodyCount; ++body)
        if (is_rigid(world, body))
            fit_from_nodes(world, body);

    int count = 0;

    gather_contacts(world, &count);

    for (int i = 0; i < world->contactCount; ++i)
        if (physics_contact_rigid_owned(world, &world->contacts[i]))
        {
            world->contacts[i].active = false;
            world->contacts[i].normalForce = 0.0f;
            world->contacts[i].slipSpeed = 0.0f;
            world->contacts[i].frictionPower = 0.0f;
        }

    int substeps = world->settings.rigidSubsteps > 0 ? world->settings.rigidSubsteps : 1;
    float h = dt / (float)substeps;

    Vec3 previousCentre[PHYSICS_MAX_BODIES];
    Quat previousOrientation[PHYSICS_MAX_BODIES];

    Vec3 *startA = malloc(sizeof(Vec3) * (size_t)(count > 0 ? count : 1));
    Vec3 *startB = malloc(sizeof(Vec3) * (size_t)(count > 0 ? count : 1));

    if (startA == NULL || startB == NULL)
    {
        free(startA);
        free(startB);
        return;
    }

    for (int s = 0; s < substeps; ++s)
    {
        /* Normal velocities before the solve (for restitution) and the contact points' start. */
        for (int k = 0; k < count; ++k)
        {
            RigidContact *c = &contacts[k];
            Vec3 armA, armB, normal;
            Vec3 pa = point_a(world, c, &armA);
            Vec3 pb = point_b(world, c, pa, &armB, &normal);

            c->normalVelocity = vec3_dot(vec3_sub(point_velocity(world, c->bodyA, armA),
                                                  point_velocity(world, c->bodyB, armB)), normal);
            startA[k] = pa;
            startB[k] = pb;
        }

        for (int body = 0; body < world->bodyCount; ++body)
        {
            if (!is_rigid(world, body))
                continue;

            PhysicsRigidState *r = &world->rigid[body];

            previousCentre[body] = r->centre;
            previousOrientation[body] = r->orientation;

            /* External: gravity, reactions from soft bodies (spread over the step). */
            r->velocity = vec3_madd(r->velocity, world->gravity, h);
            r->velocity = vec3_madd(r->velocity, r->pendingImpulse, 1.0f / (world->bodies[body].mass * (float)substeps));

            /* Reactions from soft bodies (angular part), spread over the step. */
            r->angularVelocity = vec3_add(r->angularVelocity,
                                          mat3_mul_vec(compute_inverse_inertia(r),
                                                       vec3_scale(r->pendingAngularImpulse, 1.0f / (float)substeps)));

            /*
             * Gyroscopic term, Euler's equations in the body frame,
             * I dw/dt = -w x I w, by the implicit midpoint rule: it
             * conserves both kinetic energy and |L| (quadratic
             * invariants) for free rotation; explicit updates drift.
             */
            Mat3 rotation = quat_matrix(r->orientation);
            Vec3 spin = mat3_mul_vec(mat3_transpose(rotation), r->angularVelocity);
            Vec3 next = spin;

            for (int iteration = 0; iteration < 6; ++iteration)
            {
                Vec3 mid = vec3_scale(vec3_add(spin, next), 0.5f);
                Vec3 torque = vec3_cross(mid, mat3_mul_vec(r->inertia, mid));

                next = vec3_sub(spin, vec3_scale(mat3_mul_vec(r->inverseInertia, torque), h));
            }

            r->angularVelocity = mat3_mul_vec(rotation, next);

            r->centre = vec3_madd(r->centre, r->velocity, h);
            r->orientation = quat_rotate_exact(r->orientation, vec3_scale(r->angularVelocity, h));
            refresh_inertia(world, body);
        }

        solve_positions(world, contacts, count, startA, startB, h);
        solve_drag(world, h, false);

        for (int body = 0; body < world->bodyCount; ++body)
        {
            if (!is_rigid(world, body))
                continue;

            PhysicsRigidState *r = &world->rigid[body];

            r->velocity = vec3_scale(vec3_sub(r->centre, previousCentre[body]), 1.0f / h);

            Quat d = quat_mul(r->orientation, quat_conjugate(previousOrientation[body]));

            r->angularVelocity = vec3_scale(quat_log(d), 1.0f / h);
        }

        solve_velocities(world, contacts, count, h);
        solve_drag(world, h, true);

        for (int k = 0; k < count; ++k)
            contacts[k].lambdaSum += contacts[k].lambda;
    }

    free(startA);
    free(startB);

    for (int body = 0; body < world->bodyCount; ++body)
        if (is_rigid(world, body))
        {
            world->rigid[body].pendingImpulse = vec3(0, 0, 0);
            world->rigid[body].pendingAngularImpulse = vec3(0, 0, 0);
        }

    /* Results for heat and sound: mean force, mean slip, friction work. */
    for (int k = 0; k < count; ++k)
    {
        RigidContact *c = &contacts[k];
        PhysicsContact *pc = &world->contacts[c->index];

        pc->active = c->touched;
        pc->normalForce = c->lambdaSum / (h * h * (float)substeps);
        pc->slipSpeed = c->slipSum / (float)substeps;
        pc->frictionPower = c->frictionWork / dt;
    }

    physics_rigid_update_deflection(world);
    physics_rigid_write_nodes(world);
}

/*
 * Quasi-static modal deflection from the step's contact forces, in each
 * body's rest frame: q_m = sum_i phi_m(i) . f_i / omega_m^2.
 */
void physics_rigid_update_deflection(PhysicsWorld *world)
{
    for (int body = 0; body < world->bodyCount; ++body)
        if (is_rigid(world, body))
            for (int m = 0; m < world->rigid[body].modeCount; ++m)
                world->rigid[body].modal[m] = 0.0f;

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        if (!c->active || c->normalForce <= 0.0f)
            continue;

        for (int side = 0; side < 2; ++side)
        {
            int body = side == 0 ? world->nodeBody[c->node] : contact_other_body(world, c);

            if (!is_rigid(world, body))
                continue;

            PhysicsRigidState *r = &world->rigid[body];
            Vec3 force = quat_rotate(quat_conjugate(r->orientation),
                                     vec3_scale(c->normal, side == 0 ? c->normalForce : -c->normalForce));
            int first = world->bodies[body].firstNode;

            for (int m = 0; m < r->modeCount; ++m)
            {
                float work;

                if (side == 0)
                {
                    const float *phi = &r->shape[m][3 * (c->node - first)];
                    work = phi[0] * force.x + phi[1] * force.y + phi[2] * force.z;
                }
                else
                {
                    work = 0.0f;

                    for (int k = 0; k < 3; ++k)
                    {
                        const float *phi = &r->shape[m][3 * (world->triangles[c->triangle][k] - first)];
                        work += c->bary[k] * (phi[0] * force.x + phi[1] * force.y + phi[2] * force.z);
                    }
                }

                r->modal[m] += work / r->omegaSquared[m];
            }
        }
    }
}

/*
 * After the soft solver: soft bodies pushed on rigid ones through
 * contacts the soft solver owned; their reactions act on the rigid
 * bodies during the next step (explicit coupling, one step late).
 */
void physics_rigid_collect_reactions(PhysicsWorld *world, float dt)
{
    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        if (!c->active || c->normalForce <= 0.0f || physics_contact_rigid_owned(world, c))
            continue;

        int nodeBody = world->nodeBody[c->node];
        int other = contact_other_body(world, c);

        if (is_rigid(world, nodeBody))
        {
            PhysicsRigidState *r = &world->rigid[nodeBody];
            Vec3 impulse = vec3_scale(c->normal, c->normalForce * dt);

            r->pendingImpulse = vec3_add(r->pendingImpulse, impulse);
            r->pendingAngularImpulse = vec3_add(r->pendingAngularImpulse,
                                                vec3_cross(vec3_sub(world->position[c->node], r->centre), impulse));
        }
        else if (is_rigid(world, other))
        {
            PhysicsRigidState *r = &world->rigid[other];
            Vec3 impulse = vec3_scale(c->normal, -c->normalForce * dt);
            Vec3 point = physics_contact_anchor(world, world->position, c);

            r->pendingImpulse = vec3_add(r->pendingImpulse, impulse);
            r->pendingAngularImpulse = vec3_add(r->pendingAngularImpulse,
                                                vec3_cross(vec3_sub(point, r->centre), impulse));
        }
    }
}
