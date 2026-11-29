/*
 * XPBD solver with Neo-Hookean FEM ("small steps").
 *
 * Each tetrahedron is one XPBD energy constraint whose potential is
 * exactly its stable Neo-Hookean strain energy (see solve_tet).
 * Damping: XPBD stiffness-proportional damping (beta from the loss
 * factor). Small steps (Macklin et al. 2019): many substeps with a
 * single constraint pass each, which converges faster and conserves
 * energy better than few steps with many iterations.
 *
 * Contacts: position-level non-penetration and static friction,
 * velocity-level dynamic friction and restitution (Macklin et al.
 * 2020, "Detailed Rigid Body Simulation with Extended Position Based
 * Dynamics").
 *
 * Energy: unconverged Gauss-Seidel projections can create energy at
 * impacts; the world's energy guard (physics_world_step) projects such
 * steps back onto the starting energy level.
 */

#include "physics/solver.h"

#include <stdlib.h>

#include "physics/incremental.h"
#include "physics/neohookean.h"
#include <string.h>

typedef struct
{
    PhysicsSolver base;

    int nodeCapacity;
    Vec3 *substepStart;         /* positions at the substep start     */
    Vec3 *velocityBefore;       /* velocities at the substep start    */

    int contactCapacity;
    float *normalLambda;        /* per contact, this substep          */
    float *forceSum;            /* accumulated over the step          */
    float *slipSum;
    float *frictionWork;        /* J over the step                    */

} XpbdSolver;

static bool ensure(void **array, int *capacity, int needed, size_t size)
{
    if (needed <= *capacity)
        return true;

    int newCapacity = *capacity > 0 ? *capacity : 256;

    while (newCapacity < needed)
        newCapacity *= 2;

    void *resized = realloc(*array, size * (size_t)newCapacity);

    if (resized == NULL)
        return false;

    *array = resized;
    *capacity = newCapacity;

    return true;
}

/* Grows the per-node and per-contact buffers together. */
static bool reserve_buffers(XpbdSolver *solver, int nodes, int contacts)
{
    int capacity = solver->nodeCapacity;

    if (!ensure((void **)&solver->substepStart, &capacity, nodes, sizeof(Vec3)))
        return false;

    capacity = solver->nodeCapacity;

    if (!ensure((void **)&solver->velocityBefore, &capacity, nodes, sizeof(Vec3)))
        return false;

    solver->nodeCapacity = capacity;

    capacity = solver->contactCapacity;
    if (!ensure((void **)&solver->normalLambda, &capacity, contacts, sizeof(float)))
        return false;

    capacity = solver->contactCapacity;
    if (!ensure((void **)&solver->forceSum, &capacity, contacts, sizeof(float)))
        return false;

    capacity = solver->contactCapacity;
    if (!ensure((void **)&solver->slipSum, &capacity, contacts, sizeof(float)))
        return false;

    capacity = solver->contactCapacity;
    if (!ensure((void **)&solver->frictionWork, &capacity, contacts, sizeof(float)))
        return false;

    solver->contactCapacity = capacity;

    return true;
}

/*
 * Energy constraint of a tetrahedron (XPBD for any hyperelastic
 * energy): C = sqrt(2 V Psi(F)), compliance 1, so that the XPBD
 * potential C^2 / (2 alpha) is exactly the element's strain energy.
 * C is zero at rest (no self-stress to balance), its gradient is
 * V P b_k / C, and it stays well posed for any stiffness: soft
 * materials move dynamically, metal-like ones are projected rigidly.
 * (Splitting Neo-Hookean into a hydrostatic and a deviatoric
 * constraint, Macklin & Mueller 2021, needs a coupled solve that
 * becomes singular at metal stiffness.)
 */
static void solve_tet(
    PhysicsWorld *world,
    XpbdSolver *solver,
    int t,
    float mu,
    float lambda,
    float beta,
    float h
)
{
    const int *v = world->tets[t];
    float volume = world->restVolume[t];

    Mat3 F = physics_world_deformation(world, world->position, t);

    float energy = volume * neohookean_energy(F, mu, lambda);

    if (!(energy > 1.0e-12f))
        return;

    float c = sqrtf(2.0f * energy);

    Vec3 b[4];

    physics_tet_shape_gradients(world, t, b);

    Mat3 P = neohookean_stress(F, mu, lambda);

    Vec3 gradient[4];
    float weightSum = 0.0f;
    float rate = 0.0f;

    for (int k = 0; k < 4; ++k)
    {
        gradient[k] = vec3_scale(mat3_mul_vec(P, b[k]), volume / c);
        weightSum += world->inverseMass[v[k]] * vec3_dot(gradient[k], gradient[k]);
        rate += vec3_dot(gradient[k], vec3_sub(world->position[v[k]], solver->substepStart[v[k]]));
    }

    /* Compliance 1 (energy units); damping gamma = alpha beta / h. */
    float alpha = 1.0f / (h * h);
    float gamma = beta / h;

    float denominator = (1.0f + gamma) * weightSum + alpha;

    if (!(denominator > 0.0f))
        return;

    float deltaLambda = (-c - gamma * rate) / denominator;

    for (int k = 0; k < 4; ++k)
        world->position[v[k]] = vec3_madd(world->position[v[k]], gradient[k],
                                          world->inverseMass[v[k]] * deltaLambda);
}

static void solve_elements(PhysicsWorld *world, XpbdSolver *solver, float h)
{
    /* Rigid bodies are moved by the rigid solver (their nodes are fixed here). */
    for (int b = 0; b < world->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];

        if (body->dynamics == PHYSICS_DYNAMICS_RIGID)
            continue;

        for (int t = body->firstTet; t < body->firstTet + body->tetCount; ++t)
            solve_tet(world, solver, t, world->tetMu[t], world->tetLambda[t], world->tetBeta[t], h);
    }
}

/* Inverse-mass weighted correction of the node and its anchor. */
static float contact_weight(const PhysicsWorld *world, const PhysicsContact *c)
{
    float w = world->inverseMass[c->node];

    if (c->kind == PHYSICS_CONTACT_TRIANGLE)
    {
        const int *t = world->triangles[c->triangle];

        for (int k = 0; k < 3; ++k)
            w += c->bary[k] * c->bary[k] * world->inverseMass[t[k]];
    }

    return w;
}

static void move_contact(PhysicsWorld *world, const PhysicsContact *c, Vec3 correction, float weight)
{
    /* correction is the change of (node - anchor) to apply. */
    world->position[c->node] = vec3_madd(world->position[c->node], correction,
                                         world->inverseMass[c->node] / weight);

    if (c->kind == PHYSICS_CONTACT_TRIANGLE)
    {
        const int *t = world->triangles[c->triangle];

        for (int k = 0; k < 3; ++k)
        {
            world->position[t[k]] = vec3_madd(world->position[t[k]], correction,
                -c->bary[k] * world->inverseMass[t[k]] / weight);
        }
    }
}

static void move_contact_velocity(PhysicsWorld *world, const PhysicsContact *c, Vec3 change, float weight)
{
    world->velocity[c->node] = vec3_madd(world->velocity[c->node], change,
                                         world->inverseMass[c->node] / weight);

    if (c->kind == PHYSICS_CONTACT_TRIANGLE)
    {
        const int *t = world->triangles[c->triangle];

        for (int k = 0; k < 3; ++k)
        {
            world->velocity[t[k]] = vec3_madd(world->velocity[t[k]], change,
                -c->bary[k] * world->inverseMass[t[k]] / weight);
        }
    }
}

static Vec3 anchor_velocity(const PhysicsWorld *world, const Vec3 *velocity, const PhysicsContact *c)
{
    if (c->kind == PHYSICS_CONTACT_PLANE)
        return vec3(0.0f, 0.0f, 0.0f);

    const int *t = world->triangles[c->triangle];

    return vec3_add(vec3_add(vec3_scale(velocity[t[0]], c->bary[0]),
                             vec3_scale(velocity[t[1]], c->bary[1])),
                    vec3_scale(velocity[t[2]], c->bary[2]));
}

/*
 * Contacts: position-level non-penetration and static friction (hard
 * projections), velocity-level dynamic friction and restitution
 * (Macklin et al. 2020). Hard projections keep penetration minimal and
 * store no spring energy.
 */
static void solve_contacts(PhysicsWorld *world, XpbdSolver *solver, float h)
{
    for (int i = 0; i < world->contactCount; ++i)
    {
        PhysicsContact *c = &world->contacts[i];

        float gap = physics_contact_gap(world, world->position, c);

        if (gap >= 0.0f)
            continue;

        float weight = contact_weight(world, c);

        if (weight <= 0.0f)
            continue;

        /* Non-penetration (compliant against rigid bodies: alpha~ = alpha / h^2). */
        float lambda = -gap / (weight + c->compliance / (h * h));

        move_contact(world, c, vec3_scale(c->normal, lambda * weight), weight);

        solver->normalLambda[i] += lambda;
        c->active = true;

        if (!world->settings.friction)
            continue;

        /*
         * Static friction: undo the tangential sliding of this substep
         * while it needs less than mu_s times the normal correction.
         */
        Vec3 nodeMotion = vec3_sub(world->position[c->node], solver->substepStart[c->node]);
        Vec3 anchorMotion = vec3_sub(physics_contact_anchor(world, world->position, c),
                                     physics_contact_anchor(world, solver->substepStart, c));

        Vec3 slide = vec3_sub(nodeMotion, anchorMotion);
        Vec3 tangential = vec3_madd(slide, c->normal, -vec3_dot(slide, c->normal));

        float distance = vec3_length(tangential);

        if (distance > 0.0f && distance / weight < c->staticFriction * solver->normalLambda[i])
            move_contact(world, c, vec3_neg(tangential), weight);
    }
}

static void solve_drag(PhysicsWorld *world, float h)
{
    if (!world->drag.active)
        return;

    const int *t = world->triangles[world->drag.triangle];
    const float *bary = world->drag.bary;

    Vec3 point = physics_drag_point(world, world->position);
    Vec3 offset = vec3_sub(point, world->drag.target);

    float distance = vec3_length(offset);

    if (distance < 1.0e-9f)
        return;

    Vec3 n = vec3_scale(offset, 1.0f / distance);

    float weight = 0.0f;

    for (int k = 0; k < 3; ++k)
        weight += bary[k] * bary[k] * world->inverseMass[t[k]];

    float alpha = 1.0f / (world->drag.stiffness * h * h);
    float deltaLambda = -distance / (weight + alpha);

    for (int k = 0; k < 3; ++k)
        world->position[t[k]] = vec3_madd(world->position[t[k]], n,
                                          bary[k] * world->inverseMass[t[k]] * deltaLambda);
}

static void apply_drag_damping(PhysicsWorld *world, float h)
{
    if (!world->drag.active)
        return;

    const int *t = world->triangles[world->drag.triangle];
    const float *bary = world->drag.bary;
    float mass = world->bodies[world->drag.body].mass;

    /* Velocity damping of the grabbed point, relative to the body. */
    float factor = fminf(world->drag.damping * h / mass, 1.0f);

    Vec3 v = anchor_velocity(world, world->velocity,
        &(PhysicsContact){.kind = PHYSICS_CONTACT_TRIANGLE, .triangle = world->drag.triangle,
                          .bary = {bary[0], bary[1], bary[2]}});

    for (int k = 0; k < 3; ++k)
        world->velocity[t[k]] = vec3_madd(world->velocity[t[k]], v, -factor * bary[k]);
}

static void velocity_pass(PhysicsWorld *world, XpbdSolver *solver, float h)
{
    float gravity = vec3_length(world->gravity);

    for (int i = 0; i < world->contactCount; ++i)
    {
        PhysicsContact *c = &world->contacts[i];

        float lambda = solver->normalLambda[i];

        if (lambda <= 0.0f)
            continue;

        float weight = contact_weight(world, c);

        Vec3 relative = vec3_sub(world->velocity[c->node], anchor_velocity(world, world->velocity, c));
        Vec3 relativeBefore = vec3_sub(solver->velocityBefore[c->node],
                                       anchor_velocity(world, solver->velocityBefore, c));

        float normalSpeed = vec3_dot(relative, c->normal);
        float normalSpeedBefore = vec3_dot(relativeBefore, c->normal);

        Vec3 tangential = vec3_madd(relative, c->normal, -normalSpeed);
        float slip = vec3_length(tangential);

        /* Normal force over the substep: lambda / h^2 (lambda in m*kg). */
        float force = lambda / (h * h);

        solver->forceSum[i] += force;
        solver->slipSum[i] += slip;

        Vec3 change = vec3(0.0f, 0.0f, 0.0f);

        /* Dynamic friction: the impulse mu_k N h, at most stopping the slip. */
        if (world->settings.friction && slip > 1.0e-9f)
        {
            float reduction = fminf(c->kineticFriction * force * h * weight, slip);

            change = vec3_madd(change, tangential, -reduction / slip);

            /*
             * Work of the friction impulse J = reduction / weight while
             * the slip speed falls from `slip` to `slip - reduction`.
             */
            solver->frictionWork[i] += (reduction / weight) * (slip - 0.5f * reduction);
        }

        /* Restitution, skipped for resting contacts (gravity scale). */
        float restitution = world->settings.restitution &&
                            fabsf(normalSpeedBefore) > 2.0f * gravity * h ? c->restitution : 0.0f;
        float target = fmaxf(-restitution * normalSpeedBefore, 0.0f);

        change = vec3_madd(change, c->normal, target - normalSpeed);

        move_contact_velocity(world, c, change, weight);
    }
}

static void xpbd_step(PhysicsSolver *base, PhysicsWorld *world, float dt)
{
    XpbdSolver *solver = (XpbdSolver *)base;

    if (!reserve_buffers(solver, world->nodeCount, world->contactCount))
        return;

    for (int i = 0; i < world->contactCount; ++i)
    {
        solver->forceSum[i] = 0.0f;
        solver->slipSum[i] = 0.0f;
        solver->frictionWork[i] = 0.0f;
        world->contacts[i].active = false;
    }

    int substeps = world->settings.xpbdSubsteps > 0 ? world->settings.xpbdSubsteps : 1;
    float h = dt / (float)substeps;

    /*
     * Rigid bodies' nodes are fixed obstacles here (moved by the rigid
     * solver): only soft bodies' nodes are integrated.
     */
    for (int i = 0; i < world->nodeCount; ++i)
    {
        solver->substepStart[i] = world->position[i];
        solver->velocityBefore[i] = world->velocity[i];
    }

#define FOR_SOFT_NODES(i)                                                                  \
    for (int b_ = 0; b_ < world->bodyCount; ++b_)                                          \
        if (world->bodies[b_].dynamics != PHYSICS_DYNAMICS_RIGID)                          \
            for (int i = world->bodies[b_].firstNode;                                      \
                 i < world->bodies[b_].firstNode + world->bodies[b_].nodeCount; ++i)

    for (int s = 0; s < substeps; ++s)
    {
        FOR_SOFT_NODES(i)
        {
            solver->substepStart[i] = world->position[i];
            solver->velocityBefore[i] = world->velocity[i];

            if (world->inverseMass[i] > 0.0f)
            {
                world->velocity[i] = vec3_madd(world->velocity[i], world->gravity, h);
                world->position[i] = vec3_madd(world->position[i], world->velocity[i], h);
            }
        }

        for (int i = 0; i < world->contactCount; ++i)
            solver->normalLambda[i] = 0.0f;

        solve_elements(world, solver, h);
        solve_drag(world, h);
        solve_contacts(world, solver, h);

        FOR_SOFT_NODES(i)
            world->velocity[i] = vec3_scale(vec3_sub(world->position[i], solver->substepStart[i]), 1.0f / h);

        velocity_pass(world, solver, h);
        apply_drag_damping(world, h);
    }

    for (int i = 0; i < world->contactCount; ++i)
    {
        world->contacts[i].normalForce = solver->forceSum[i] / (float)substeps;
        world->contacts[i].slipSpeed = solver->slipSum[i] / (float)substeps;
        world->contacts[i].frictionPower = solver->frictionWork[i] / dt;
    }
}

static void xpbd_destroy(PhysicsSolver *base)
{
    XpbdSolver *solver = (XpbdSolver *)base;

    free(solver->substepStart);
    free(solver->velocityBefore);
    free(solver->normalLambda);
    free(solver->forceSum);
    free(solver->slipSum);
    free(solver->frictionWork);

    free(solver);
}

PhysicsSolver *physics_solver_xpbd_create(const PhysicsWorld *world)
{
    (void)world;

    XpbdSolver *solver = calloc(1, sizeof(XpbdSolver));

    if (solver == NULL)
        return NULL;

    solver->base.name = physics_solver_name(PHYSICS_SOLVER_XPBD);
    solver->base.step = xpbd_step;
    solver->base.destroy = xpbd_destroy;

    return &solver->base;
}
