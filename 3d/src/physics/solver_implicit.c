/*
 * Implicit energy-momentum solver (Gonzalez discrete gradient).
 *
 * Time integration of M x'' = -grad E(x) + f by
 *   x1 - x0 = h (v0 + v1) / 2
 *   M (v1 - v0) = h ( -gradE(x0, x1) + f(v_mid) )
 * where gradE(x0, x1) is a discrete gradient: it satisfies
 *   gradE(x0, x1) . (x1 - x0) = E(x1) - E(x0)
 * exactly, so the conservative energy (kinetic + elastic + gravity +
 * contact springs) changes only by the work of the dissipative forces
 * (damping, friction): with those off it is conserved to the accuracy
 * of the nonlinear solve, for any step and any stiffness. The plain
 * implicit midpoint rule lacks this property and becomes unstable on
 * stiff nonlinear elasticity (Simo & Tarnow 1992).
 *
 * Elements use Gonzalez's construction: the midpoint gradient plus a
 * correction along the element's motion with rigid translation
 * removed, which keeps linear momentum exact. Contact penalties use
 * the scalar discrete derivative of their energy; quadratic springs
 * (drag) need no correction.
 *
 * The nonlinear equations are solved with Newton's method on an
 * approximate Jacobian (Gauss-Newton stiffness at the midpoint),
 * applied matrix free inside a block-Jacobi preconditioned conjugate
 * gradient.
 */

#include "physics/solver.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/incremental.h"
#include "physics/neohookean.h"

typedef struct
{
    PhysicsSolver base;

    int nodeCapacity;
    Vec3 *target;           /* y = x0 + h' v0                          */
    Vec3 *start;            /* x0                                      */
    Vec3 *startVelocity;    /* v0                                      */
    Vec3 *gradient;
    Vec3 *step;
    Vec3 *residual;
    Vec3 *preconditioned;
    Vec3 *direction;
    Vec3 *product;
    Vec3 *trial;
    Mat3 *blockInverse;

    /* MINRES work vectors. */
    Vec3 *lanczosPrevious;
    Vec3 *lanczosCurrent;
    Vec3 *lanczosVector;
    Vec3 *lanczosWork;
    Vec3 *searchPrevious;
    Vec3 *searchOlder;
    Vec3 *search;

    int tetCapacity;
    float *startEnergy;     /* element energy at x0                     */

    int contactCapacity;
    float *stiffness;       /* per contact penalty                      */
    float *damping;
    float *startGap;        /* gap at x0                                */


    /*
     * Step of the world (not of a split substep): contact stiffness
     * must not change while a node is penetrating, or the stored
     * penalty energy would jump.
     */
    float worldStep;

    /*
     * Energy-safe fallback for steps Newton cannot converge: implicit
     * Euler (VBD) only ever removes energy.
     */
    PhysicsSolver *fallback;

} ImplicitSolver;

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

static bool reserve(ImplicitSolver *s, int nodes, int contacts)
{
    Vec3 **vectors[] = {
        &s->target, &s->start, &s->startVelocity, &s->gradient, &s->step,
        &s->residual, &s->preconditioned, &s->direction, &s->product, &s->trial,
        &s->lanczosPrevious, &s->lanczosCurrent, &s->lanczosVector, &s->lanczosWork,
        &s->searchPrevious, &s->searchOlder, &s->search
    };

    int capacity = s->nodeCapacity;

    for (size_t i = 0; i < sizeof(vectors) / sizeof(vectors[0]); ++i)
    {
        capacity = s->nodeCapacity;

        if (!ensure((void **)vectors[i], &capacity, nodes, sizeof(Vec3)))
            return false;
    }

    capacity = s->nodeCapacity;

    if (!ensure((void **)&s->blockInverse, &capacity, nodes, sizeof(Mat3)))
        return false;

    s->nodeCapacity = capacity;

    capacity = s->contactCapacity;
    if (!ensure((void **)&s->stiffness, &capacity, contacts, sizeof(float)))
        return false;

    capacity = s->contactCapacity;
    if (!ensure((void **)&s->damping, &capacity, contacts, sizeof(float)))
        return false;

    capacity = s->contactCapacity;
    if (!ensure((void **)&s->startGap, &capacity, contacts, sizeof(float)))
        return false;

    s->contactCapacity = capacity;

    return true;
}

static bool reserve_tets(ImplicitSolver *s, int tets)
{
    return ensure((void **)&s->startEnergy, &s->tetCapacity, tets, sizeof(float));
}

/* Relative motion of a contact over the step: node minus anchor. */
static Vec3 contact_motion(const PhysicsWorld *world, const Vec3 *x, const Vec3 *x0,
                           const PhysicsContact *c)
{
    Vec3 node = vec3_sub(x[c->node], x0[c->node]);

    if (c->kind == PHYSICS_CONTACT_PLANE)
        return node;

    const int *t = world->triangles[c->triangle];

    Vec3 anchor = vec3(0.0f, 0.0f, 0.0f);

    for (int k = 0; k < 3; ++k)
        anchor = vec3_madd(anchor, vec3_sub(x[t[k]], x0[t[k]]), c->bary[k]);

    return vec3_sub(node, anchor);
}

/* Adds f to the node and -bary f to the anchor's nodes. */
static void spread(const PhysicsWorld *world, const PhysicsContact *c, Vec3 *out, Vec3 f)
{
    out[c->node] = vec3_add(out[c->node], f);

    if (c->kind == PHYSICS_CONTACT_TRIANGLE)
    {
        const int *t = world->triangles[c->triangle];

        for (int k = 0; k < 3; ++k)
            out[t[k]] = vec3_madd(out[t[k]], f, -c->bary[k]);
    }
}

static Vec3 gather(const PhysicsWorld *world, const PhysicsContact *c, const Vec3 *in)
{
    Vec3 value = in[c->node];

    if (c->kind == PHYSICS_CONTACT_TRIANGLE)
    {
        const int *t = world->triangles[c->triangle];

        for (int k = 0; k < 3; ++k)
            value = vec3_madd(value, in[t[k]], -c->bary[k]);
    }

    return value;
}

/*
 * Contact penalty, C2-continuous so Newton converges through first
 * touch: cubic over the first PENALTY_SMOOTHING of penetration (its
 * stiffness ramps from 0 to k), quadratic beyond.
 */
#define PENALTY_SMOOTHING 0.001f        /* m */

static float penalty_energy(float k, float gap)
{
    const float d = PENALTY_SMOOTHING;

    if (gap >= 0.0f)
        return 0.0f;

    if (gap > -d)
        return -k * gap * gap * gap / (6.0f * d);

    float shifted = gap + d;

    return 0.5f * k * shifted * shifted - 0.5f * k * d * shifted + k * d * d / 6.0f;
}

static float penalty_force(float k, float gap)      /* dE/dgap */
{
    const float d = PENALTY_SMOOTHING;

    if (gap >= 0.0f)
        return 0.0f;

    if (gap > -d)
        return -k * gap * gap / (2.0f * d);

    return k * (gap + d) - 0.5f * k * d;
}

static float penalty_stiffness(float k, float gap)  /* d2E/dgap2 */
{
    const float d = PENALTY_SMOOTHING;

    if (gap >= 0.0f)
        return 0.0f;

    return gap > -d ? -k * gap / d : k;
}

/*
 * Residual R(x1) of the energy-momentum equations (written into
 * `residual`), for the end positions x1 = world->position:
 *   R = 2/h^2 M (x1 - x0 - h v0) - M g + gradE(x0, x1) + damping/friction(v_mid)
 */
static void residual_full(ImplicitSolver *s, PhysicsWorld *world, float h, Vec3 *residual, bool record)
{

    const Vec3 *x1 = world->position;
    const Vec3 *x0 = s->start;
    Vec3 *xm = s->trial;

    int n = world->nodeCount;
    float inertia = 2.0f / (h * h);

    for (int i = 0; i < n; ++i)
    {
        xm[i] = vec3_scale(vec3_add(x0[i], x1[i]), 0.5f);

        Vec3 lag = vec3_sub(vec3_sub(x1[i], x0[i]), vec3_scale(s->startVelocity[i], h));

        residual[i] = vec3_sub(vec3_scale(lag, world->mass[i] * inertia),
                               vec3_scale(world->gravity, world->mass[i]));
    }

    /* Elements: Gonzalez discrete gradient. */
    for (int t = 0; t < world->tetCount; ++t)
    {
        const int *v = world->tets[t];
        float volume = world->restVolume[t];
        float mu = world->tetMu[t];
        float lambda = world->tetLambda[t];

        Vec3 b[4];

        physics_tet_shape_gradients(world, t, b);

        Mat3 Fm = physics_world_deformation(world, xm, t);
        Mat3 P = neohookean_stress(Fm, mu, lambda);

        Vec3 gradient[4];
        Vec3 motion[4];
        Vec3 mean = vec3(0.0f, 0.0f, 0.0f);

        for (int k = 0; k < 4; ++k)
        {
            gradient[k] = vec3_scale(mat3_mul_vec(P, b[k]), volume);
            motion[k] = vec3_sub(x1[v[k]], x0[v[k]]);
            mean = vec3_madd(mean, motion[k], 0.25f);
        }

        /* Remove rigid translation: the correction then has zero sum. */
        float length2 = 0.0f;
        float predicted = 0.0f;

        for (int k = 0; k < 4; ++k)
        {
            motion[k] = vec3_sub(motion[k], mean);
            length2 += vec3_dot(motion[k], motion[k]);
            predicted += vec3_dot(gradient[k], motion[k]);
        }

        float endEnergy = volume * neohookean_energy(physics_world_deformation(world, x1, t), mu, lambda);
        float correction = 0.0f;

        if (length2 > 1.0e-14f)
            correction = (endEnergy - s->startEnergy[t] - predicted) / length2;

        /* Material damping at the mid-step velocity. */
        Mat3 dampingStress = mat3_zero();

        if (world->tetBeta[t] > 0.0f)
        {
            Mat3 velocityGradient = mat3_zero();

            for (int k = 0; k < 4; ++k)
                velocityGradient = mat3_add(velocityGradient,
                    mat3_outer(vec3_scale(vec3_sub(x1[v[k]], x0[v[k]]), 1.0f / h), b[k]));

            dampingStress = mat3_scale(
                neohookean_stress_differential(Fm, neohookean_deformation_rate(Fm, velocityGradient), mu, lambda),
                world->tetBeta[t]);
        }

        for (int k = 0; k < 4; ++k)
        {
            Vec3 force = vec3_madd(gradient[k], motion[k], correction);

            force = vec3_madd(force, mat3_mul_vec(dampingStress, b[k]), volume);

            residual[v[k]] = vec3_add(residual[v[k]], force);
        }
    }

    /* Contacts: scalar discrete derivative of the penalty energy. */
    for (int i = 0; i < world->contactCount; ++i)
    {
        PhysicsContact *c = &world->contacts[i];

        float k = s->stiffness[i];
        float gap0 = s->startGap[i];
        float gap1 = physics_contact_gap(world, x1, c);
        float gapMid = 0.5f * (gap0 + gap1);

        if (record)
        {
            c->active = gapMid < 0.0f;
            c->normalForce = 0.0f;
            c->slipSpeed = 0.0f;
            c->frictionPower = 0.0f;
        }

        if (gap0 >= 0.0f && gap1 >= 0.0f)
            continue;

        float derivative = fabsf(gap1 - gap0) > 1.0e-9f
            ? (penalty_energy(k, gap1) - penalty_energy(k, gap0)) / (gap1 - gap0)
            : penalty_force(k, gapMid);

        spread(world, c, residual, vec3_scale(c->normal, derivative));

        if (gapMid >= 0.0f)
            continue;

        Vec3 velocity = vec3_scale(contact_motion(world, x1, x0, c), 1.0f / h);
        float normalSpeed = vec3_dot(velocity, c->normal);

        if (normalSpeed < 0.0f)
            spread(world, c, residual, vec3_scale(c->normal, s->damping[i] * normalSpeed));

        float normalForce = -penalty_force(k, gapMid);

        Vec3 tangential = vec3_madd(velocity, c->normal, -normalSpeed);
        float slip = vec3_length(tangential);

        if (world->settings.friction)
        {
            float scale = c->kineticFriction * normalForce /
                sqrtf(slip * slip + INCREMENTAL_FRICTION_EPSILON * INCREMENTAL_FRICTION_EPSILON);

            spread(world, c, residual, vec3_scale(tangential, scale));
        }

        if (record)
        {
            c->normalForce = normalForce;
            c->slipSpeed = slip;

            /* Friction force (smoothed Coulomb) times slip speed. */
            c->frictionPower = world->settings.friction
                ? c->kineticFriction * normalForce * slip * slip /
                  sqrtf(slip * slip + INCREMENTAL_FRICTION_EPSILON * INCREMENTAL_FRICTION_EPSILON)
                : 0.0f;
        }
    }

    /* Drag spring (quadratic: the midpoint gradient is exact). */
    if (world->drag.active)
    {
        const int *t = world->triangles[world->drag.triangle];
        const float *bary = world->drag.bary;

        Vec3 point = physics_drag_point(world, xm);
        Vec3 velocity = vec3_scale(vec3_sub(physics_drag_point(world, x1),
                                            physics_drag_point(world, x0)), 1.0f / h);

        Vec3 force = vec3_add(vec3_scale(vec3_sub(point, world->drag.target), world->drag.stiffness),
                              vec3_scale(velocity, world->drag.damping));

        for (int k = 0; k < 3; ++k)
            residual[t[k]] = vec3_madd(residual[t[k]], force, bary[k]);
    }
}

/* Approximate Jacobian of the residual times `in` (stiffness at xm). */
static void jacobian_full(ImplicitSolver *s, PhysicsWorld *world, float h,
                          const Vec3 *in, Vec3 *out)
{
    const Vec3 *xm = s->trial;

    float inertia = 2.0f / (h * h);

    for (int i = 0; i < world->nodeCount; ++i)
        out[i] = vec3_scale(in[i], world->mass[i] * inertia);

    for (int t = 0; t < world->tetCount; ++t)
    {
        const int *v = world->tets[t];

        Vec3 b[4];

        physics_tet_shape_gradients(world, t, b);

        Mat3 F = physics_world_deformation(world, xm, t);
        Mat3 dF = mat3_zero();

        for (int k = 0; k < 4; ++k)
            dF = mat3_add(dF, mat3_outer(in[v[k]], b[k]));

        /*
         * d(grad at xm)/dx1 = K/2 with the exact tangent (quadratic
         * Newton convergence); damping beta K (x1 - x0)/h adds beta K/h
         * (Gauss-Newton part, always positive).
         */
        float volume = world->restVolume[t];

        Mat3 dP = mat3_add(
            mat3_scale(neohookean_stress_differential_exact(F, dF, world->tetMu[t], world->tetLambda[t]), 0.5f),
            mat3_scale(neohookean_stress_differential(F, dF, world->tetMu[t], world->tetLambda[t]),
                       world->tetBeta[t] / h));

        for (int k = 0; k < 4; ++k)
            out[v[k]] = vec3_madd(out[v[k]], mat3_mul_vec(dP, b[k]), volume);
    }

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        float gapMid = 0.5f * (s->startGap[i] + physics_contact_gap(world, world->position, c));

        if (gapMid >= 0.0f)
            continue;

        float coefficient = 0.5f * penalty_stiffness(s->stiffness[i], gapMid) + s->damping[i] / h;

        Vec3 relative = gather(world, c, in);
        float along = vec3_dot(relative, c->normal);

        spread(world, c, out, vec3_scale(c->normal, coefficient * along));
    }

    if (world->drag.active)
    {
        const int *t = world->triangles[world->drag.triangle];
        const float *bary = world->drag.bary;

        Vec3 point = vec3(0.0f, 0.0f, 0.0f);

        for (int k = 0; k < 3; ++k)
            point = vec3_madd(point, in[t[k]], bary[k]);

        float coefficient = 0.5f * world->drag.stiffness + world->drag.damping / h;

        for (int k = 0; k < 3; ++k)
            out[t[k]] = vec3_madd(out[t[k]], point, coefficient * bary[k]);
    }
}

/*
 * Kinematic nodes (zero inverse mass: rigid bodies seen as moving
 * obstacles) are not unknowns: their rows are removed from the
 * residual, the Jacobian and the preconditioner, so Newton never moves
 * them.
 */
static void mask_kinematic(const PhysicsWorld *world, Vec3 *vector)
{
    for (int i = 0; i < world->nodeCount; ++i)
        if (world->inverseMass[i] <= 0.0f)
            vector[i] = vec3(0.0f, 0.0f, 0.0f);
}

static void residual_at(ImplicitSolver *s, PhysicsWorld *world, float h, Vec3 *residual, bool record)
{
    residual_full(s, world, h, residual, record);
    mask_kinematic(world, residual);
}

static void jacobian_product(ImplicitSolver *s, PhysicsWorld *world, float h, const Vec3 *in, Vec3 *out)
{
    jacobian_full(s, world, h, in, out);
    mask_kinematic(world, out);
}

/* Inverse 3x3 diagonal blocks of the Jacobian (block Jacobi). */
static void build_preconditioner(ImplicitSolver *s, PhysicsWorld *world, float h)
{
    const Vec3 *xm = s->trial;

    float inertia = 2.0f / (h * h);

    Mat3 *block = s->blockInverse;

    for (int i = 0; i < world->nodeCount; ++i)
        block[i] = mat3_scale(mat3_identity(), world->mass[i] * inertia);

    for (int t = 0; t < world->tetCount; ++t)
    {
        const int *v = world->tets[t];

        Vec3 b[4];

        physics_tet_shape_gradients(world, t, b);

        Mat3 cofactor = mat3_cofactor(physics_world_deformation(world, xm, t));

        float scale = world->restVolume[t] * (0.5f + world->tetBeta[t] / h);

        for (int k = 0; k < 4; ++k)
        {
            Vec3 cb = mat3_mul_vec(cofactor, b[k]);

            Mat3 local = mat3_add(mat3_scale(mat3_identity(), world->tetMu[t] * vec3_dot(b[k], b[k])),
                                  mat3_scale(mat3_outer(cb, cb), world->tetLambda[t]));

            block[v[k]] = mat3_add(block[v[k]], mat3_scale(local, scale));
        }
    }

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        float gapMid = 0.5f * (s->startGap[i] + physics_contact_gap(world, world->position, c));

        if (gapMid >= 0.0f)
            continue;

        Mat3 normal = mat3_scale(mat3_outer(c->normal, c->normal),
                                 0.5f * penalty_stiffness(s->stiffness[i], gapMid) + s->damping[i] / h);

        block[c->node] = mat3_add(block[c->node], normal);

        if (c->kind == PHYSICS_CONTACT_TRIANGLE)
        {
            const int *t = world->triangles[c->triangle];

            for (int k = 0; k < 3; ++k)
                block[t[k]] = mat3_add(block[t[k]], mat3_scale(normal, c->bary[k] * c->bary[k]));
        }
    }

    for (int i = 0; i < world->nodeCount; ++i)
        block[i] = world->inverseMass[i] > 0.0f ? mat3_inverse(block[i]) : mat3_zero();
}

static float dot_all(const Vec3 *a, const Vec3 *b, int count)
{
    double sum = 0.0;

    for (int i = 0; i < count; ++i)
        sum += (double)vec3_dot(a[i], b[i]);

    return (float)sum;
}

/*
 * Solves J step = -R with preconditioned MINRES (Paige & Saunders).
 * The exact tangent is symmetric but can be indefinite under large
 * deformation, where conjugate gradients breaks down; MINRES only
 * needs symmetry (the block-Jacobi preconditioner is positive).
 */
static void solve_linear(ImplicitSolver *s, PhysicsWorld *world, float h)
{
    int n = world->nodeCount;

    build_preconditioner(s, world, h);

    Vec3 *r1 = s->lanczosPrevious;
    Vec3 *r2 = s->lanczosCurrent;
    Vec3 *v = s->lanczosVector;
    Vec3 *y = s->lanczosWork;
    Vec3 *w = s->search;
    Vec3 *w1 = s->searchPrevious;
    Vec3 *w2 = s->searchOlder;
    Vec3 *x = s->step;

    for (int i = 0; i < n; ++i)
    {
        x[i] = vec3(0.0f, 0.0f, 0.0f);
        r1[i] = vec3_neg(s->gradient[i]);
        r2[i] = r1[i];
        y[i] = mat3_mul_vec(s->blockInverse[i], r1[i]);
        w[i] = vec3(0.0f, 0.0f, 0.0f);
        w2[i] = vec3(0.0f, 0.0f, 0.0f);
    }

    float beta1 = dot_all(r1, y, n);

    if (!(beta1 > 0.0f))
        return;

    beta1 = sqrtf(beta1);

    float oldBeta = 0.0f;
    float beta = beta1;
    float dbar = 0.0f;
    float epsilon = 0.0f;
    float phiBar = beta1;
    float cs = -1.0f;
    float sn = 0.0f;

    for (int iteration = 0; iteration < world->settings.cgIterations; ++iteration)
    {
        float inverseBeta = 1.0f / beta;

        for (int i = 0; i < n; ++i)
            v[i] = vec3_scale(y[i], inverseBeta);

        jacobian_product(s, world, h, v, y);

        if (iteration > 0)
            for (int i = 0; i < n; ++i)
                y[i] = vec3_madd(y[i], r1[i], -beta / oldBeta);

        float alpha = dot_all(v, y, n);

        for (int i = 0; i < n; ++i)
        {
            y[i] = vec3_madd(y[i], r2[i], -alpha / beta);
            r1[i] = r2[i];
            r2[i] = y[i];
            y[i] = mat3_mul_vec(s->blockInverse[i], r2[i]);
        }

        oldBeta = beta;

        float next = dot_all(r2, y, n);

        beta = next > 0.0f ? sqrtf(next) : 0.0f;

        float oldEpsilon = epsilon;
        float delta = cs * dbar + sn * alpha;
        float gBar = sn * dbar - cs * alpha;

        epsilon = sn * beta;
        dbar = -cs * beta;

        float gamma = fmaxf(sqrtf(gBar * gBar + beta * beta), 1.0e-30f);

        cs = gBar / gamma;
        sn = beta / gamma;

        float phi = cs * phiBar;

        phiBar = sn * phiBar;

        float inverseGamma = 1.0f / gamma;

        for (int i = 0; i < n; ++i)
        {
            w1[i] = w2[i];
            w2[i] = w[i];
            w[i] = vec3_scale(vec3_sub(vec3_sub(v[i], vec3_scale(w1[i], oldEpsilon)),
                                       vec3_scale(w2[i], delta)), inverseGamma);
            x[i] = vec3_madd(x[i], w[i], phi);
        }

        if (phiBar < world->settings.cgTolerance * beta1 || beta <= 0.0f)
            break;
    }
}

/*
 * Convergence: residual reduced 10^5 times, or no longer improving
 * once below 1% of its start (the single-precision floor). The energy
 * error of a step is about residual x displacement, so the solve is
 * pushed as far as the arithmetic allows.
 */
#define NEWTON_TOLERANCE 1.0e-5f
#define NEWTON_STALL_TOLERANCE 1.0e-2f

/*
 * One energy-momentum step of length h from the current state.
 * Returns true when Newton converged.
 */
static bool integrate(ImplicitSolver *s, PhysicsWorld *world, float h)
{
    int n = world->nodeCount;

    for (int i = 0; i < n; ++i)
    {
        s->start[i] = world->position[i];
        s->startVelocity[i] = world->velocity[i];
    }

    for (int t = 0; t < world->tetCount; ++t)
    {

        s->startEnergy[t] = world->restVolume[t] * neohookean_energy(
            physics_world_deformation(world, s->start, t),
            world->tetMu[t], world->tetLambda[t]);
    }

    for (int i = 0; i < world->contactCount; ++i)
    {
        /* Constant in time: based on the world step, not the substep. */
        s->stiffness[i] = incremental_contact_stiffness(world, &world->contacts[i], 0.5f * s->worldStep);
        s->damping[i] = incremental_contact_damping(world, &world->contacts[i], s->stiffness[i]);
        s->startGap[i] = physics_contact_gap(world, s->start, &world->contacts[i]);
    }

    /* Initial guess: free flight. */
    for (int i = 0; i < n; ++i)
        world->position[i] = vec3_add(vec3_madd(s->start[i], s->startVelocity[i], h),
                                      vec3_scale(world->gravity, 0.5f * h * h));

    float firstNorm = 0.0f;
    float previousNorm = 0.0f;
    bool converged = false;

    for (int iteration = 0; iteration <= world->settings.newtonIterations; ++iteration)
    {
        residual_at(s, world, h, s->gradient, false);

        float norm = sqrtf(dot_all(s->gradient, s->gradient, n));

#ifdef TUNGSTEN_DEBUG_NEWTON
        printf("    newton %d |R| %.4g\n", iteration, norm);
#endif

        if (!isfinite(norm))
            return false;

        if (iteration == 0)
            firstNorm = norm;

        bool stalled = iteration > 0 && norm > 0.9f * previousNorm &&
                       norm <= NEWTON_STALL_TOLERANCE * firstNorm;

        if (norm <= NEWTON_TOLERANCE * firstNorm || norm < 1.0e-6f || stalled)
        {
            converged = true;
            break;
        }

        previousNorm = norm;

        if (iteration == world->settings.newtonIterations)
            break;

        solve_linear(s, world, h);

        /*
         * Backtracking on the residual norm: the Jacobian omits the
         * discrete-gradient correction, so full steps can overshoot.
         */
        for (int i = 0; i < n; ++i)
            s->direction[i] = world->position[i];   /* x1 before the step */

        float alpha = 1.0f;

        for (int attempt = 0; attempt < 8; ++attempt)
        {
            for (int i = 0; i < n; ++i)
                world->position[i] = vec3_madd(s->direction[i], s->step[i], alpha);

            residual_at(s, world, h, s->product, false);

            float trial = sqrtf(dot_all(s->product, s->product, n));

            if (isfinite(trial) && trial < norm)
                break;

            alpha *= 0.5f;

            if (attempt == 7)
                for (int i = 0; i < n; ++i)
                    world->position[i] = s->direction[i];
        }
    }

    if (!converged)
    {
#ifdef TUNGSTEN_DEBUG_NEWTON
        printf("    -> not converged (h = %.5f): |R| %.4g of %.4g\n", h, previousNorm, firstNorm);
#endif
        return false;
    }

    /* Contact results for the step. */
    residual_at(s, world, h, s->gradient, true);

    /* v1 = 2 (x1 - x0) / h - v0 */
    for (int i = 0; i < n; ++i)
    {
        world->velocity[i] = vec3_sub(vec3_scale(vec3_sub(world->position[i], s->start[i]), 2.0f / h),
                                      s->startVelocity[i]);
    }

    return true;
}

/*
 * Advances by h, halving the step where Newton does not converge: the
 * energy-momentum guarantee only holds for converged steps.
 */
static void advance(ImplicitSolver *s, PhysicsWorld *world, float h, int depth)
{
    if (integrate(s, world, h))
        return;

    /* Restore the state of the step start and retry in two halves. */
    for (int i = 0; i < world->nodeCount; ++i)
    {
        world->position[i] = s->start[i];
        world->velocity[i] = s->startVelocity[i];
    }

    if (depth >= world->settings.maxStepSplits)
    {
#ifdef TUNGSTEN_DEBUG_NEWTON
        printf("    -> FALLBACK at depth %d\n", depth);
#endif
        /* Last resort: an implicit Euler step, which cannot add energy. */
        if (s->fallback != NULL)
            s->fallback->step(s->fallback, world, h);

        return;
    }

    advance(s, world, 0.5f * h, depth + 1);
    advance(s, world, 0.5f * h, depth + 1);
}

static void implicit_step(PhysicsSolver *base, PhysicsWorld *world, float dt)
{
    ImplicitSolver *s = (ImplicitSolver *)base;

    if (world->nodeCount == 0 ||
        !reserve(s, world->nodeCount, world->contactCount) ||
        !reserve_tets(s, world->tetCount))
    {
        return;
    }


    s->worldStep = dt;

    advance(s, world, dt, 0);
}

static void implicit_destroy(PhysicsSolver *base)
{
    ImplicitSolver *s = (ImplicitSolver *)base;

    free(s->target);
    free(s->start);
    free(s->startVelocity);
    free(s->gradient);
    free(s->step);
    free(s->residual);
    free(s->preconditioned);
    free(s->direction);
    free(s->product);
    free(s->trial);
    free(s->blockInverse);
    free(s->lanczosPrevious);
    free(s->lanczosCurrent);
    free(s->lanczosVector);
    free(s->lanczosWork);
    free(s->searchPrevious);
    free(s->searchOlder);
    free(s->search);
    free(s->stiffness);
    free(s->damping);
    free(s->startGap);
    free(s->startEnergy);

    if (s->fallback != NULL)
        s->fallback->destroy(s->fallback);

    free(s);
}

PhysicsSolver *physics_solver_implicit_create(const PhysicsWorld *world)
{
    ImplicitSolver *s = calloc(1, sizeof(ImplicitSolver));

    if (s == NULL)
        return NULL;

    s->fallback = physics_solver_vbd_create(world);

    s->base.name = physics_solver_name(PHYSICS_SOLVER_IMPLICIT);
    s->base.step = implicit_step;
    s->base.destroy = implicit_destroy;

    return &s->base;
}
