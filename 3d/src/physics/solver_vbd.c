/*
 * Vertex Block Descent (Chen, Macklin et al. 2024).
 *
 * Implicit Euler written as the minimization of the incremental
 * potential, solved by block coordinate descent: each vertex in turn
 * takes one Newton step on its own 3 degrees of freedom, with the
 * 3x3 Hessian of the energies it touches (inertia, adjacent
 * tetrahedra, contacts, drag spring). Every step only lowers the
 * potential, so the method is very stable; convergence is fast in the
 * first iterations.
 *
 * In parallel implementations the vertices are processed by graph
 * color; this single-threaded version sweeps them forward and backward
 * in turn (symmetric Gauss-Seidel), which converges at least as well
 * and does not bias the result towards the sweep order.
 *
 * Implicit Euler dissipates energy (more with larger steps); several
 * substeps per frame keep that small.
 */

#include "physics/solver.h"

#include <stdlib.h>
#include <string.h>

#include "physics/incremental.h"
#include "physics/neohookean.h"

typedef struct
{
    PhysicsSolver base;

    /* Vertex -> (tet, local index) adjacency, CSR. */
    int adjacencyNodes;
    int *adjacencyStart;
    int *adjacencyTet;
    unsigned char *adjacencyLocal;

    /* Vertex -> contacts (rebuilt every step), CSR. */
    int *contactStart;
    int *contactList;
    int contactListCapacity;

    int nodeCapacity;
    Vec3 *target;           /* y = x + h v + h^2 g */
    Vec3 *start;
    Vec3 *iterate1;         /* x of the previous iteration (Chebyshev)   */
    Vec3 *iterate2;         /* x two iterations ago                       */

    int contactCapacity;
    float *stiffness;
    float *damping;


} VbdSolver;

/* Spectral radius estimate for Chebyshev acceleration. */
#define VBD_SPECTRAL_RADIUS 0.9f

static bool build_adjacency(VbdSolver *s, const PhysicsWorld *world)
{
    int n = world->nodeCount;

    s->adjacencyNodes = n;
    s->adjacencyStart = calloc((size_t)n + 1, sizeof(int));
    s->adjacencyTet = malloc(sizeof(int) * (size_t)(4 * world->tetCount + 1));
    s->adjacencyLocal = malloc((size_t)(4 * world->tetCount + 1));
    s->contactStart = calloc((size_t)n + 1, sizeof(int));

    if (s->adjacencyStart == NULL || s->adjacencyTet == NULL ||
        s->adjacencyLocal == NULL || s->contactStart == NULL)
    {
        return false;
    }

    for (int t = 0; t < world->tetCount; ++t)
        for (int k = 0; k < 4; ++k)
            s->adjacencyStart[world->tets[t][k] + 1]++;

    for (int i = 0; i < n; ++i)
        s->adjacencyStart[i + 1] += s->adjacencyStart[i];

    int *fill = calloc((size_t)n + 1, sizeof(int));

    if (fill == NULL)
        return false;

    for (int t = 0; t < world->tetCount; ++t)
    {
        for (int k = 0; k < 4; ++k)
        {
            int node = world->tets[t][k];
            int slot = s->adjacencyStart[node] + fill[node]++;

            s->adjacencyTet[slot] = t;
            s->adjacencyLocal[slot] = (unsigned char)k;
        }
    }

    free(fill);

    return true;
}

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

/* Contacts touching each vertex: the node itself or its anchor triangle. */
static bool build_contact_lists(VbdSolver *s, const PhysicsWorld *world)
{
    int n = world->nodeCount;

    memset(s->contactStart, 0, sizeof(int) * ((size_t)n + 1));

    int entries = 0;

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        s->contactStart[c->node + 1]++;
        entries++;

        if (c->kind == PHYSICS_CONTACT_TRIANGLE)
        {
            for (int k = 0; k < 3; ++k)
                s->contactStart[world->triangles[c->triangle][k] + 1]++;

            entries += 3;
        }
    }

    if (!ensure((void **)&s->contactList, &s->contactListCapacity, entries + 1, sizeof(int)))
        return false;

    for (int i = 0; i < n; ++i)
        s->contactStart[i + 1] += s->contactStart[i];

    /* Fill using a running cursor stored in a temporary copy. */
    int *cursor = malloc(sizeof(int) * ((size_t)n + 1));

    if (cursor == NULL)
        return false;

    memcpy(cursor, s->contactStart, sizeof(int) * ((size_t)n + 1));

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        s->contactList[cursor[c->node]++] = i;

        if (c->kind == PHYSICS_CONTACT_TRIANGLE)
            for (int k = 0; k < 3; ++k)
                s->contactList[cursor[world->triangles[c->triangle][k]]++] = i;
    }

    free(cursor);

    return true;
}

/* Weight of vertex `node` in the contact's relative position (node - anchor). */
static float contact_weight_of(const PhysicsWorld *world, const PhysicsContact *c, int node)
{
    float weight = c->node == node ? 1.0f : 0.0f;

    if (c->kind == PHYSICS_CONTACT_TRIANGLE)
    {
        const int *t = world->triangles[c->triangle];

        for (int k = 0; k < 3; ++k)
            if (t[k] == node)
                weight -= c->bary[k];
    }

    return weight;
}

static Vec3 contact_velocity(const PhysicsWorld *world, const VbdSolver *s,
                             const PhysicsContact *c, float h)
{
    Vec3 node = vec3_sub(world->position[c->node], s->start[c->node]);

    if (c->kind == PHYSICS_CONTACT_TRIANGLE)
    {
        const int *t = world->triangles[c->triangle];

        for (int k = 0; k < 3; ++k)
            node = vec3_madd(node, vec3_sub(world->position[t[k]], s->start[t[k]]), -c->bary[k]);
    }

    return vec3_scale(node, 1.0f / h);
}

static void solve_vertex(VbdSolver *s, PhysicsWorld *world, int i, float h)
{

    if (world->inverseMass[i] <= 0.0f)
        return;

    float inertia = world->mass[i] / (h * h);

    Vec3 force = vec3_scale(vec3_sub(world->position[i], s->target[i]), -inertia);
    Mat3 hessian = mat3_scale(mat3_identity(), inertia);

    /* Adjacent tetrahedra. */
    for (int a = s->adjacencyStart[i]; a < s->adjacencyStart[i + 1]; ++a)
    {
        int t = s->adjacencyTet[a];
        int local = s->adjacencyLocal[a];

        const int *v = world->tets[t];

        Vec3 b[4];

        physics_tet_shape_gradients(world, t, b);

        Mat3 F = physics_world_deformation(world, world->position, t);
        Mat3 P = neohookean_stress(F, world->tetMu[t], world->tetLambda[t]);

        float volume = world->restVolume[t];
        float beta = world->tetBeta[t];

        if (beta > 0.0f)
        {
            Mat3 velocityGradient = mat3_zero();

            for (int k = 0; k < 4; ++k)
                velocityGradient = mat3_add(velocityGradient,
                    mat3_outer(vec3_scale(vec3_sub(world->position[v[k]], s->start[v[k]]), 1.0f / h), b[k]));

            P = mat3_add(P, mat3_scale(
                neohookean_stress_differential(F, neohookean_deformation_rate(F, velocityGradient), world->tetMu[t],
                                               world->tetLambda[t]),
                beta));
        }

        force = vec3_madd(force, mat3_mul_vec(P, b[local]), -volume);

        Vec3 cb = mat3_mul_vec(mat3_cofactor(F), b[local]);

        Mat3 block = mat3_add(mat3_scale(mat3_identity(), world->tetMu[t] * vec3_dot(b[local], b[local])),
                              mat3_scale(mat3_outer(cb, cb), world->tetLambda[t]));

        hessian = mat3_add(hessian, mat3_scale(block, volume * (1.0f + beta / h)));
    }

    /* Contacts. */
    for (int e = s->contactStart[i]; e < s->contactStart[i + 1]; ++e)
    {
        int index = s->contactList[e];
        const PhysicsContact *c = &world->contacts[index];

        float gap = physics_contact_gap(world, world->position, c);

        if (gap >= 0.0f)
            continue;

        float weight = contact_weight_of(world, c, i);

        float k = s->stiffness[index];

        Vec3 velocity = contact_velocity(world, s, c, h);
        float normalSpeed = vec3_dot(velocity, c->normal);

        float normal = k * gap + (normalSpeed < 0.0f ? s->damping[index] * normalSpeed : 0.0f);

        force = vec3_madd(force, c->normal, -normal * weight);

        float coefficient = k + (normalSpeed < 0.0f ? s->damping[index] / h : 0.0f);

        hessian = mat3_add(hessian,
            mat3_scale(mat3_outer(c->normal, c->normal), coefficient * weight * weight));

        if (world->settings.friction)
        {
            Vec3 tangential = vec3_madd(velocity, c->normal, -normalSpeed);
            float slip = vec3_length(tangential);
            float smooth = sqrtf(slip * slip + INCREMENTAL_FRICTION_EPSILON * INCREMENTAL_FRICTION_EPSILON);
            float normalForce = -k * gap;

            force = vec3_madd(force, tangential, -c->kineticFriction * normalForce / smooth * weight);

            Mat3 projector = mat3_add(mat3_identity(),
                                      mat3_scale(mat3_outer(c->normal, c->normal), -1.0f));

            hessian = mat3_add(hessian, mat3_scale(projector,
                c->kineticFriction * normalForce / (h * smooth) * weight * weight));
        }
    }

    /* Drag spring. */
    if (world->drag.active)
    {
        const int *t = world->triangles[world->drag.triangle];

        for (int k = 0; k < 3; ++k)
        {
            if (t[k] != i)
                continue;

            float bary = world->drag.bary[k];

            Vec3 point = physics_drag_point(world, world->position);
            Vec3 velocity = vec3_scale(vec3_sub(point, physics_drag_point(world, s->start)), 1.0f / h);

            Vec3 pull = vec3_add(vec3_scale(vec3_sub(point, world->drag.target), world->drag.stiffness),
                                 vec3_scale(velocity, world->drag.damping));

            force = vec3_madd(force, pull, -bary);

            hessian = mat3_add(hessian, mat3_scale(mat3_identity(),
                (world->drag.stiffness + world->drag.damping / h) * bary * bary));
        }
    }

    Vec3 step;

    if (mat3_solve(hessian, force, &step))
        world->position[i] = vec3_add(world->position[i], step);
}

static void vbd_step(PhysicsSolver *base, PhysicsWorld *world, float dt)
{
    VbdSolver *s = (VbdSolver *)base;

    int n = world->nodeCount;

    if (n == 0 || s->adjacencyNodes != n)
        return;

    int capacity = s->nodeCapacity;

    if (!ensure((void **)&s->target, &capacity, n, sizeof(Vec3)))
        return;

    capacity = s->nodeCapacity;

    if (!ensure((void **)&s->start, &capacity, n, sizeof(Vec3)))
        return;

    capacity = s->nodeCapacity;

    if (!ensure((void **)&s->iterate1, &capacity, n, sizeof(Vec3)))
        return;

    capacity = s->nodeCapacity;

    if (!ensure((void **)&s->iterate2, &capacity, n, sizeof(Vec3)))
        return;

    s->nodeCapacity = capacity;

    capacity = s->contactCapacity;
    if (!ensure((void **)&s->stiffness, &capacity, world->contactCount + 1, sizeof(float)))
        return;

    capacity = s->contactCapacity;
    if (!ensure((void **)&s->damping, &capacity, world->contactCount + 1, sizeof(float)))
        return;

    s->contactCapacity = capacity;

    if (!build_contact_lists(s, world))
        return;


    int substeps = world->settings.vbdSubsteps > 0 ? world->settings.vbdSubsteps : 1;
    float h = dt / (float)substeps;

    for (int i = 0; i < world->contactCount; ++i)
    {
        s->stiffness[i] = incremental_contact_stiffness(world, &world->contacts[i], h);
        s->damping[i] = incremental_contact_damping(world, &world->contacts[i], s->stiffness[i]);
        world->contacts[i].active = false;
        world->contacts[i].normalForce = 0.0f;
        world->contacts[i].slipSpeed = 0.0f;
        world->contacts[i].frictionPower = 0.0f;
    }

    for (int sub = 0; sub < substeps; ++sub)
    {
        for (int i = 0; i < n; ++i)
        {
            s->start[i] = world->position[i];
            s->target[i] = vec3_add(vec3_madd(world->position[i], world->velocity[i], h),
                                    vec3_scale(world->gravity, h * h));

            /* Initial guess: inertial prediction. */
            world->position[i] = s->target[i];
        }

        /*
         * Symmetric Gauss-Seidel: alternate the sweep direction so the
         * order of the vertices does not bias the result (a one-way
         * sweep drifts the centre of mass).
         */
        /*
         * Chebyshev semi-iterative acceleration (as in the VBD paper):
         * x_k <- omega_k (x_k - x_{k-2}) + x_{k-2}, with
         * omega_1 = 1, omega_2 = 2 / (2 - rho^2),
         * omega_k = 4 / (4 - rho^2 omega_{k-1}),
         * rho being an estimate of the iteration's spectral radius.
         */
        float omega = 1.0f;

        for (int iteration = 0; iteration < world->settings.vbdIterations; ++iteration)
        {
            if (iteration % 2 == 0)
                for (int i = 0; i < n; ++i)
                    solve_vertex(s, world, i, h);
            else
                for (int i = n - 1; i >= 0; --i)
                    solve_vertex(s, world, i, h);

            if (iteration == 0)
                omega = 1.0f;
            else if (iteration == 1)
                omega = 2.0f / (2.0f - VBD_SPECTRAL_RADIUS * VBD_SPECTRAL_RADIUS);
            else
                omega = 4.0f / (4.0f - VBD_SPECTRAL_RADIUS * VBD_SPECTRAL_RADIUS * omega);

            for (int i = 0; i < n; ++i)
            {
                Vec3 current = world->position[i];

                if (iteration >= 2)
                    world->position[i] = vec3_add(s->iterate2[i],
                        vec3_scale(vec3_sub(current, s->iterate2[i]), omega));

                s->iterate2[i] = iteration >= 1 ? s->iterate1[i] : current;
                s->iterate1[i] = world->position[i];
            }
        }

        for (int i = 0; i < n; ++i)
            world->velocity[i] = vec3_scale(vec3_sub(world->position[i], s->start[i]), 1.0f / h);

        /* Contact results, averaged over substeps. */
        for (int i = 0; i < world->contactCount; ++i)
        {
            PhysicsContact *c = &world->contacts[i];

            float gap = physics_contact_gap(world, world->position, c);

            if (gap < 0.0f)
            {
                Vec3 velocity = contact_velocity(world, s, c, h);
                float normalSpeed = vec3_dot(velocity, c->normal);

                float slip = vec3_length(vec3_madd(velocity, c->normal, -normalSpeed));
                float normalForce = -s->stiffness[i] * gap;

                c->active = true;
                c->normalForce += normalForce / (float)substeps;
                c->slipSpeed += slip / (float)substeps;

                if (world->settings.friction)
                    c->frictionPower += c->kineticFriction * normalForce * slip * slip /
                        sqrtf(slip * slip + INCREMENTAL_FRICTION_EPSILON * INCREMENTAL_FRICTION_EPSILON) /
                        (float)substeps;
            }
        }
    }
}

static void vbd_destroy(PhysicsSolver *base)
{
    VbdSolver *s = (VbdSolver *)base;

    free(s->adjacencyStart);
    free(s->adjacencyTet);
    free(s->adjacencyLocal);
    free(s->contactStart);
    free(s->contactList);
    free(s->target);
    free(s->start);
    free(s->iterate1);
    free(s->iterate2);
    free(s->stiffness);
    free(s->damping);
    free(s);
}

PhysicsSolver *physics_solver_vbd_create(const PhysicsWorld *world)
{
    VbdSolver *s = calloc(1, sizeof(VbdSolver));

    if (s == NULL)
        return NULL;

    s->base.name = physics_solver_name(PHYSICS_SOLVER_VBD);
    s->base.step = vbd_step;
    s->base.destroy = vbd_destroy;

    if (!build_adjacency(s, world))
    {
        vbd_destroy(&s->base);
        return NULL;
    }

    return &s->base;
}
