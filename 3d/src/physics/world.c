#include "physics/world.h"

#include <stdlib.h>
#include <string.h>

#include "physics/collision.h"
#include "physics/contact_model.h"
#include "physics/neohookean.h"
#include "physics/solver.h"
#include "physics/tetmesh.h"

/* Drag spring: natural frequency with the grabbed body, and damping. */
#define DRAG_FREQUENCY 3.0f             /* Hz */
#define DRAG_DAMPING_RATIO 0.7f

PhysicsSettings physics_default_settings(void)
{
    return (PhysicsSettings){
        .xpbdSubsteps = 16,
        .newtonIterations = 12,
        .maxStepSplits = 4,
        .cgIterations = 60,
        .cgTolerance = 1.0e-3f,
        .vbdSubsteps = 4,
        .vbdIterations = 10,
        .stiffnessLimit = 2.0e8f,
        .vbdStiffnessLimit = 2.0e7f,
        .poissonLimit = 0.45f,
        .materialDamping = true,
        .friction = true,
        .contactThickness = 0.005f,
        .contactStiffness = 1.0f
    };
}

/* ---------------------------------------------------------------- */
/* Storage                                                            */
/* ---------------------------------------------------------------- */

static bool grow(void **array, int *capacity, int needed, size_t elementSize)
{
    if (needed <= *capacity)
        return true;

    int newCapacity = *capacity > 0 ? *capacity : 256;

    while (newCapacity < needed)
        newCapacity *= 2;

    void *resized = realloc(*array, elementSize * (size_t)newCapacity);

    if (resized == NULL)
        return false;

    *array = resized;
    *capacity = newCapacity;

    return true;
}

static bool reserve_nodes(PhysicsWorld *w, int needed)
{
    if (needed <= w->nodeCapacity)
        return true;

    int capacity = w->nodeCapacity;

#define GROW_NODES(field) \
    { capacity = w->nodeCapacity; if (!grow((void **)&w->field, &capacity, needed, sizeof(*w->field))) return false; }

    GROW_NODES(position)
    GROW_NODES(velocity)
    GROW_NODES(previous)
    GROW_NODES(mass)
    GROW_NODES(inverseMass)
    GROW_NODES(nodeBody)
    GROW_NODES(surfaceNode)

#undef GROW_NODES

    w->nodeCapacity = capacity;

    return true;
}

static bool reserve_tets(PhysicsWorld *w, int needed)
{
    if (needed <= w->tetCapacity)
        return true;

    int capacity = w->tetCapacity;

#define GROW_TETS(field) \
    { capacity = w->tetCapacity; if (!grow((void **)&w->field, &capacity, needed, sizeof(*w->field))) return false; }

    GROW_TETS(tets)
    GROW_TETS(restInverse)
    GROW_TETS(restVolume)
    GROW_TETS(tetBody)

#undef GROW_TETS

    w->tetCapacity = capacity;

    return true;
}

static bool reserve_triangles(PhysicsWorld *w, int needed)
{
    if (needed <= w->triangleCapacity)
        return true;

    int capacity = w->triangleCapacity;

    if (!grow((void **)&w->triangles, &capacity, needed, sizeof(*w->triangles)))
        return false;

    capacity = w->triangleCapacity;

    if (!grow((void **)&w->triangleBody, &capacity, needed, sizeof(*w->triangleBody)))
        return false;

    w->triangleCapacity = capacity;

    return true;
}

bool physics_world_init(PhysicsWorld *world, Vec3 boundsMin, Vec3 boundsMax)
{
    memset(world, 0, sizeof(*world));

    world->settings = physics_default_settings();
    world->gravity = vec3(0.0f, -9.81f, 0.0f);
    world->boundsMin = boundsMin;
    world->boundsMax = boundsMax;
    world->boundaryMaterial = PHYSICS_MATERIAL_CONCRETE;

    return physics_world_set_solver(world, PHYSICS_SOLVER_XPBD);
}

void physics_world_destroy(PhysicsWorld *world)
{
    if (world->solver != NULL)
        world->solver->destroy(world->solver);

    free(world->position);
    free(world->velocity);
    free(world->previous);
    free(world->mass);
    free(world->inverseMass);
    free(world->nodeBody);
    free(world->surfaceNode);
    free(world->tets);
    free(world->restInverse);
    free(world->restVolume);
    free(world->tetBody);
    free(world->triangles);
    free(world->triangleBody);
    free(world->contacts);

    physics_collision_shutdown();

    memset(world, 0, sizeof(*world));
}

void physics_world_clear(PhysicsWorld *world)
{
    world->nodeCount = 0;
    world->tetCount = 0;
    world->triangleCount = 0;
    world->bodyCount = 0;
    world->contactCount = 0;
    world->drag.active = false;
    world->time = 0.0;

    physics_world_set_solver(world, world->solverKind);
}

/* ---------------------------------------------------------------- */
/* Bodies                                                             */
/* ---------------------------------------------------------------- */

int physics_world_add_box(
    PhysicsWorld *world,
    Vec3 center,
    Vec3 size,
    Quat orientation,
    float cellSize,
    PhysicsMaterialId materialId,
    Vec3 color
)
{
    const PhysicsMaterial *material = physics_material_get(materialId);

    if (material == NULL || world->bodyCount >= PHYSICS_MAX_BODIES)
        return -1;

    TetMesh mesh;

    if (!tetmesh_box(vec3_scale(size, 0.5f), cellSize, &mesh))
        return -1;

    int firstNode = world->nodeCount;
    int firstTet = world->tetCount;
    int firstTriangle = world->triangleCount;

    if (!reserve_nodes(world, firstNode + mesh.nodeCount) ||
        !reserve_tets(world, firstTet + mesh.tetCount) ||
        !reserve_triangles(world, firstTriangle + mesh.triangleCount))
    {
        tetmesh_free(&mesh);
        return -1;
    }

    int body = world->bodyCount++;

    for (int i = 0; i < mesh.nodeCount; ++i)
    {
        int n = firstNode + i;

        world->position[n] = vec3_add(center, quat_rotate(orientation, mesh.nodes[i]));
        world->velocity[n] = vec3(0.0f, 0.0f, 0.0f);
        world->previous[n] = world->position[n];
        world->mass[n] = 0.0f;
        world->nodeBody[n] = body;
        world->surfaceNode[n] = 0;
    }

    float totalMass = 0.0f;

    for (int t = 0; t < mesh.tetCount; ++t)
    {
        int e = firstTet + t;

        for (int k = 0; k < 4; ++k)
            world->tets[e][k] = firstNode + mesh.tets[t][k];

        Vec3 x0 = world->position[world->tets[e][0]];

        Mat3 dm = mat3_columns(vec3_sub(world->position[world->tets[e][1]], x0),
                               vec3_sub(world->position[world->tets[e][2]], x0),
                               vec3_sub(world->position[world->tets[e][3]], x0));

        float volume = mat3_determinant(dm) / 6.0f;

        world->restInverse[e] = mat3_inverse(dm);
        world->restVolume[e] = volume;
        world->tetBody[e] = body;

        /* Lumped mass: a quarter of the element's mass to each node. */
        float quarter = 0.25f * material->density * volume;

        for (int k = 0; k < 4; ++k)
            world->mass[world->tets[e][k]] += quarter;

        totalMass += material->density * volume;
    }

    for (int i = 0; i < mesh.nodeCount; ++i)
    {
        int n = firstNode + i;
        world->inverseMass[n] = world->mass[n] > 0.0f ? 1.0f / world->mass[n] : 0.0f;
    }

    for (int f = 0; f < mesh.triangleCount; ++f)
    {
        int e = firstTriangle + f;

        for (int k = 0; k < 3; ++k)
        {
            world->triangles[e][k] = firstNode + mesh.triangles[f][k];
            world->surfaceNode[world->triangles[e][k]] = 1;
        }

        world->triangleBody[e] = body;
    }

    world->nodeCount += mesh.nodeCount;
    world->tetCount += mesh.tetCount;
    world->triangleCount += mesh.triangleCount;

    world->bodies[body] = (PhysicsBody){
        .material = materialId,
        .color = color,
        .firstNode = firstNode,
        .nodeCount = mesh.nodeCount,
        .firstTet = firstTet,
        .tetCount = mesh.tetCount,
        .firstTriangle = firstTriangle,
        .triangleCount = mesh.triangleCount,
        .mass = totalMass
    };

    tetmesh_free(&mesh);

    /* The topology changed: rebuild the solver's caches. */
    physics_world_set_solver(world, world->solverKind);

    return body;
}

/* ---------------------------------------------------------------- */
/* Solvers                                                            */
/* ---------------------------------------------------------------- */

const char *physics_solver_name(PhysicsSolverKind kind)
{
    switch (kind)
    {
        case PHYSICS_SOLVER_XPBD:     return "XPBD + Neo-Hookean FEM";
        case PHYSICS_SOLVER_IMPLICIT: return "Implicit energy-momentum FEM";
        case PHYSICS_SOLVER_VBD:      return "Vertex Block Descent";
        default:                      return "unknown";
    }
}

bool physics_world_set_solver(PhysicsWorld *world, PhysicsSolverKind kind)
{
    PhysicsSolver *solver = NULL;

    switch (kind)
    {
        case PHYSICS_SOLVER_XPBD:     solver = physics_solver_xpbd_create(world); break;
        case PHYSICS_SOLVER_IMPLICIT: solver = physics_solver_implicit_create(world); break;
        case PHYSICS_SOLVER_VBD:      solver = physics_solver_vbd_create(world); break;
        default:                      return false;
    }

    if (solver == NULL)
        return false;

    if (world->solver != NULL)
        world->solver->destroy(world->solver);

    world->solver = solver;
    world->solverKind = kind;

    return true;
}

void physics_world_step(PhysicsWorld *world, float dt)
{
    if (dt <= 0.0f || world->solver == NULL)
        return;

    memcpy(world->previous, world->position, sizeof(Vec3) * (size_t)world->nodeCount);

    physics_collision_detect(world, dt);

    world->solver->step(world->solver, world, dt);

    world->time += dt;
}

/* ---------------------------------------------------------------- */
/* Shared helpers                                                     */
/* ---------------------------------------------------------------- */

float physics_world_young_modulus(
    const PhysicsWorld *world,
    PhysicsMaterialId materialId,
    bool limited
)
{
    float e = physics_material_get(materialId)->youngModulus;

    float limit = world->solverKind == PHYSICS_SOLVER_VBD
        ? world->settings.vbdStiffnessLimit
        : world->settings.stiffnessLimit;

    if (limited && limit > 0.0f)
        e = fminf(e, limit);

    return e;
}

void physics_world_body_lame(
    const PhysicsWorld *world,
    int body,
    bool limited,
    float *mu,
    float *lambda
)
{
    PhysicsMaterial material = *physics_material_get(world->bodies[body].material);

    material.youngModulus = physics_world_young_modulus(world, world->bodies[body].material, limited);

    if (limited && world->settings.poissonLimit > 0.0f)
        material.poissonRatio = fminf(material.poissonRatio, world->settings.poissonLimit);

    physics_material_lame(&material, mu, lambda);
}

Mat3 physics_world_deformation(const PhysicsWorld *world, const Vec3 *positions, int tet)
{
    const int *v = world->tets[tet];

    Vec3 x0 = positions[v[0]];

    Mat3 ds = mat3_columns(vec3_sub(positions[v[1]], x0),
                           vec3_sub(positions[v[2]], x0),
                           vec3_sub(positions[v[3]], x0));

    return mat3_mul(ds, world->restInverse[tet]);
}

void physics_tet_shape_gradients(const PhysicsWorld *world, int tet, Vec3 b[4])
{
    Mat3 inverse = world->restInverse[tet];

    b[1] = mat3_row(inverse, 0);
    b[2] = mat3_row(inverse, 1);
    b[3] = mat3_row(inverse, 2);
    b[0] = vec3_neg(vec3_add(vec3_add(b[1], b[2]), b[3]));
}

static Vec3 plane_normal(int plane)
{
    static const Vec3 NORMALS[6] = {
        {0.0f, 1.0f, 0.0f}, {0.0f, -1.0f, 0.0f},
        {1.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, -1.0f}
    };

    return NORMALS[plane];
}

static float plane_offset(const PhysicsWorld *world, int plane)
{
    switch (plane)
    {
        case 0: return -world->boundsMin.y;
        case 1: return world->boundsMax.y;
        case 2: return -world->boundsMin.x;
        case 3: return world->boundsMax.x;
        case 4: return -world->boundsMin.z;
        default: return world->boundsMax.z;
    }
}

Vec3 physics_contact_anchor(const PhysicsWorld *world, const Vec3 *x, const PhysicsContact *c)
{
    if (c->kind == PHYSICS_CONTACT_PLANE)
    {
        Vec3 n = plane_normal(c->plane);
        float distance = vec3_dot(n, x[c->node]) + plane_offset(world, c->plane);

        return vec3_madd(x[c->node], n, -distance);
    }

    const int *t = world->triangles[c->triangle];

    return vec3_add(vec3_add(vec3_scale(x[t[0]], c->bary[0]),
                             vec3_scale(x[t[1]], c->bary[1])),
                    vec3_scale(x[t[2]], c->bary[2]));
}

float physics_contact_gap(const PhysicsWorld *world, const Vec3 *x, const PhysicsContact *c)
{
    float thickness = world->settings.contactThickness;

    if (c->kind == PHYSICS_CONTACT_PLANE)
    {
        Vec3 n = plane_normal(c->plane);

        return vec3_dot(n, x[c->node]) + plane_offset(world, c->plane) - thickness;
    }

    return vec3_dot(c->normal, vec3_sub(x[c->node], physics_contact_anchor(world, x, c))) - thickness;
}

Vec3 physics_drag_point(const PhysicsWorld *world, const Vec3 *x)
{
    const int *t = world->triangles[world->drag.triangle];
    const float *b = world->drag.bary;

    return vec3_add(vec3_add(vec3_scale(x[t[0]], b[0]), vec3_scale(x[t[1]], b[1])),
                    vec3_scale(x[t[2]], b[2]));
}

float physics_body_damping(const PhysicsWorld *world, int body)
{
    if (!world->settings.materialDamping)
        return 0.0f;

    const PhysicsBody *b = &world->bodies[body];
    const PhysicsMaterial *material = physics_material_get(b->material);

    /*
     * Stiffness-proportional damping C = beta K. A mode of angular
     * frequency w then has loss factor eta = beta w; matching the
     * material's eta at the element's own frequency
     * w_e = sqrt(E / rho) / L, with L the element size.
     */
    float averageVolume = 0.0f;

    for (int t = 0; t < b->tetCount; ++t)
        averageVolume += world->restVolume[b->firstTet + t];

    averageVolume /= (float)(b->tetCount > 0 ? b->tetCount : 1);

    float size = cbrtf(6.0f * averageVolume);
    float omega = sqrtf(material->youngModulus / material->density) / fmaxf(size, 1.0e-3f);

    return material->lossFactor / omega;
}

/* ---------------------------------------------------------------- */
/* Energy                                                             */
/* ---------------------------------------------------------------- */

void physics_world_energy(const PhysicsWorld *world, PhysicsEnergy *energy)
{
    memset(energy, 0, sizeof(*energy));

    bool limited = world->solverKind != PHYSICS_SOLVER_XPBD;

    for (int i = 0; i < world->nodeCount; ++i)
    {
        energy->kinetic += 0.5f * world->mass[i] * vec3_dot(world->velocity[i], world->velocity[i]);
        energy->gravitational -= world->mass[i] * vec3_dot(world->gravity, world->position[i]);
    }

    for (int b = 0; b < world->bodyCount; ++b)
    {
        float mu;
        float lambda;

        physics_world_body_lame(world, b, limited, &mu, &lambda);

        const PhysicsBody *body = &world->bodies[b];

        for (int t = body->firstTet; t < body->firstTet + body->tetCount; ++t)
        {
            Mat3 F = physics_world_deformation(world, world->position, t);

            energy->elastic += world->restVolume[t] * neohookean_energy(F, mu, lambda);
        }
    }

    if (world->drag.active)
    {
        Vec3 d = vec3_sub(physics_drag_point(world, world->position), world->drag.target);

        energy->drag = 0.5f * world->drag.stiffness * vec3_dot(d, d);
    }

    energy->total = energy->kinetic + energy->gravitational + energy->elastic +
                    energy->contact + energy->drag;
}

/* ---------------------------------------------------------------- */
/* Picking and dragging                                               */
/* ---------------------------------------------------------------- */

bool physics_world_raycast(
    const PhysicsWorld *world,
    Vec3 origin,
    Vec3 direction,
    PhysicsRayHit *hit
)
{
    bool found = false;
    float best = 1.0e30f;

    for (int f = 0; f < world->triangleCount; ++f)
    {
        const int *t = world->triangles[f];

        Vec3 a = world->position[t[0]];
        Vec3 e1 = vec3_sub(world->position[t[1]], a);
        Vec3 e2 = vec3_sub(world->position[t[2]], a);

        /* Moller-Trumbore */
        Vec3 p = vec3_cross(direction, e2);
        float det = vec3_dot(e1, p);

        if (fabsf(det) < 1.0e-12f)
            continue;

        float inverse = 1.0f / det;
        Vec3 s = vec3_sub(origin, a);
        float u = vec3_dot(s, p) * inverse;

        if (u < 0.0f || u > 1.0f)
            continue;

        Vec3 q = vec3_cross(s, e1);
        float v = vec3_dot(direction, q) * inverse;

        if (v < 0.0f || u + v > 1.0f)
            continue;

        float distance = vec3_dot(e2, q) * inverse;

        if (distance <= 0.0f || distance >= best)
            continue;

        best = distance;
        found = true;

        hit->body = world->triangleBody[f];
        hit->triangle = f;
        hit->bary[0] = 1.0f - u - v;
        hit->bary[1] = u;
        hit->bary[2] = v;
        hit->distance = distance;
        hit->point = vec3_madd(origin, direction, distance);
    }

    return found;
}

void physics_world_drag_begin(PhysicsWorld *world, const PhysicsRayHit *hit)
{
    float mass = world->bodies[hit->body].mass;
    float omega = 2.0f * TG_PI * DRAG_FREQUENCY;

    world->drag = (PhysicsDrag){
        .active = true,
        .body = hit->body,
        .triangle = hit->triangle,
        .bary = {hit->bary[0], hit->bary[1], hit->bary[2]},
        .target = hit->point,
        .stiffness = mass * omega * omega,
        .damping = 2.0f * DRAG_DAMPING_RATIO * mass * omega
    };
}

void physics_world_drag_move(PhysicsWorld *world, Vec3 target)
{
    if (world->drag.active)
        world->drag.target = target;
}

void physics_world_drag_end(PhysicsWorld *world)
{
    world->drag.active = false;
}

Vec3 physics_world_drag_point(const PhysicsWorld *world)
{
    return physics_drag_point(world, world->position);
}
