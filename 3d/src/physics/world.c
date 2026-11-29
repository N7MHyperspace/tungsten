#include "physics/world.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/collision.h"
#include "physics/contact_model.h"
#include "physics/incremental.h"
#include "physics/modal.h"
#include "physics/shape.h"
#include "physics/neohookean.h"
#include "physics/solver.h"
#include "physics/tetmesh.h"
#include "physics/thermal.h"

/* Drag spring: natural frequency with the grabbed body, and damping. */
#define DRAG_FREQUENCY 3.0f             /* Hz */
#define DRAG_DAMPING_RATIO 0.7f

/*
 * A hand pulls with a limited force: at most DRAG_MAX_ACCELERATION times
 * the body's mass, and DRAG_MAX_FORCE. The spring's anchor stays within
 * the distance giving that force of the grabbed point, moving towards the
 * user's goal. A linear spring to a target 2 m away accelerated a part at
 * ~70 g and broke the simulation.
 */
#define DRAG_MAX_ACCELERATION 30.0f     /* m/s^2, about 3 g */
#define DRAG_MAX_FORCE 150.0f           /* N                */

PhysicsSettings physics_default_settings(void)
{
    return (PhysicsSettings){
        .xpbdSubsteps = 16,
        .xpbdResolution = 1.0f,
        .nominalStep = 1.0f / 60.0f,
        .newtonIterations = 12,
        .maxStepSplits = 4,
        .cgIterations = 60,
        .cgTolerance = 1.0e-3f,
        .rigidSubsteps = 16,
        .vbdSubsteps = 4,
        .vbdIterations = 10,
        .stiffnessLimit = 2.0e8f,
        .vbdStiffnessLimit = 2.0e7f,
        .poissonLimit = 0.45f,
        .materialDamping = true,
        .friction = true,
        .restitution = true,
        .energyProjection = true,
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
    GROW_NODES(temperature)
    GROW_NODES(heatCapacity)
    GROW_NODES(nodeMaterial)
    GROW_NODES(restOffset)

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
    GROW_TETS(restInverseReference)
    GROW_TETS(restVolumeReference)
    GROW_TETS(tetMu)
    GROW_TETS(tetLambda)
    GROW_TETS(tetBeta)
    GROW_TETS(tetMaterial)
    GROW_TETS(tetTemperatureUsed)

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

    capacity = w->triangleCapacity;

    if (!grow((void **)&w->triangleMaterial, &capacity, needed, sizeof(*w->triangleMaterial)))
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

    Vec3 size = vec3_sub(boundsMax, boundsMin);
    float roomVolume = size.x * size.y * size.z;

    world->thermal = (PhysicsThermal){
        .enabled = true,
        .ambient = 293.15f,
        .wallTemperature = 293.15f,
        .airTemperature = 293.15f,
        .airHeatCapacity = 1.2f * 1005.0f * roomVolume,  /* rho c V of the air */
        .convection = 10.0f,       /* natural convection, W/(m^2 K) */
        .radiation = true,
        .wallConvection = 5.0f
    };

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
    free(world->temperature);
    free(world->heatCapacity);
    free(world->restInverseReference);
    free(world->restVolumeReference);
    free(world->tetMu);
    free(world->tetLambda);
    free(world->tetBeta);
    free(world->tets);
    free(world->restInverse);
    free(world->restVolume);
    free(world->tetBody);
    free(world->triangles);
    free(world->triangleBody);
    free(world->triangleMaterial);
    free(world->nodeMaterial);
    free(world->restOffset);
    free(world->tetMaterial);
    free(world->tetTemperatureUsed);
    free(world->contacts);

    for (int b = 0; b < PHYSICS_MAX_BODIES; ++b)
        if (world->modes[b] != NULL)
        {
            modal_free(world->modes[b]);
            free(world->modes[b]);
        }

    physics_collision_shutdown();

    memset(world, 0, sizeof(*world));
}

static void forget_modes(PhysicsWorld *world)
{
    for (int b = 0; b < PHYSICS_MAX_BODIES; ++b)
        if (world->modes[b] != NULL)
        {
            modal_free(world->modes[b]);
            free(world->modes[b]);
            world->modes[b] = NULL;
        }
}

void physics_world_clear(PhysicsWorld *world)
{
    forget_modes(world);

    world->nodeCount = 0;
    world->tetCount = 0;
    world->triangleCount = 0;
    world->bodyCount = 0;
    world->contactCount = 0;
    world->drag.active = false;
    world->heater.active = false;
    world->time = 0.0;

    PhysicsThermal *th = &world->thermal;

    th->airTemperature = th->ambient;
    th->heatToWalls = 0.0;
    th->workInput = 0.0;
    th->heatInput = 0.0;
    th->numericalError = 0.0;
    th->guardRemoved = 0.0;
    th->pending = 0.0;

    physics_world_set_solver(world, world->solverKind);
}

/* ---------------------------------------------------------------- */
/* Bodies                                                             */
/* ---------------------------------------------------------------- */

int physics_world_add_mesh(
    PhysicsWorld *world,
    const TetMesh *mesh,
    Vec3 position,
    Quat orientation,
    PhysicsMaterialId defaultMaterial,
    Vec3 color,
    PhysicsDynamics dynamics
)
{
    if (physics_material_get(defaultMaterial) == NULL || world->bodyCount >= PHYSICS_MAX_BODIES ||
        mesh->nodeCount == 0 || mesh->tetCount == 0)
        return -1;

    int firstNode = world->nodeCount;
    int firstTet = world->tetCount;
    int firstTriangle = world->triangleCount;

    if (!reserve_nodes(world, firstNode + mesh->nodeCount) ||
        !reserve_tets(world, firstTet + mesh->tetCount) ||
        !reserve_triangles(world, firstTriangle + mesh->triangleCount))
        return -1;

    int body = world->bodyCount++;

    for (int i = 0; i < mesh->nodeCount; ++i)
    {
        int n = firstNode + i;

        world->position[n] = vec3_add(position, quat_rotate(orientation, mesh->nodes[i]));
        world->velocity[n] = vec3(0.0f, 0.0f, 0.0f);
        world->previous[n] = world->position[n];
        world->mass[n] = 0.0f;
        world->nodeBody[n] = body;
        world->surfaceNode[n] = 0;
        world->nodeMaterial[n] = (int)defaultMaterial;
    }

    float totalMass = 0.0f;
    double materialMass[PHYSICS_MATERIAL_COUNT] = {0};

    for (int t = 0; t < mesh->tetCount; ++t)
    {
        int e = firstTet + t;
        int materialId = mesh->tetMaterial != NULL ? mesh->tetMaterial[t] : (int)defaultMaterial;
        const PhysicsMaterial *material = physics_material_get((PhysicsMaterialId)materialId);

        if (material == NULL)
        {
            materialId = (int)defaultMaterial;
            material = physics_material_get(defaultMaterial);
        }

        for (int k = 0; k < 4; ++k)
            world->tets[e][k] = firstNode + mesh->tets[t][k];

        Vec3 x0 = world->position[world->tets[e][0]];

        Mat3 dm = mat3_columns(vec3_sub(world->position[world->tets[e][1]], x0),
                               vec3_sub(world->position[world->tets[e][2]], x0),
                               vec3_sub(world->position[world->tets[e][3]], x0));

        float volume = mat3_determinant(dm) / 6.0f;

        world->restInverse[e] = mat3_inverse(dm);
        world->restVolume[e] = volume;
        world->restInverseReference[e] = world->restInverse[e];
        world->restVolumeReference[e] = volume;
        world->tetBody[e] = body;
        world->tetMaterial[e] = materialId;

        /*
         * Set by the material update at the start of every step; the
         * update first measures the elastic energy with the previous
         * values, so they must not be left uninitialized (zero energy
         * at rest either way).
         */
        world->tetMu[e] = 0.0f;
        world->tetLambda[e] = 0.0f;
        world->tetBeta[e] = 0.0f;
        world->tetTemperatureUsed[e] = -1.0f;   /* forces the first update */

        /* Lumped mass: a quarter of the element's mass to each node. */
        float quarter = 0.25f * material->density * volume;

        for (int k = 0; k < 4; ++k)
            world->mass[world->tets[e][k]] += quarter;

        totalMass += material->density * volume;
        materialMass[materialId] += material->density * volume;
    }

    Vec3 centre = vec3(0.0f, 0.0f, 0.0f);

    for (int i = 0; i < mesh->nodeCount; ++i)
    {
        int n = firstNode + i;
        world->inverseMass[n] = world->mass[n] > 0.0f ? 1.0f / world->mass[n] : 0.0f;
        centre = vec3_madd(centre, world->position[n], world->mass[n]);
    }

    centre = vec3_scale(centre, 1.0f / totalMass);

    for (int i = 0; i < mesh->nodeCount; ++i)
        world->restOffset[firstNode + i] = vec3_sub(world->position[firstNode + i], centre);

    /* Surface: each triangle's material is its element's; nodes take a surface material. */
    for (int f = 0; f < mesh->triangleCount; ++f)
    {
        int e = firstTriangle + f;

        for (int k = 0; k < 3; ++k)
            world->triangles[e][k] = firstNode + mesh->triangles[f][k];

        world->triangleBody[e] = body;
        world->triangleMaterial[e] = (int)defaultMaterial;
    }

    if (mesh->tetMaterial != NULL)
    {
        /* Triangle -> the element that owns it (the one using its 3 nodes). */
        for (int t = 0; t < mesh->tetCount; ++t)
        {
            const int *v = mesh->tets[t];

            for (int f = 0; f < mesh->triangleCount; ++f)
            {
                const int *tri = mesh->triangles[f];
                int shared = 0;

                for (int a = 0; a < 3; ++a)
                    for (int c = 0; c < 4; ++c)
                        shared += tri[a] == v[c];

                if (shared == 3)
                    world->triangleMaterial[firstTriangle + f] = mesh->tetMaterial[t];
            }
        }
    }

    for (int f = firstTriangle; f < firstTriangle + mesh->triangleCount; ++f)
        for (int k = 0; k < 3; ++k)
        {
            world->surfaceNode[world->triangles[f][k]] = 1;
            world->nodeMaterial[world->triangles[f][k]] = world->triangleMaterial[f];
        }

    world->nodeCount += mesh->nodeCount;
    world->tetCount += mesh->tetCount;
    world->triangleCount += mesh->triangleCount;

    /* Main material: the largest mass share. */
    int main = (int)defaultMaterial;

    for (int m = 0; m < PHYSICS_MATERIAL_COUNT; ++m)
        if (materialMass[m] > materialMass[main])
            main = m;

    world->bodies[body] = (PhysicsBody){
        .material = (PhysicsMaterialId)main,
        .color = color,
        .requested = dynamics,
        .dynamics = PHYSICS_DYNAMICS_SOFT,
        .firstNode = firstNode,
        .nodeCount = mesh->nodeCount,
        .firstTet = firstTet,
        .tetCount = mesh->tetCount,
        .firstTriangle = firstTriangle,
        .triangleCount = mesh->triangleCount,
        .mass = totalMass
    };

    if (world->modes[body] != NULL)
    {
        modal_free(world->modes[body]);
        free(world->modes[body]);
        world->modes[body] = NULL;
    }

    physics_thermal_add_body(world, body);

    /* The topology changed: resolve dynamics and rebuild the solver's caches. */
    physics_world_set_solver(world, world->solverKind);

    return body;
}

int physics_world_add_box(
    PhysicsWorld *world,
    Vec3 center,
    Vec3 size,
    Quat orientation,
    float cellSize,
    PhysicsMaterialId material,
    Vec3 color
)
{
    TetMesh mesh;

    if (physics_material_get(material) == NULL || !tetmesh_box(vec3_scale(size, 0.5f), cellSize, &mesh))
        return -1;

    /* Boxes keep their historical behaviour: soft bodies (the solver tests rely on it). */
    int body = physics_world_add_mesh(world, &mesh, center, orientation, material, color, PHYSICS_DYNAMICS_SOFT);

    tetmesh_free(&mesh);

    return body;
}

int physics_world_add_shape(
    PhysicsWorld *world,
    const Shape *shape,
    Vec3 position,
    Quat orientation,
    Vec3 color,
    PhysicsDynamics dynamics
)
{
    TetMesh mesh;

    if (!shape_mesh(shape, &mesh))
        return -1;

    int body = physics_world_add_mesh(world, &mesh, position, orientation,
                                      shape->count > 0 ? shape->parts[0].material : PHYSICS_MATERIAL_STEEL,
                                      color, dynamics);

    tetmesh_free(&mesh);

    return body;
}

const BodyModes *physics_world_body_modes(PhysicsWorld *world, int body)
{
    if (body < 0 || body >= world->bodyCount)
        return NULL;

    if (world->modes[body] == NULL)
    {
        BodyModes *modes = calloc(1, sizeof(BodyModes));

        if (modes == NULL)
            return NULL;

        if (!modal_analyze(world, body, 16000.0f, modes))
            modes->modeCount = 0;

        world->modes[body] = modes;
    }

    return world->modes[body];
}

PhysicsDynamics physics_world_auto_dynamics(const PhysicsWorld *world, int body)
{
    const PhysicsBody *b = &world->bodies[body];

    double volume = 0.0;
    float worst = 0.0f;     /* largest E / rho: the fastest elastic waves */

    for (int t = b->firstTet; t < b->firstTet + b->tetCount; ++t)
    {
        const PhysicsMaterial *m = physics_material_get((PhysicsMaterialId)world->tetMaterial[t]);

        volume += world->restVolumeReference[t];
        worst = fmaxf(worst, m->youngModulus / m->density);
    }

    float size = cbrtf(6.0f * (float)(volume / (b->tetCount > 0 ? b->tetCount : 1)));

    /* What the active soft solver resolves, as a modulus per density (m^2/s^2). */
    float resolvable;

    switch (world->solverKind)
    {
        case PHYSICS_SOLVER_XPBD:
        {
            float substep = world->settings.nominalStep /
                            (float)(world->settings.xpbdSubsteps > 0 ? world->settings.xpbdSubsteps : 1);
            float reach = world->settings.xpbdResolution * size / substep;

            resolvable = reach * reach;
            break;
        }

        case PHYSICS_SOLVER_IMPLICIT:
            resolvable = world->settings.stiffnessLimit / physics_material_get(b->material)->density;
            break;

        default:
            resolvable = world->settings.vbdStiffnessLimit / physics_material_get(b->material)->density;
            break;
    }

    return worst > resolvable ? PHYSICS_DYNAMICS_RIGID : PHYSICS_DYNAMICS_SOFT;
}

/* ---------------------------------------------------------------- */
/* Solvers                                                            */
/* ---------------------------------------------------------------- */

static void exchange_heat(PhysicsWorld *world, double energy);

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

    if ((int)kind < 0 || kind >= PHYSICS_SOLVER_COUNT)
        return false;

    /* Which bodies are rigid depends on what the solver resolves. */
    PhysicsSolverKind previousKind = world->solverKind;

    world->solverKind = kind;
    physics_rigid_resolve(world);

    switch (kind)
    {
        case PHYSICS_SOLVER_XPBD:     solver = physics_solver_xpbd_create(world); break;
        case PHYSICS_SOLVER_IMPLICIT: solver = physics_solver_implicit_create(world); break;
        case PHYSICS_SOLVER_VBD:      solver = physics_solver_vbd_create(world); break;
        default:                      return false;
    }

    if (solver == NULL)
    {
        world->solverKind = previousKind;
        physics_rigid_resolve(world);
        return false;
    }

    if (world->solver != NULL)
        world->solver->destroy(world->solver);

    world->solver = solver;
    world->solverKind = kind;

    /*
     * Stiffness limits depend on the solver; the elastic energy this
     * changes is exchanged with the heat to keep the books exact.
     */
    float change = physics_thermal_update_materials(world);

    if (world->thermal.enabled)
        exchange_heat(world, -change);

    return true;
}

/*
 * The soft solver with rigid nodes held as moving obstacles (zero inverse
 * mass). Contacts the rigid solver owns keep their results; soft bodies'
 * reactions on rigid ones are collected for the next step.
 */
static void step_soft(PhysicsWorld *world, float dt, bool anyRigid)
{
    if (!anyRigid)
    {
        world->solver->step(world->solver, world, dt);
        return;
    }

    /*
     * The soft solver only sees contacts that involve a soft body;
     * rigid-only contacts (both sides fixed for it) would have zero
     * weight. Results are copied back to their places afterwards.
     */
    PhysicsContact *all = world->contacts;
    int allCount = world->contactCount;
    int *index = malloc(sizeof(int) * (size_t)(allCount > 0 ? allCount : 1));
    PhysicsContact *soft = malloc(sizeof(PhysicsContact) * (size_t)(allCount > 0 ? allCount : 1));

    if (index == NULL || soft == NULL)
    {
        free(index);
        free(soft);
        return;
    }

    int softCount = 0;

    for (int i = 0; i < allCount; ++i)
        if (!physics_contact_rigid_owned(world, &all[i]))
        {
            all[i].compliance = physics_contact_soft_compliance(world, &all[i]);
            index[softCount] = i;
            soft[softCount++] = all[i];
        }

    for (int i = 0; i < world->nodeCount; ++i)
        if (world->bodies[world->nodeBody[i]].dynamics == PHYSICS_DYNAMICS_RIGID)
            world->inverseMass[i] = 0.0f;

    int capacity = world->contactCapacity;

    world->contacts = soft;
    world->contactCount = softCount;
    world->contactCapacity = softCount;

    world->solver->step(world->solver, world, dt);

    for (int k = 0; k < softCount; ++k)
        all[index[k]] = world->contacts[k];

    world->contacts = all;
    world->contactCount = allCount;
    world->contactCapacity = capacity;

    for (int i = 0; i < world->nodeCount; ++i)
        world->inverseMass[i] = world->mass[i] > 0.0f ? 1.0f / world->mass[i] : 0.0f;

    free(index);
    free(soft);

    /* Rigid bodies already felt the soft ones (compliant contacts in their substeps). */
    physics_rigid_update_deflection(world);
    physics_rigid_write_nodes(world);
}

/* Moves energy between heat and the elastic energy (spread by capacity). */
static void exchange_heat(PhysicsWorld *world, double energy)
{
    double capacity = 0.0;

    for (int i = 0; i < world->nodeCount; ++i)
        capacity += world->heatCapacity[i];

    if (capacity <= 0.0)
        return;

    double change = energy / capacity;

    for (int i = 0; i < world->nodeCount; ++i)
        world->temperature[i] += change;
}

/* Stiffness of a penalty contact as the energy books use it. */
static float books_contact_stiffness(const PhysicsWorld *world, const PhysicsContact *c)
{
    float step = world->settings.nominalStep;

    float h = world->solverKind == PHYSICS_SOLVER_VBD
        ? step / (float)(world->settings.vbdSubsteps > 0 ? world->settings.vbdSubsteps : 1)
        : 0.5f * step;

    return incremental_contact_stiffness(world, c, h);
}

/*
 * Gradient of the potential energy except gravity (elastic, penalty
 * contacts, drag spring): the directions in which positions store
 * energy. Gravity is left out so the projection does not move bodies.
 */
static void potential_gradient(const PhysicsWorld *world, Vec3 *gradient)
{
    for (int i = 0; i < world->nodeCount; ++i)
        gradient[i] = vec3(0.0f, 0.0f, 0.0f);

    for (int t = 0; t < world->tetCount; ++t)
    {
        /* Rigid bodies: their elastic energy is modal (float noise at true E is not strain). */
        if (world->bodies[world->tetBody[t]].dynamics == PHYSICS_DYNAMICS_RIGID)
            continue;
        const int *v = world->tets[t];
        Vec3 b[4];

        physics_tet_shape_gradients(world, t, b);

        Mat3 P = neohookean_stress(physics_world_deformation(world, world->position, t),
                                   world->tetMu[t], world->tetLambda[t]);

        for (int k = 0; k < 4; ++k)
            gradient[v[k]] = vec3_madd(gradient[v[k]], mat3_mul_vec(P, b[k]), world->restVolume[t]);
    }

    for (int i = 0; i < world->contactCount && world->solverKind != PHYSICS_SOLVER_XPBD; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        /* Hard constraints of the rigid solver are not penalty springs. */
        if (physics_contact_rigid_owned(world, c))
            continue;
        float gap = physics_contact_gap(world, world->position, c);

        if (gap >= 0.0f)
            continue;

        Vec3 g = vec3_scale(c->normal, books_contact_stiffness(world, c) * gap);

        gradient[c->node] = vec3_add(gradient[c->node], g);

        if (c->kind == PHYSICS_CONTACT_TRIANGLE)
            for (int k = 0; k < 3; ++k)
                gradient[world->triangles[c->triangle][k]] =
                    vec3_madd(gradient[world->triangles[c->triangle][k]], g, -c->bary[k]);
    }

    if (world->drag.active)
    {
        const int *t = world->triangles[world->drag.triangle];
        Vec3 g = vec3_scale(vec3_sub(physics_drag_point(world, world->position), world->drag.target),
                            world->drag.stiffness);

        for (int k = 0; k < 3; ++k)
            gradient[t[k]] = vec3_madd(gradient[t[k]], g, world->drag.bary[k]);
    }
}

/*
 * Diagonal stiffness of each node: inertia m/h^2 plus the elements'
 * (mu + lambda) V |b|^2 plus penalty contact springs. Preconditions the
 * position relaxation (a Jacobi-Newton step instead of steepest
 * descent, which zigzags between stiff contacts and soft elements).
 */
static void diagonal_stiffness(const PhysicsWorld *world, float *diagonal)
{
    float h = world->settings.nominalStep;

    for (int i = 0; i < world->nodeCount; ++i)
        diagonal[i] = world->mass[i] / (h * h);

    for (int t = 0; t < world->tetCount; ++t)
    {
        /* Rigid bodies: their elastic energy is modal (float noise at true E is not strain). */
        if (world->bodies[world->tetBody[t]].dynamics == PHYSICS_DYNAMICS_RIGID)
            continue;
        Vec3 b[4];

        physics_tet_shape_gradients(world, t, b);

        float stiffness = world->restVolume[t] * (world->tetMu[t] + world->tetLambda[t]);

        for (int k = 0; k < 4; ++k)
            diagonal[world->tets[t][k]] += stiffness * vec3_dot(b[k], b[k]);
    }

    for (int i = 0; i < world->contactCount && world->solverKind != PHYSICS_SOLVER_XPBD; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        /* Hard constraints of the rigid solver are not penalty springs. */
        if (physics_contact_rigid_owned(world, c))
            continue;

        if (physics_contact_gap(world, world->position, c) < 0.0f)
            diagonal[c->node] += books_contact_stiffness(world, c);
    }
}

/* Largest step of one position relaxation, m, and the number of rounds. */
#define GUARD_MAX_DISPLACEMENT 0.02f
#define GUARD_ROUNDS 10

/*
 * Energy guard: projects a step that created energy back onto the
 * starting energy level.
 *   1. Remove the excess from the kinetic energy relative to each
 *      body's centre of mass (velocities scaled by one factor): linear
 *      momentum and positions are untouched.
 *   2. Excess left is stored in positions (an element crushed by a
 *      hard contact, a contact that started penetrating): relax the
 *      positions along the steepest descent of the potential energy in
 *      the mass metric, dx_i = -alpha g_i / m_i, with alpha found by
 *      bisection so the energy lands on the starting level.
 */
/* Mechanical energy of one body: kinetic + gravitational + elastic (modal for rigid). */
static double body_energy(const PhysicsWorld *world, int b)
{
    const PhysicsBody *body = &world->bodies[b];
    double energy = 0.0;

    for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
        energy += 0.5 * world->mass[i] * vec3_dot(world->velocity[i], world->velocity[i]) -
                  world->mass[i] * vec3_dot(world->gravity, world->position[i]);

    if (body->dynamics == PHYSICS_DYNAMICS_RIGID)
    {
        for (int m = 0; m < world->rigid[b].modeCount; ++m)
            energy += 0.5 * world->rigid[b].omegaSquared[m] * world->rigid[b].modal[m] * world->rigid[b].modal[m];
    }
    else
    {
        for (int t = body->firstTet; t < body->firstTet + body->tetCount; ++t)
            energy += world->restVolume[t] *
                      neohookean_energy(physics_world_deformation(world, world->position, t), world->tetMu[t],
                                        world->tetLambda[t]);
    }

    return energy;
}

/*
 * Which bodies the guard may act on: those whose own energy rose during
 * the step (weights = their gains). Removing a collision's excess from
 * every body would slow bodies that touched nothing (action at a
 * distance).
 */
static void guard_weights(const PhysicsWorld *world, const double *before, double *weight)
{
    /*
     * Only bodies that touched something can have had energy created
     * (contacts and solvers create it; free flight does not). A falling
     * body's own integration error (a few mJ per step at speed) made
     * the guard take energy from its spin.
     */
    bool touched[PHYSICS_MAX_BODIES] = {false};

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        if (!c->active)
            continue;

        touched[world->nodeBody[c->node]] = true;

        if (c->kind == PHYSICS_CONTACT_TRIANGLE)
            touched[world->triangleBody[c->triangle]] = true;
    }

    if (world->drag.active)
        touched[world->drag.body] = true;

    double total = 0.0;

    for (int b = 0; b < world->bodyCount; ++b)
    {
        weight[b] = touched[b] ? fmax(body_energy(world, b) - before[b], 0.0) : 0.0;
        total += weight[b];
    }

    for (int b = 0; b < world->bodyCount; ++b)
        weight[b] = total > 0.0 ? weight[b] / total : 0.0;
}

static bool touches_wall(const PhysicsWorld *world, int body)
{
    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        if (c->active && c->kind == PHYSICS_CONTACT_PLANE && world->nodeBody[c->node] == body)
            return true;
    }

    return false;
}

static void guard_energy(PhysicsWorld *world, double startEnergy, const double *bodyBefore)
{
    PhysicsEnergy now;

    physics_world_energy(world, &now);

    double excess = (double)now.total - startEnergy;

    /*
     * Above single-precision noise: the energy is a sum of terms of
     * order |kinetic| + |gravity| + elastic, each rounded to ~1e-7.
     */
    double scaleOfTerms = fabs((double)now.kinetic) + fabs((double)now.gravitational) +
                          fabs((double)now.elastic) + fabs((double)now.contact);
    double tolerance = fmax(0.01, 1.0e-5 * scaleOfTerms);

    if (!(excess > tolerance))
        return;

    PhysicsThermal *th = &world->thermal;

    th->guardRemoved += excess;

    /* 1. Relative kinetic energy. */
    Vec3 centre[PHYSICS_MAX_BODIES];
    double relative = 0.0;

    for (int b = 0; b < world->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];
        Vec3 momentum = vec3(0.0f, 0.0f, 0.0f);

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
            momentum = vec3_madd(momentum, world->velocity[i], world->mass[i]);

        centre[b] = vec3_scale(momentum, 1.0f / body->mass);

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
        {
            Vec3 v = vec3_sub(world->velocity[i], centre[b]);
            relative += 0.5 * world->mass[i] * vec3_dot(v, v);
        }
    }

    /* Each gaining body gives back its share, from its own relative motion. */
    double weight[PHYSICS_MAX_BODIES];

    guard_weights(world, bodyBefore, weight);
    (void)relative;

    for (int b = 0; b < world->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];
        double own = 0.0;

        if (weight[b] <= 0.0)
            continue;

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
        {
            Vec3 v = vec3_sub(world->velocity[i], centre[b]);
            own += 0.5 * world->mass[i] * vec3_dot(v, v);
        }

        double take = fmin(excess * weight[b], own);
        float scale = own > 0.0 ? (float)sqrt(1.0 - take / own) : 1.0f;

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
            world->velocity[i] = vec3_add(centre[b], vec3_scale(vec3_sub(world->velocity[i], centre[b]), scale));

        /*
         * A body touching the room's walls does not conserve momentum
         * (the walls push it): what its relative motion could not give
         * back is taken from its whole motion. Otherwise a corner landing
         * that created energy kept it as a bounce.
         */
        double remaining = excess * weight[b] - take;

        if (remaining > 0.0 && touches_wall(world, b))
        {
            double total = 0.0;

            for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
                total += 0.5 * world->mass[i] * vec3_dot(world->velocity[i], world->velocity[i]);

            double removed = fmin(remaining, total);
            float whole = total > 0.0 ? (float)sqrt(1.0 - removed / total) : 1.0f;

            for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
                world->velocity[i] = vec3_scale(world->velocity[i], whole);
        }
    }

    /* 2. Positions: steepest descent of the stored energy (mass metric). */
    Vec3 *gradient = malloc(sizeof(Vec3) * (size_t)world->nodeCount);
    Vec3 *saved = malloc(sizeof(Vec3) * (size_t)world->nodeCount);
    float *diagonal = malloc(sizeof(float) * (size_t)world->nodeCount);

    if (gradient == NULL || saved == NULL || diagonal == NULL)
    {
        free(gradient);
        free(saved);
        free(diagonal);
        return;
    }

    for (int round = 0; round < GUARD_ROUNDS; ++round)
    {
        physics_world_energy(world, &now);

        double current = now.total;

        if (current - startEnergy <= tolerance)
            break;

        potential_gradient(world, gradient);
        diagonal_stiffness(world, diagonal);

        float longest = 0.0f;

        for (int i = 0; i < world->nodeCount; ++i)
        {
            /*
             * Jacobi-preconditioned descent direction (alpha = 1: Newton);
             * gaining soft bodies only. A rigid body stores no relaxable
             * energy in its nodes, and moving them one by one made the
             * next step fit it slightly rotated: a resting I-beam started
             * to wobble, then exploded.
             */
            int owner = world->nodeBody[i];
            bool relax = weight[owner] > 0.0 && world->bodies[owner].dynamics != PHYSICS_DYNAMICS_RIGID;

            gradient[i] = relax ? vec3_scale(gradient[i], -1.0f / diagonal[i]) : vec3(0.0f, 0.0f, 0.0f);
            longest = fmaxf(longest, vec3_length(gradient[i]));
            saved[i] = world->position[i];
        }

        if (!(longest > 0.0f))
            break;

        /* Energy along the descent: E(alpha). */
#define GUARD_ENERGY_AT(alpha, out)                                                      \
        do {                                                                            \
            for (int i_ = 0; i_ < world->nodeCount; ++i_)                               \
                world->position[i_] = vec3_madd(saved[i_], gradient[i_], (alpha));      \
            physics_world_energy(world, &now);                                         \
            (out) = isfinite(now.total) ? (double)now.total : 1.0e30;                   \
        } while (0)


        /* Golden-section search for the lowest energy on [0, alphaMax]. */
        const float ratio = 0.6180340f;
        float a = 0.0f;
        /* alpha = 1 is a Jacobi-Newton step; never move a node more than the cap. */
        float b = fminf(1.5f, GUARD_MAX_DISPLACEMENT / longest);
        float c = b - ratio * (b - a);
        float d = a + ratio * (b - a);
        double fc, fd;

        GUARD_ENERGY_AT(c, fc);
        GUARD_ENERGY_AT(d, fd);

        for (int iteration = 0; iteration < 20; ++iteration)
        {
            if (fc < fd)
            {
                b = d; d = c; fd = fc;
                c = b - ratio * (b - a);
                GUARD_ENERGY_AT(c, fc);
            }
            else
            {
                a = c; c = d; fc = fd;
                d = a + ratio * (b - a);
                GUARD_ENERGY_AT(d, fd);
            }
        }

        float best = fc < fd ? c : d;
        double bestEnergy = fc < fd ? fc : fd;

        if (!(bestEnergy < current))
        {
            /* No improvement along this direction: keep the state. */
            for (int i = 0; i < world->nodeCount; ++i)
                world->position[i] = saved[i];
            break;
        }

        if (bestEnergy - startEnergy <= tolerance)
        {
            /* Land on the starting level: bisection on [0, best]. */
            float low = 0.0f;
            float high = best;
            double value;

            for (int iteration = 0; iteration < 20; ++iteration)
            {
                float alpha = 0.5f * (low + high);

                GUARD_ENERGY_AT(alpha, value);

                if (value - startEnergy > tolerance)
                    low = alpha;
                else
                    high = alpha;
            }

            GUARD_ENERGY_AT(high, value);
            (void)value;
            break;
        }

        GUARD_ENERGY_AT(best, bestEnergy);
#undef GUARD_ENERGY_AT
    }

    /*
     * The relaxation may leave a node a little past a wall (it has to
     * move freely to relieve a crushed element; clamping it back would
     * re-crush the element and restore the excess). XPBD's hard
     * contacts put it back in the next substep.
     */

    free(gradient);
    free(saved);
    free(diagonal);
}

static void drag_follow(PhysicsWorld *world);

void physics_world_step(PhysicsWorld *world, float dt)
{
    if (dt <= 0.0f || world->solver == NULL)
        return;

    drag_follow(world);

    /*
     * Materials follow the temperatures. The elastic energy this changes
     * (thermoelastic exchange) is taken from, or given to, the heat.
     */
    float thermoelastic = physics_thermal_update_materials(world);

    if (world->thermal.enabled)
        exchange_heat(world, -thermoelastic);

    PhysicsEnergy before;
    double bodyBefore[PHYSICS_MAX_BODIES];

    physics_world_energy(world, &before);

    if (world->settings.energyProjection)
        for (int b = 0; b < world->bodyCount; ++b)
            bodyBefore[b] = body_energy(world, b);

    memcpy(world->previous, world->position, sizeof(Vec3) * (size_t)world->nodeCount);

    physics_collision_detect(world, dt);

    bool anyRigid = physics_world_has_dynamics(world, PHYSICS_DYNAMICS_RIGID);
    bool anySoft = physics_world_has_dynamics(world, PHYSICS_DYNAMICS_SOFT);

    /* Rigid bodies first: they move, then act as obstacles for the soft solver. */
    if (anyRigid)
        physics_rigid_step(world, dt);

    if (anySoft)
    {
        step_soft(world, dt, anyRigid);
    }

    if (world->settings.energyProjection)
        guard_energy(world, (double)before.total, bodyBefore);


    PhysicsEnergy after;

    physics_world_energy(world, &after);

    /* Whatever mechanical energy disappeared becomes heat. */
    physics_thermal_step(world, dt, (double)before.total - (double)after.total);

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
        : world->solverKind == PHYSICS_SOLVER_IMPLICIT
            ? world->settings.stiffnessLimit
            : 0.0f;   /* XPBD: resolvable-stiffness cap, see thermal.c */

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

    for (int i = 0; i < world->nodeCount; ++i)
    {
        energy->kinetic += 0.5f * world->mass[i] * vec3_dot(world->velocity[i], world->velocity[i]);
        energy->gravitational -= world->mass[i] * vec3_dot(world->gravity, world->position[i]);
    }

    /* Rigid bodies: quasi-static modal deflection energy, 1/2 sum omega^2 q^2. */
    for (int b = 0; b < world->bodyCount; ++b)
        if (world->bodies[b].dynamics == PHYSICS_DYNAMICS_RIGID)
            for (int m = 0; m < world->rigid[b].modeCount; ++m)
                energy->elastic += 0.5f * world->rigid[b].omegaSquared[m] * world->rigid[b].modal[m] * world->rigid[b].modal[m];

    for (int t = 0; t < world->tetCount; ++t)
    {
        /* Rigid bodies: their elastic energy is modal (float noise at true E is not strain). */
        if (world->bodies[world->tetBody[t]].dynamics == PHYSICS_DYNAMICS_RIGID)
            continue;
        Mat3 F = physics_world_deformation(world, world->position, t);

        energy->elastic += world->restVolume[t] * neohookean_energy(F, world->tetMu[t], world->tetLambda[t]);
    }

    if (world->drag.active)
    {
        Vec3 d = vec3_sub(physics_drag_point(world, world->position), world->drag.target);

        energy->drag = 0.5f * world->drag.stiffness * vec3_dot(d, d);
    }

    /*
     * Contact springs of the penalty solvers: a penetrating node stores
     * 1/2 k gap^2 (XPBD contacts are hard projections and store none).
     */
    for (int i = 0; i < world->contactCount && world->solverKind != PHYSICS_SOLVER_XPBD; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        /* Hard constraints of the rigid solver are not penalty springs. */
        if (physics_contact_rigid_owned(world, c))
            continue;

        float gap = physics_contact_gap(world, world->position, c);

        if (gap >= 0.0f)
            continue;

        energy->contact += 0.5f * books_contact_stiffness(world, c) * gap * gap;
    }

    energy->total = energy->kinetic + energy->gravitational + energy->elastic +
                    energy->contact + energy->drag;

    const PhysicsThermal *th = &world->thermal;

    energy->heat = physics_thermal_stored_heat(world);
    energy->balance = (double)energy->total + energy->heat + th->heatToWalls +
                      th->pending - th->workInput - th->heatInput;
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
        .goal = hit->point,
        .stiffness = mass * omega * omega,
        .damping = 2.0f * DRAG_DAMPING_RATIO * mass * omega
    };

    world->drag.reach = fminf(DRAG_MAX_ACCELERATION * mass, DRAG_MAX_FORCE) / world->drag.stiffness;
}

static float drag_energy(const PhysicsWorld *world)
{
    Vec3 d = vec3_sub(physics_drag_point(world, world->position), world->drag.target);

    return 0.5f * world->drag.stiffness * vec3_dot(d, d);
}

void physics_world_drag_move(PhysicsWorld *world, Vec3 target)
{
    if (!world->drag.active)
        return;

    world->drag.goal = target;
}

/* Moves the spring's anchor towards the goal, within the force cap (work done by the user). */
static void drag_follow(PhysicsWorld *world)
{
    if (!world->drag.active)
        return;

    Vec3 point = physics_drag_point(world, world->position);
    Vec3 offset = vec3_sub(world->drag.goal, point);
    float distance = vec3_length(offset);

    if (distance > world->drag.reach)
        offset = vec3_scale(offset, world->drag.reach / distance);

    /* Moving the target is work done by the user on the spring. */
    float before = drag_energy(world);

    world->drag.target = vec3_add(point, offset);

    world->thermal.workInput += drag_energy(world) - before;
}

void physics_world_drag_end(PhysicsWorld *world)
{
    /* Releasing the spring takes its stored energy away with it. */
    if (world->drag.active)
        world->thermal.workInput -= drag_energy(world);

    world->drag.active = false;
}

void physics_world_heat(PhysicsWorld *world, const PhysicsRayHit *hit, float power)
{
    world->heater = (PhysicsHeater){
        .active = true,
        .triangle = hit->triangle,
        .bary = {hit->bary[0], hit->bary[1], hit->bary[2]},
        .power = power
    };
}

void physics_world_heat_off(PhysicsWorld *world)
{
    world->heater.active = false;
}

void physics_world_temperature_range(const PhysicsWorld *world, float *minimum, float *maximum)
{
    *minimum = world->thermal.ambient;
    *maximum = world->thermal.ambient;

    for (int i = 0; i < world->nodeCount; ++i)
    {
        *minimum = fminf(*minimum, (float)world->temperature[i]);
        *maximum = fmaxf(*maximum, (float)world->temperature[i]);
    }
}

Vec3 physics_world_drag_point(const PhysicsWorld *world)
{
    return physics_drag_point(world, world->position);
}
