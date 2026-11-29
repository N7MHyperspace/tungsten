/*
 * Physics library tests: mesh geometry, then for every solver energy
 * and momentum conservation, a drop onto the floor and a two-body stack.
 * Prints measurements and checks them against tolerances.
 */

#include <stdio.h>
#include <string.h>
#include <time.h>

#include "physics/tetmesh.h"
#include "physics/world.h"

static int failures = 0;

#define CHECK(condition, ...)                                               \
    do {                                                                    \
        printf("%s ", (condition) ? "ok:  " : "FAIL:");                     \
        printf(__VA_ARGS__);                                                \
        printf("\n");                                                       \
        if (!(condition)) failures++;                                       \
    } while (0)

static void test_mesh(void)
{
    TetMesh mesh;

    tetmesh_box(vec3(0.5f, 0.25f, 0.3f), 0.2f, &mesh);

    double volume = 0.0;
    int negative = 0;

    for (int t = 0; t < mesh.tetCount; ++t)
    {
        Vec3 a = mesh.nodes[mesh.tets[t][0]];
        float v = vec3_dot(vec3_sub(mesh.nodes[mesh.tets[t][1]], a),
                           vec3_cross(vec3_sub(mesh.nodes[mesh.tets[t][2]], a),
                                      vec3_sub(mesh.nodes[mesh.tets[t][3]], a))) / 6.0f;
        volume += v;
        negative += v <= 0.0f;
    }

    CHECK(negative == 0, "mesh: all %d tetrahedra positively oriented", mesh.tetCount);
    CHECK(fabs(volume - 0.3) < 1e-5, "mesh: volume %.6f m^3 (box 1 x 0.5 x 0.6 = 0.300000)", volume);

    /* Closed, consistently wound surface: every directed edge has its reverse once. */
    int unmatched = 0;
    double area = 0.0;

    for (int f = 0; f < mesh.triangleCount; ++f)
    {
        Vec3 a = mesh.nodes[mesh.triangles[f][0]];
        Vec3 n = vec3_cross(vec3_sub(mesh.nodes[mesh.triangles[f][1]], a),
                            vec3_sub(mesh.nodes[mesh.triangles[f][2]], a));
        area += 0.5 * vec3_length(n);

        /* Outward: normal points away from the centre. */
        Vec3 centre = vec3_scale(vec3_add(vec3_add(a, mesh.nodes[mesh.triangles[f][1]]),
                                          mesh.nodes[mesh.triangles[f][2]]), 1.0f / 3.0f);
        if (vec3_dot(n, centre) <= 0.0f) unmatched++;

        for (int e = 0; e < 3; ++e)
        {
            int u = mesh.triangles[f][e], v = mesh.triangles[f][(e + 1) % 3];
            int reverse = 0;

            for (int g = 0; g < mesh.triangleCount; ++g)
                for (int k = 0; k < 3; ++k)
                    if (mesh.triangles[g][k] == v && mesh.triangles[g][(k + 1) % 3] == u)
                        reverse++;

            if (reverse != 1) unmatched++;
        }
    }

    CHECK(unmatched == 0, "mesh: closed outward surface, %d triangles", mesh.triangleCount);
    CHECK(fabs(area - 2.8) < 1e-4, "mesh: area %.4f m^2 (box 2.8000)", area);

    tetmesh_free(&mesh);
}

static void big_room(PhysicsWorld *w)
{
    physics_world_init(w, vec3(-50, -50, -50), vec3(50, 50, 50));
}

/*
 * Rubber cube, no gravity, damping or friction: stretched 5% along x
 * at constant volume and spinning around y, plus a uniform drift.
 * The total energy should stay constant and the momentum exact.
 */
static void test_energy(PhysicsSolverKind kind)
{
    PhysicsWorld w;

    big_room(&w);
    w.gravity = vec3(0, 0, 0);
    w.settings.materialDamping = false;
    w.settings.friction = false;
    physics_world_set_solver(&w, kind);

    physics_world_add_box(&w, vec3(0, 0, 0), vec3(0.4f, 0.4f, 0.4f), quat_identity(),
                          0.1f, PHYSICS_MATERIAL_RUBBER, vec3(1, 0, 0));

    float lateral = 1.0f / sqrtf(1.05f);

    for (int i = 0; i < w.nodeCount; ++i)
    {
        Vec3 p = w.position[i];

        w.position[i] = vec3(p.x * 1.05f, p.y * lateral, p.z * lateral);

        /* Spin of 3 rad/s around y plus a uniform drift. */
        w.velocity[i] = vec3(1.0f + 3.0f * p.z, 0.5f, -3.0f * p.x);
    }

    PhysicsEnergy e0;
    physics_world_energy(&w, &e0);

    float elastic0 = e0.elastic;
    float maxDrift = 0.0f;
    float minElastic = elastic0;

    clock_t start = clock();

    for (int step = 0; step < 120; ++step)
    {
        physics_world_step(&w, 1.0f / 60.0f);

        PhysicsEnergy e;
        physics_world_energy(&w, &e);

        maxDrift = fmaxf(maxDrift, fabsf(e.total - e0.total) / e0.total);
        minElastic = fminf(minElastic, e.elastic);
    }

    double seconds = (double)(clock() - start) / CLOCKS_PER_SEC;

    PhysicsEnergy e1;
    physics_world_energy(&w, &e1);

    Vec3 momentum = vec3(0, 0, 0);
    float mass = 0.0f;

    for (int i = 0; i < w.nodeCount; ++i)
    {
        momentum = vec3_madd(momentum, w.velocity[i], w.mass[i]);
        mass += w.mass[i];
    }

    const char *name = physics_solver_name(kind);

    printf("      [%s] %d nodes %d tets: E0 %.2f J (elastic %.2f J), after 2 s %.2f J, "
           "max drift %.2f%%, elastic min %.0f%% of initial, %.2f ms/step\n",
           name, w.nodeCount, w.tetCount, e0.total, elastic0, e1.total, 100.0f * maxDrift,
           100.0f * minElastic / elastic0, 1000.0 * seconds / 120.0);

    /*
     * What each method guarantees:
     *   energy-momentum  energy conserved (to the solve tolerance)
     *   XPBD, VBD        stable and dissipative: energy never grows
     *   XPBD, energy-momentum: linear momentum exact; VBD approximate.
     */
    bool conservative = kind == PHYSICS_SOLVER_IMPLICIT;

    CHECK(e1.total <= e0.total * 1.02f, "[%s] energy does not grow (%.2f -> %.2f J)", name, e0.total, e1.total);

    if (conservative)
        CHECK(maxDrift < 0.01f, "[%s] energy conserved: max drift %.3f%% < 1%%", name, 100.0f * maxDrift);
    else
        printf("      [%s] dissipative method: lost %.0f%% of the energy in 2 s\n", name, 100.0f * (1.0f - e1.total / e0.total));

    float momentumError = fmaxf(fabsf(momentum.x / mass - 1.0f), fabsf(momentum.y / mass - 0.5f));

    if (kind == PHYSICS_SOLVER_VBD)
        printf("      [%s] momentum not guaranteed (unconverged Gauss-Seidel): centre velocity "
               "(%.3f, %.3f) m/s, expected (1, 0.5)\n", name, momentum.x / mass, momentum.y / mass);
    else
        CHECK(momentumError < 2e-3f, "[%s] momentum conserved: centre velocity (%.4f, %.4f) m/s, expected (1, 0.5)",
              name, momentum.x / mass, momentum.y / mass);

    physics_world_destroy(&w);
}

/* Extreme state: 10% volume change of nearly incompressible rubber. */
static void test_robustness(PhysicsSolverKind kind)
{
    PhysicsWorld w;

    big_room(&w);
    w.gravity = vec3(0, 0, 0);
    w.settings.materialDamping = false;
    physics_world_set_solver(&w, kind);

    physics_world_add_box(&w, vec3(0, 0, 0), vec3(0.4f, 0.4f, 0.4f), quat_identity(),
                          0.1f, PHYSICS_MATERIAL_RUBBER, vec3(1, 0, 0));

    for (int i = 0; i < w.nodeCount; ++i)
        w.position[i].x *= 1.1f;

    PhysicsEnergy e0;
    physics_world_energy(&w, &e0);

    float maximum = e0.total;
    bool finite = true;

    for (int step = 0; step < 120; ++step)
    {
        physics_world_step(&w, 1.0f / 60.0f);

        PhysicsEnergy e;
        physics_world_energy(&w, &e);

        finite = finite && isfinite(e.total);
        maximum = fmaxf(maximum, e.total);
    }

    const char *name = physics_solver_name(kind);

    CHECK(finite && maximum <= e0.total * 1.05f,
          "[%s] robustness: rubber with 10%% volume change (pressure ~16 MPa) stays bounded: "
          "peak energy %.1f%% of initial", name, 100.0f * maximum / e0.total);

    physics_world_destroy(&w);
}

static float min_y(const PhysicsWorld *w, int body)
{
    float m = 1e9f;
    const PhysicsBody *b = &w->bodies[body];

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        m = fminf(m, w->position[i].y);

    return m;
}

static Vec3 centre(const PhysicsWorld *w, int body)
{
    Vec3 c = vec3(0, 0, 0);
    const PhysicsBody *b = &w->bodies[body];

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        c = vec3_madd(c, w->position[i], w->mass[i] / b->mass);

    return c;
}

static bool finite_state(const PhysicsWorld *w)
{
    for (int i = 0; i < w->nodeCount; ++i)
        if (!isfinite(w->position[i].x) || !isfinite(w->position[i].y) || !isfinite(w->position[i].z))
            return false;

    return true;
}

static void test_drop(PhysicsSolverKind kind, PhysicsMaterialId material)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-3, 0, -3), vec3(3, 4, 3));
    physics_world_set_solver(&w, kind);

    int b = physics_world_add_box(&w, vec3(0, 1.2f, 0), vec3(0.4f, 0.4f, 0.4f),
                                  quat_axis_angle(vec3(1, 0, 1), 0.4f), 0.1f, material, vec3(1, 1, 1));

    float lowest = 1e9f;

    for (int step = 0; step < 480; ++step)
    {
        physics_world_step(&w, 1.0f / 60.0f);
        lowest = fminf(lowest, min_y(&w, b));
    }

    Vec3 c = centre(&w, b);
    float speed = 0.0f;

    for (int i = 0; i < w.nodeCount; ++i)
        speed = fmaxf(speed, vec3_length(w.velocity[i]));

    const char *name = physics_solver_name(kind);
    const char *mat = physics_material_get(material)->name;

    /*
     * Transient penetration at impact (4.4 m/s). XPBD's energy guard may
     * leave a node up to ~2.5 cm past the floor for one step when it
     * relieves a crushed corner; penalty methods compress their springs.
     */
    float allowed = kind == PHYSICS_SOLVER_VBD ? 0.07f : 0.03f;

    CHECK(finite_state(&w) && lowest > -allowed && fabsf(c.y - 0.205f) < 0.03f,
          "[%s] %s cube dropped from 1 m lands on the floor: centre y %.3f m (0.205 at rest), "
          "deepest point during impact %.3f m (allowed -%.2f), fastest node after 8 s %.2f m/s",
          name, mat, c.y, lowest, allowed, speed);

    physics_world_destroy(&w);
}

static void test_stack(PhysicsSolverKind kind)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-3, 0, -3), vec3(3, 4, 3));
    physics_world_set_solver(&w, kind);

    int bottom = physics_world_add_box(&w, vec3(0, 0.21f, 0), vec3(0.6f, 0.4f, 0.6f), quat_identity(),
                                       0.15f, PHYSICS_MATERIAL_WOOD, vec3(1, 1, 1));
    int top = physics_world_add_box(&w, vec3(0.1f, 0.65f, 0), vec3(0.3f, 0.3f, 0.3f), quat_identity(),
                                    0.1f, PHYSICS_MATERIAL_RUBBER, vec3(1, 1, 1));

    for (int step = 0; step < 240; ++step)
        physics_world_step(&w, 1.0f / 60.0f);

    float topBottom = min_y(&w, top);
    float bottomTop = -1e9f;
    const PhysicsBody *b = &w.bodies[bottom];

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        bottomTop = fmaxf(bottomTop, w.position[i].y);

    const char *name = physics_solver_name(kind);

    CHECK(finite_state(&w) && topBottom > bottomTop - 0.02f && topBottom < bottomTop + 0.05f,
          "[%s] rubber cube rests on a wooden block: gap %.4f m", name, topBottom - bottomTop);

    physics_world_destroy(&w);
}

/* Pick a resting cube with a ray, raise the spring target 1 m: it follows. */
static void test_drag(PhysicsSolverKind kind)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-3, 0, -3), vec3(3, 4, 3));
    physics_world_set_solver(&w, kind);

    int b = physics_world_add_box(&w, vec3(0, 0.21f, 0), vec3(0.4f, 0.4f, 0.4f), quat_identity(),
                                  0.1f, PHYSICS_MATERIAL_WOOD, vec3(1, 1, 1));

    for (int step = 0; step < 60; ++step)
        physics_world_step(&w, 1.0f / 60.0f);

    PhysicsRayHit hit;
    bool picked = physics_world_raycast(&w, vec3(0.05f, 3.0f, 0.02f), vec3(0, -1, 0), &hit);

    const char *name = physics_solver_name(kind);

    CHECK(picked && hit.body == b && fabsf(hit.point.y - 0.41f) < 0.02f,
          "[%s] ray from above picks the cube's top face at y %.3f m", name, picked ? hit.point.y : -1.0f);

    if (!picked)
    {
        physics_world_destroy(&w);
        return;
    }

    float startY = centre(&w, b).y;

    physics_world_drag_begin(&w, &hit);
    physics_world_drag_move(&w, vec3_add(hit.point, vec3(0, 1.0f, 0)));

    for (int step = 0; step < 120; ++step)
        physics_world_step(&w, 1.0f / 60.0f);

    Vec3 grabbed = physics_world_drag_point(&w);
    float raised = centre(&w, b).y - startY;

    CHECK(finite_state(&w) && raised > 0.7f && vec3_length(vec3_sub(grabbed, w.drag.target)) < 0.3f,
          "[%s] drag spring lifts the 45 kg cube by %.2f m (target +1 m), grabbed point %.2f m from the target",
          name, raised, vec3_length(vec3_sub(grabbed, w.drag.target)));

    physics_world_drag_end(&w);
    physics_world_destroy(&w);
}

int main(void)
{
    test_mesh();

    for (int k = 0; k < PHYSICS_SOLVER_COUNT; ++k)
    {
        test_energy((PhysicsSolverKind)k);
        test_robustness((PhysicsSolverKind)k);
        test_drop((PhysicsSolverKind)k, PHYSICS_MATERIAL_RUBBER);
        test_drop((PhysicsSolverKind)k, PHYSICS_MATERIAL_STEEL);
        test_stack((PhysicsSolverKind)k);
        test_drag((PhysicsSolverKind)k);
    }

    printf("%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");

    return failures ? 1 : 0;
}
