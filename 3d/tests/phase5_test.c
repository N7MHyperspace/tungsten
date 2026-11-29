/*
 * Phase 5 verification: geometry builder, auto-select, modal analysis,
 * rigid + modal solver, soft-rigid coupling, the workshop scene.
 *
 * Each block tests one hypothesis of docs/phase5.md and prints CONFIRMED
 * or REFUTED with the measured numbers. Hard requirements (finite,
 * no tunnelling, objects come to rest) count as failures.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "physics/modal.h"
#include "physics/shape.h"
#include "physics/world.h"
#include "world/workshop.h"

#define STEP (1.0f / 60.0f)

#ifdef __EMSCRIPTEN__
#define BUILD_NAME "WebAssembly"
#else
#define BUILD_NAME "native"
#endif

static int failures = 0;

static void require(bool ok, const char *what)
{
    if (!ok)
    {
        printf("FAIL: %s\n", what);
        failures++;
    }
}

static void verdict(const char *hypothesis, bool confirmed, const char *detail)
{
    printf("%-4s %-9s %s\n", hypothesis, confirmed ? "CONFIRMED" : "REFUTED", detail);
}

static double seconds(void)
{
    return (double)clock() / (double)CLOCKS_PER_SEC;
}

/* ---------------------------------------------------------------- */

static double mesh_volume(const TetMesh *m, double *smallest)
{
    double volume = 0.0;

    *smallest = 1e30;

    for (int t = 0; t < m->tetCount; ++t)
    {
        Vec3 a = m->nodes[m->tets[t][0]], b = m->nodes[m->tets[t][1]];
        Vec3 c = m->nodes[m->tets[t][2]], d = m->nodes[m->tets[t][3]];
        double v = vec3_dot(vec3_sub(b, a), vec3_cross(vec3_sub(c, a), vec3_sub(d, a))) / 6.0;

        volume += v;
        *smallest = fmin(*smallest, v);
    }

    return volume;
}

static void test_mesher(void)
{
    Shape rod, beam;
    TetMesh m;
    double smallest[2];

    shape_init(&rod, vec3(0.005f, 0.025f, 0.005f));
    shape_cylinder(&rod, vec3(0, 0, 0), 0.015f, 0.5f, quat_identity(), PHYSICS_MATERIAL_STEEL);
    require(shape_mesh(&rod, &m), "rod meshes");
    double rodError = mesh_volume(&m, &smallest[0]) / (3.14159265 * 0.015 * 0.015 * 0.5) - 1.0;
    tetmesh_free(&m);

    shape_init(&beam, vec3(46.0f / 7000.0f, 0.08f / 13.0f, 0.03f));
    shape_i_beam(&beam, vec3(0, 0, 0), 0.08f, 0.046f, 0.006f, 0.006f, 0.6f, quat_identity(), PHYSICS_MATERIAL_ALUMINUM);
    require(shape_mesh(&beam, &m), "I-beam meshes");
    double beamError = mesh_volume(&m, &smallest[1]) / ((0.046 * 0.012 + 0.068 * 0.006) * 0.6) - 1.0;
    tetmesh_free(&m);

    char detail[256];

    snprintf(detail, sizeof(detail), "volume vs exact: round rod (6 cells across) %+.1f%%, I-beam (6 mm walls) %+.1f%%, smallest element %.1e / %.1e m^3",
             100.0 * rodError, 100.0 * beamError, smallest[0], smallest[1]);
    verdict("H1", fabs(rodError) < 0.03 && fabs(beamError) < 0.03 && smallest[0] > 0 && smallest[1] > 0, detail);
    require(smallest[0] > 0 && smallest[1] > 0, "no inverted elements");
}

/* ---------------------------------------------------------------- */

static void test_modal_solvers(void)
{
    static PhysicsWorld w;
    Shape s;

    physics_world_init(&w, vec3(-5, -5, -5), vec3(5, 5, 5));
    shape_init(&s, vec3(0.005f, 0.005f, 0.025f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.04f, 0.01f, 0.30f), quat_identity(), PHYSICS_MATERIAL_COPPER);
    int b = physics_world_add_shape(&w, &s, vec3(0, 0, 0), quat_identity(), vec3(1, 1, 1), PHYSICS_DYNAMICS_SOFT);

    BodyModes dense, lanczos, subspace;
    double t0 = seconds();
    bool okDense = modal_analyze_dense(&w, b, 1e6f, &dense);
    double t1 = seconds();
    bool okLanczos = modal_analyze(&w, b, 1e6f, &lanczos);
    double t2 = seconds();
    bool okSubspace = modal_analyze_subspace(&w, b, 1e6f, &subspace);
    double t3 = seconds();

    require(okDense && okLanczos && okSubspace, "the three modal solvers succeed");

    float worstL = 0.0f, worstS = 0.0f;
    int compared = dense.modeCount < 12 ? dense.modeCount : 12;

    for (int m = 0; m < compared; ++m)
    {
        worstL = fmaxf(worstL, m < lanczos.modeCount ? fabsf(lanczos.frequency[m] / dense.frequency[m] - 1.0f) : 1.0f);
        worstS = fmaxf(worstS, m < subspace.modeCount ? fabsf(subspace.frequency[m] / dense.frequency[m] - 1.0f) : 1.0f);
    }

    char detail[320];

    snprintf(detail, sizeof(detail), "copper bar, %d dofs, first %d modes vs dense (f1 %.0f Hz): Lanczos within %.4f%%, subspace within %.4f%%; dense %.2f s, Lanczos %.2f s, subspace %.2f s",
             3 * w.bodies[b].nodeCount, compared, dense.frequency[0], 100.0f * worstL, 100.0f * worstS, t1 - t0, t2 - t1, t3 - t2);
    verdict("H3", worstL < 0.001f && worstS < 0.001f, detail);

    modal_free(&dense);
    modal_free(&lanczos);
    modal_free(&subspace);
    physics_world_destroy(&w);
}

/* ---------------------------------------------------------------- */

/* Linear and angular momentum of a body, summed in double. */
static void momenta(const PhysicsWorld *w, const PhysicsBody *b, double p[3], double l[3])
{
    for (int k = 0; k < 3; ++k)
        p[k] = l[k] = 0.0;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        double m = w->mass[i];
        Vec3 x = w->position[i], v = w->velocity[i];

        p[0] += m * v.x; p[1] += m * v.y; p[2] += m * v.z;
        l[0] += m * ((double)x.y * v.z - (double)x.z * v.y);
        l[1] += m * ((double)x.z * v.x - (double)x.x * v.z);
        l[2] += m * ((double)x.x * v.y - (double)x.y * v.x);
    }
}

static double distance3(const double a[3], const double b[3])
{
    return sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

static void test_tumbling(void)
{
    static PhysicsWorld w;
    Shape s;

    physics_world_init(&w, vec3(-20, -20, -20), vec3(20, 20, 20));
    w.gravity = vec3(0, 0, 0);
    shape_init(&s, vec3(0.02f, 0.02f, 0.01f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.4f, 0.2f, 0.05f), quat_identity(), PHYSICS_MATERIAL_ALUMINUM);
    int p = physics_world_add_shape(&w, &s, vec3(0, 0, 0), quat_identity(), vec3(1, 1, 1), PHYSICS_DYNAMICS_RIGID);

    const PhysicsBody *b = &w.bodies[p];

    /* Spin about the intermediate axis (y) with a small perturbation. */
    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        w.velocity[i] = vec3_add(vec3(0.3f, 0.0f, 0.0f), vec3_cross(vec3(0.05f, 8.0f, 0.05f), w.restOffset[i]));

    PhysicsEnergy e0, e;
    double p0[3], l0[3];

    momenta(&w, b, p0, l0);

    physics_world_energy(&w, &e0);

    float worstE = 0, worstL = 0, worstP = 0, lowest = 1;

    for (int step = 0; step < 600; ++step)
    {
        physics_world_step(&w, STEP);
        physics_world_energy(&w, &e);

        double pm[3], l[3];

        momenta(&w, b, pm, l);

        worstE = fmaxf(worstE, fabsf(e.kinetic / e0.kinetic - 1.0f));
        worstL = fmaxf(worstL, (float)(distance3(l, l0) / sqrt(l0[0] * l0[0] + l0[1] * l0[1] + l0[2] * l0[2])));
        worstP = fmaxf(worstP, (float)(distance3(pm, p0) / sqrt(p0[0] * p0[0] + p0[1] * p0[1] + p0[2] * p0[2])));
        lowest = fminf(lowest, quat_rotate(w.rigid[p].orientation, vec3(0, 1, 0)).y);
    }

    char detail[256];

    snprintf(detail, sizeof(detail), "free plate spun about its intermediate axis, 10 s: momentum %.4f%%, angular momentum %.2f%%, energy %.2f%%; axis flips (y-component reaches %.2f)",
             100.0f * worstP, 100.0f * worstL, 100.0f * worstE, lowest);
    verdict("H5", worstP < 1e-3f && worstL < 0.01f && worstE < 0.01f && lowest < -0.9f, detail);

    physics_world_destroy(&w);
}

/* ---------------------------------------------------------------- */

/* A cylinder (local y axis) turned to lie along z. */
static Quat around_x(void)
{
    return quat_axis_angle(vec3(1, 0, 0), 0.5f * 3.14159265f);
}

static void test_deflection(void)
{
    static PhysicsWorld w;
    Shape s;

    physics_world_init(&w, vec3(-1, 0, -1), vec3(1, 1, 1));

    /* Two aluminium blocks 360 mm apart, the plank on them, the rod across its middle. */
    shape_init(&s, vec3(0.02f, 0.02f, 0.02f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.04f, 0.04f, 0.12f), quat_identity(), PHYSICS_MATERIAL_ALUMINUM);
    physics_world_add_shape(&w, &s, vec3(-0.18f, 0.025f, 0), quat_identity(), vec3(1, 1, 1), PHYSICS_DYNAMICS_AUTO);
    physics_world_add_shape(&w, &s, vec3(0.18f, 0.025f, 0), quat_identity(), vec3(1, 1, 1), PHYSICS_DYNAMICS_AUTO);

    shape_init(&s, vec3(0.02f, 0.005f, 0.02f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.40f, 0.02f, 0.10f), quat_identity(), PHYSICS_MATERIAL_WOOD);
    int plank = physics_world_add_shape(&w, &s, vec3(0, 0.061f, 0), quat_identity(), vec3(1, 1, 1), PHYSICS_DYNAMICS_AUTO);

    shape_init(&s, vec3(0.005f, 0.025f, 0.005f));
    shape_cylinder(&s, vec3(0, 0, 0), 0.015f, 0.12f, quat_identity(), PHYSICS_MATERIAL_STEEL);
    int rod = physics_world_add_shape(&w, &s, vec3(0, 0.093f, 0), around_x(), vec3(1, 1, 1), PHYSICS_DYNAMICS_AUTO);

    for (int step = 0; step < 240; ++step)
        physics_world_step(&w, STEP);

    /* Deflection of the plank's mid line relative to the support lines, rest frame y. */
    const PhysicsRigidState *r = &w.rigid[plank];
    const PhysicsBody *b = &w.bodies[plank];
    double mid = 0.0, ends = 0.0;
    int midCount = 0, endCount = 0;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        Vec3 x = w.restOffset[i];
        float u = 0.0f;

        for (int m = 0; m < r->modeCount; ++m)
            u += r->modal[m] * r->shape[m][3 * (i - b->firstNode) + 1];

        if (fabsf(x.x) < 0.011f)
        {
            mid += u;
            midCount++;
        }
        else if (fabsf(fabsf(x.x) - 0.18f) < 0.011f)
        {
            ends += u;
            endCount++;
        }
    }

    double deflection = (ends / endCount) - (mid / midCount);
    double load = w.bodies[rod].mass * 9.81;
    double inertia = 0.10 * 0.02 * 0.02 * 0.02 / 12.0;
    double theory = load * 0.36 * 0.36 * 0.36 / (48.0 * 11e9 * inertia);

    char detail[256];

    snprintf(detail, sizeof(detail), "oak plank on supports 360 mm apart, %.2f kg steel rod on the middle: midspan deflection %.1f um, beam theory %.1f um (ratio %.2f)",
             w.bodies[rod].mass, 1e6 * deflection, 1e6 * theory, deflection / theory);
    verdict("H7", deflection > 0.5 * theory && deflection < 2.0 * theory, detail);

    physics_world_destroy(&w);
}

/* ---------------------------------------------------------------- */

static void test_workshop(void)
{
    static PhysicsWorld w;
    int body[WORKSHOP_OBJECT_COUNT];

    physics_world_init(&w, vec3(WORKSHOP_MIN_X, 0, WORKSHOP_MIN_Z), vec3(WORKSHOP_MAX_X, WORKSHOP_HEIGHT, WORKSHOP_MAX_Z));

    double t0 = seconds();

    require(workshop_populate(&w, body), "workshop builds");

    double build = seconds() - t0;

    /* H2: auto-select. */
    int rigid = 0, soft = 0;
    char list[1024];
    int length = 0;

    for (int i = 0; i < WORKSHOP_OBJECT_COUNT; ++i)
    {
        bool isRigid = w.bodies[body[i]].dynamics == PHYSICS_DYNAMICS_RIGID;

        rigid += isRigid;
        soft += !isRigid;
        length += snprintf(list + length, sizeof(list) - (size_t)length, "%s%s: %s (%d nodes, %.3f kg)",
                           i ? "; " : "", workshop_object_name((WorkshopObject)i), isRigid ? "rigid" : "soft",
                           w.bodies[body[i]].nodeCount, w.bodies[body[i]].mass);
    }

    printf("     %s\n", list);

    char detail[512];

    snprintf(detail, sizeof(detail), "auto-select: %d rigid + modal, %d soft (expected 8 and the gel pad)", rigid, soft);
    verdict("H2", rigid == WORKSHOP_OBJECT_COUNT - 1 && soft == 1 &&
                  w.bodies[body[WORKSHOP_GEL_PAD]].dynamics == PHYSICS_DYNAMICS_SOFT, detail);

    snprintf(detail, sizeof(detail), "workshop built in %.2f s (meshing + modal analysis of %d bodies, %d nodes, %d elements), %s",
             build, w.bodyCount, w.nodeCount, w.tetCount, BUILD_NAME);
    verdict("H4", build < 2.0, detail);

    /* H6, H8, H9: run 10 s (cost measured over the first 6 s, rest checked at the end). */
    PhysicsEnergy e0, e;

    physics_world_energy(&w, &e0);

    double start = e0.total + e0.heat;
    double highest = -1e30;
    double stepTime = 0.0;
    float deepest = 1e9f;
    float deepestSoft = 1e9f;

    for (int step = 0; step < 600; ++step)
    {
        double t = seconds();

        physics_world_step(&w, STEP);

        if (step < 360)
            stepTime += seconds() - t;

        physics_world_energy(&w, &e);
        highest = fmax(highest, (double)e.total);

        for (int i = 0; i < w.nodeCount; ++i)
            if (w.bodies[w.nodeBody[i]].dynamics == PHYSICS_DYNAMICS_RIGID)
                deepest = fminf(deepest, w.position[i].y);
            else
                deepestSoft = fminf(deepestSoft, w.position[i].y);

        require(isfinite(e.total), "workshop stays finite");

        if (!isfinite(e.total))
            break;
    }

    float fastest = 0.0f;
    int fastestBody = -1;

    for (int i = 0; i < w.nodeCount; ++i)
    {
        float v = vec3_length(w.velocity[i]);

        if (v > fastest && w.bodies[w.nodeBody[i]].dynamics == PHYSICS_DYNAMICS_RIGID)
        {
            fastest = v;
            fastestBody = w.nodeBody[i];
        }
    }

    float transient = w.settings.contactThickness - deepest;
    float resting = 1e9f;

    for (int i = 0; i < w.nodeCount; ++i)
        if (w.bodies[w.nodeBody[i]].dynamics == PHYSICS_DYNAMICS_RIGID)
            resting = fminf(resting, w.position[i].y);

    float penetration = fmaxf(w.settings.contactThickness - resting, 0.0f);

    snprintf(detail, sizeof(detail), "workshop at rest after 10 s (the rubber puck rolls on its edge for ~9 s: no rolling resistance): fastest rigid node %.1f mm/s (%s), rigid floor penetration %.1f mm; transient during impacts %.1f mm (rigid), %.1f mm (gel)",
             1000.0f * fastest, fastestBody >= 0 ? workshop_object_name((WorkshopObject)fastestBody) : "-", 1000.0f * penetration,
             1000.0f * transient, 1000.0f * (w.settings.contactThickness - deepestSoft));
    verdict("H6", fastest < 0.005f && penetration < 0.002f, detail);
    require(transient < 0.02f, "nothing falls through the floor");

    snprintf(detail, sizeof(detail), "gel pad under the steel rod: mechanical energy never above its start (highest %+.3f J vs start %.3f J)",
             highest - e0.total, e0.total);
    verdict("H8", highest <= e0.total + 0.01 + 1e-5 * fabs(e0.total), detail);

    (void)start;

    snprintf(detail, sizeof(detail), "workshop step %.2f ms mean over the first 6 s (drops and impacts included), %s",
             1000.0 * stepTime / 360.0, BUILD_NAME);
    verdict("H9", stepTime / 360.0 < 0.008, detail);

    physics_world_destroy(&w);
}

/* ---------------------------------------------------------------- */
/* Random throws of the thin PTFE sheet (H10)                         */
/* ---------------------------------------------------------------- */

static unsigned int throwSeed = 7u;

static float random_between(float a, float b)
{
    throwSeed = throwSeed * 1664525u + 1013904223u;
    return a + (b - a) * (float)(throwSeed >> 8) / 16777216.0f;
}

/* Reference free rigid body (body frame): Euler's equations and the quaternion, RK4. */
typedef struct { double q[4]; double w[3]; } Spin;

static double referenceInertia[3][3], referenceInverse[3][3];

static void quaternion_product(const double a[4], const double b[4], double o[4])
{
    o[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    o[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    o[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    o[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
}

static void spin_rate(const Spin *s, Spin *d)
{
    double l[3];

    for (int i = 0; i < 3; ++i)
    {
        l[i] = 0.0;

        for (int j = 0; j < 3; ++j)
            l[i] += referenceInertia[i][j] * s->w[j];
    }

    double c[3] = {s->w[1] * l[2] - s->w[2] * l[1], s->w[2] * l[0] - s->w[0] * l[2], s->w[0] * l[1] - s->w[1] * l[0]};

    for (int i = 0; i < 3; ++i)
    {
        d->w[i] = 0.0;

        for (int j = 0; j < 3; ++j)
            d->w[i] -= referenceInverse[i][j] * c[j];
    }

    double w[4] = {s->w[0], s->w[1], s->w[2], 0.0}, o[4];

    quaternion_product(s->q, w, o);

    for (int i = 0; i < 4; ++i)
        d->q[i] = 0.5 * o[i];
}

static void spin_step(Spin *s, double h)
{
    Spin k[4], t;
    const double f[4] = {0.0, 0.5, 0.5, 1.0};

    for (int stage = 0; stage < 4; ++stage)
    {
        t = *s;

        if (stage > 0)
        {
            for (int i = 0; i < 4; ++i) t.q[i] += f[stage] * h * k[stage - 1].q[i];
            for (int i = 0; i < 3; ++i) t.w[i] += f[stage] * h * k[stage - 1].w[i];
        }

        spin_rate(&t, &k[stage]);
    }

    for (int i = 0; i < 4; ++i) s->q[i] += h / 6.0 * (k[0].q[i] + 2 * k[1].q[i] + 2 * k[2].q[i] + k[3].q[i]);
    for (int i = 0; i < 3; ++i) s->w[i] += h / 6.0 * (k[0].w[i] + 2 * k[1].w[i] + 2 * k[2].w[i] + k[3].w[i]);

    double n = sqrt(s->q[0] * s->q[0] + s->q[1] * s->q[1] + s->q[2] * s->q[2] + s->q[3] * s->q[3]);

    for (int i = 0; i < 4; ++i)
        s->q[i] /= n;
}

static int sheet(PhysicsWorld *w, Vec3 at)
{
    Shape s;

    shape_init(&s, vec3(0.02f, 0.003f, 0.02f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.20f, 0.003f, 0.20f), quat_identity(), PHYSICS_MATERIAL_PTFE);

    return physics_world_add_shape(w, &s, at, quat_identity(), vec3(1, 1, 1), PHYSICS_DYNAMICS_AUTO);
}

static void throw_body(PhysicsWorld *w, int b, Vec3 v0, Vec3 omega)
{
    const PhysicsBody *body = &w->bodies[b];

    for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
        w->velocity[i] = vec3_add(v0, vec3_cross(omega, w->restOffset[i]));
}

static void test_throws(void)
{
    static PhysicsWorld w;
    float worstCentre = 0.0f, worstAngle = 0.0f, worstMomentum = 0.0f;

    /* Free flight: 20 random throws, 1 s, against exact references. */
    for (int k = 0; k < 20; ++k)
    {
        physics_world_init(&w, vec3(-50, -50, -50), vec3(50, 50, 50));

        int b = sheet(&w, vec3(0, 0, 0));
        Vec3 v0 = vec3(random_between(-3, 3), random_between(2, 6), random_between(-3, 3));
        Vec3 omega = vec3(random_between(-20, 20), random_between(-20, 20), random_between(-20, 20));

        throw_body(&w, b, v0, omega);

        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
            {
                Vec3 ci = mat3_column(w.rigid[b].inertia, j), cv = mat3_column(w.rigid[b].inverseInertia, j);

                referenceInertia[i][j] = i == 0 ? ci.x : i == 1 ? ci.y : ci.z;
                referenceInverse[i][j] = i == 0 ? cv.x : i == 1 ? cv.y : cv.z;
            }

        Vec3 c0 = w.rigid[b].centre;
        Spin reference = {{0, 0, 0, 1}, {omega.x, omega.y, omega.z}};

        for (int step = 1; step <= 60; ++step)
        {
            physics_world_step(&w, STEP);

            for (int r = 0; r < 100; ++r)
                spin_step(&reference, STEP / 100.0);

            double t = step * (double)STEP;
            Vec3 exact = vec3((float)(c0.x + v0.x * t), (float)(c0.y + v0.y * t - 0.5 * 9.81 * t * t), (float)(c0.z + v0.z * t));
            Quat q = w.rigid[b].orientation;
            double dot = fabs(q.x * reference.q[0] + q.y * reference.q[1] + q.z * reference.q[2] + q.w * reference.q[3]);

            worstCentre = fmaxf(worstCentre, vec3_length(vec3_sub(w.rigid[b].centre, exact)));
            worstAngle = fmaxf(worstAngle, (float)(2.0 * acos(fmin(1.0, dot)) * 180.0 / 3.14159265));
        }

        const PhysicsBody *body = &w.bodies[b];
        Vec3 l = vec3(0, 0, 0);

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
            l = vec3_add(l, vec3_scale(vec3_cross(vec3_sub(w.position[i], w.rigid[b].centre),
                                                  vec3_sub(w.velocity[i], w.rigid[b].velocity)), w.mass[i]));

        Vec3 l0 = mat3_mul_vec(w.rigid[b].inertia, omega);

        worstMomentum = fmaxf(worstMomentum, vec3_length(vec3_sub(l, l0)) / vec3_length(l0));
        physics_world_destroy(&w);
    }

    /* Landings: 10 random throws in the workshop room, 8 s each (PTFE slides and spins long: mu ~ 0.05). */
    int settled = 0;
    float deepest = 0.0f, worstRise = 0.0f;

    for (int k = 0; k < 10; ++k)
    {
        physics_world_init(&w, vec3(WORKSHOP_MIN_X, 0, WORKSHOP_MIN_Z), vec3(WORKSHOP_MAX_X, WORKSHOP_HEIGHT, WORKSHOP_MAX_Z));

        int b = sheet(&w, vec3(random_between(-0.5f, 0.5f), random_between(0.5f, 1.5f), random_between(-0.5f, 0.5f)));

        throw_body(&w, b, vec3(random_between(-2, 2), random_between(0, 3), random_between(-2, 2)),
                   vec3(random_between(-15, 15), random_between(-15, 15), random_between(-15, 15)));

        PhysicsEnergy e0, e;
        physics_world_energy(&w, &e0);

        for (int step = 0; step < 480; ++step)
        {
            physics_world_step(&w, STEP);
            physics_world_energy(&w, &e);
            worstRise = fmaxf(worstRise, e.total - e0.total);

            for (int i = 0; i < w.nodeCount; ++i)
                deepest = fmaxf(deepest, w.settings.contactThickness - w.position[i].y);
        }

        if (vec3_length(w.rigid[b].velocity) < 0.01f && vec3_length(w.rigid[b].angularVelocity) < 0.1f)
            settled++;
        else
            printf("     landing %d not at rest after 8 s: v %.3f m/s, w %.3f rad/s, height %.3f m\n", k,
                   vec3_length(w.rigid[b].velocity), vec3_length(w.rigid[b].angularVelocity), w.rigid[b].centre.y);

        physics_world_destroy(&w);
    }

    char detail[400];

    snprintf(detail, sizeof(detail),
             "PTFE sheet 200 x 200 x 3 mm, 20 random throws (1 s of free flight): orientation within %.2f deg of the exact rigid body, angular momentum %.2f%%, centre within %.1f mm of the parabola; 10 random landings: %d/10 at rest after 8 s, deepest %.1f mm under the margin, energy rise %.3f J",
             worstAngle, 100.0f * worstMomentum, 1000.0f * worstCentre, settled, 1000.0f * deepest, worstRise);
    verdict("H10", worstAngle < 2.0f && worstMomentum < 0.02f && worstCentre < 0.02f && settled == 10 &&
                   deepest < 0.01f && worstRise < 0.01f, detail);
}

int main(void)
{
    test_mesher();
    test_modal_solvers();
    test_tumbling();
    test_throws();
    test_deflection();
    test_workshop();

    if (failures == 0)
        printf("ALL PASSED (0 failures)\n");
    else
        printf("FAILED (%d failure%s)\n", failures, failures == 1 ? "" : "s");

    return failures == 0 ? 0 : 1;
}
