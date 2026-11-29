/*
 * Phase 4 verification: physics-coupled sound.
 *
 * Each block tests one hypothesis written before the implementation
 * (README, "Sound: hypotheses and results") and prints CONFIRMED or
 * REFUTED with the measured numbers. Hard requirements (the sound is
 * usable at all) count as failures; a refuted hypothesis does not.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "physics/thermal.h"
#include "physics/world.h"
#include "sound/acoustics.h"
#include "sound/sound_scene.h"

#define SAMPLE_RATE 48000.0f
#define STEP (1.0f / 60.0f)
#define FRAMES_PER_STEP 800
#define CELL 0.2f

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

/* CPU time of this process (single-threaded test). */
static double now_seconds(void)
{
    return (double)clock() / (double)CLOCKS_PER_SEC;
}

static const char *SOLVER_NAMES[] = {"XPBD", "implicit", "VBD"};

typedef struct
{
    PhysicsWorld world;
    SoundScene sound;
    Acoustics acoustics;
    float buffer[2 * FRAMES_PER_STEP];
    float listener[3];

} Rig;

static void rig_init_room(Rig *rig, Vec3 minimum, Vec3 maximum)
{
    physics_world_init(&rig->world, minimum, maximum);
    acoustics_init(&rig->acoustics, SAMPLE_RATE);

    float lo[3] = {minimum.x, minimum.y, minimum.z};
    float hi[3] = {maximum.x, maximum.y, maximum.z};

    acoustics_set_room(&rig->acoustics, lo, hi,
                       physics_material_get(rig->world.boundaryMaterial)->acousticAbsorption);

    rig->listener[0] = 0.0f;
    rig->listener[1] = 1.7f;
    rig->listener[2] = 4.0f;
    sound_scene_listener(&rig->acoustics, vec3(0.0f, 1.7f, 4.0f), vec3(1, 0, 0));
}

/* One physics step, its sound, and the audio it covers. Returns the peak |p|. */
static float rig_step(Rig *rig)
{
    physics_world_step(&rig->world, STEP);
    sound_scene_step(&rig->sound, &rig->world, &rig->acoustics, STEP);
    acoustics_render(&rig->acoustics, rig->buffer, FRAMES_PER_STEP);

    float peak = 0.0f;

    for (int i = 0; i < 2 * FRAMES_PER_STEP; ++i)
        peak = fmaxf(peak, fabsf(rig->buffer[i]));

    return peak;
}

static void rig_destroy(Rig *rig)
{
    sound_scene_destroy(&rig->sound);
    physics_world_destroy(&rig->world);
}

/* ---------------------------------------------------------------- */
/* H2: pitch accuracy of the coarse game meshes                       */
/* ---------------------------------------------------------------- */

static void test_mesh_accuracy(void)
{
    /* Free-free Euler-Bernoulli bar: f1 = 22.373 / (2 pi L^2) * h * sqrt(E / (12 rho)). */
    double analytic = 22.373 / (2.0 * 3.14159265 * 1.4 * 1.4) * 0.2 * sqrt(200e9 / (12.0 * 7850.0));
    float cells[2] = {CELL, 0.07f};
    float error[2];

    for (int c = 0; c < 2; ++c)
    {
        PhysicsWorld w;

        physics_world_init(&w, vec3(-5, -5, -5), vec3(5, 5, 5));
        physics_world_add_box(&w, vec3(0, 0, 0), vec3(1.4f, 0.2f, 0.2f), quat_identity(), cells[c],
                              PHYSICS_MATERIAL_STEEL, vec3(1, 1, 1));

        BodyModes modes;

        require(modal_analyze(&w, 0, 20000.0f, &modes) && modes.modeCount > 0, "modal analysis of a steel bar");
        error[c] = (float)(modes.modeCount > 0 ? modes.frequency[0] / analytic - 1.0 : 1.0);

        modal_free(&modes);
        physics_world_destroy(&w);
    }

    char detail[256];

    snprintf(detail, sizeof(detail),
             "steel bar 1.4 m, first bending mode vs beam theory (%.0f Hz): game mesh (20 cm) %+.0f%%, fine mesh (7 cm) %+.0f%%",
             analytic, 100.0f * error[0], 100.0f * error[1]);
    verdict("H2", error[0] >= 0.20f && error[0] <= 0.60f, detail);

    require(fabsf(error[1]) < 0.05f, "modal analysis converges to beam theory on a fine mesh (within 5%)");
    require(error[0] < 1.0f, "game-mesh pitch within a factor 2");
}

/* ---------------------------------------------------------------- */
/* H1: the solver itself cannot produce audible vibration             */
/* ---------------------------------------------------------------- */

static void test_solver_cannot_sing(void)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-5, 0, -5), vec3(5, 5, 5));

    PhysicsMaterialId materials[3] = {PHYSICS_MATERIAL_STEEL, PHYSICS_MATERIAL_WOOD, PHYSICS_MATERIAL_RUBBER};

    for (int i = 0; i < 3; ++i)
        physics_world_add_box(&w, vec3(-2.0f + 2.0f * i, 1, 0), vec3(0.6f, 0.6f, 0.6f), quat_identity(), CELL,
                              materials[i], vec3(1, 1, 1));

    SoundScene sound;

    sound_scene_init(&sound, &w, SAMPLE_RATE);

    float substep = STEP / (float)w.settings.xpbdSubsteps;
    bool allAbove = true;
    char detail[512];
    int length = snprintf(detail, sizeof(detail), "physics Nyquist 30 Hz; lowest mode true / as XPBD runs it:");

    for (int i = 0; i < 3; ++i)
    {
        const PhysicsMaterial *m = physics_material_get(materials[i]);
        float reach = w.settings.xpbdResolution * CELL / substep;
        float capped = fminf(m->youngModulus, m->density * reach * reach);
        float f = sound.modes[i].frequency[0];
        float fSolver = f * sqrtf(capped / m->youngModulus);

        allAbove = allAbove && f > 30.0f;
        length += snprintf(detail + length, sizeof(detail) - (size_t)length, " %s %.0f / %.0f Hz;", m->name, f,
                           fSolver);
    }

    verdict("H1", allAbove, detail);

    sound_scene_destroy(&sound);
    physics_world_destroy(&w);
}

/* ---------------------------------------------------------------- */
/* Drop: H3 timing, H4/H5 silence at rest, H7 solver independence     */
/* ---------------------------------------------------------------- */

typedef struct
{
    float latency;          /* s, audio onset - (touch + propagation)  */
    float impulse;          /* N*s over the impact window              */
    float expected;         /* m * v at touch                          */
    float peak;             /* Pa at the ears                          */
    int lateImpacts;        /* impacts once settled                    */
    int slidingSteps;       /* steps with a sliding contact, settled   */
    float restLevel;        /* dB of the settled rms vs the peak       */
    bool audible;

} DropResult;

static DropResult drop(PhysicsSolverKind kind, PhysicsMaterialId material)
{
    DropResult r;

    memset(&r, 0, sizeof(r));

    static Rig rig;

    rig_init_room(&rig, vec3(-3, 0, -3), vec3(3, 4, 3));
    physics_world_set_solver(&rig.world, kind);
    physics_world_add_box(&rig.world, vec3(0, 1.2f, 0), vec3(0.4f, 0.4f, 0.4f),
                          quat_axis_angle(vec3(1, 0, 1), 0.4f), CELL, material, vec3(1, 1, 1));
    sound_scene_init(&rig.sound, &rig.world, SAMPLE_RATE);

    float lowest = 1e9f;

    for (int i = 0; i < rig.world.nodeCount; ++i)
        lowest = fminf(lowest, rig.world.position[i].y);

    float fall = lowest - rig.world.settings.contactThickness;
    float touch = sqrtf(2.0f * fall / 9.81f);

    r.expected = rig.world.bodies[0].mass * 9.81f * touch;

    Vec3 centre = vec3(0, 0.2f, 0);
    float distance = vec3_length(vec3_sub(vec3(0, 1.7f, 4.0f), centre));
    float propagation = distance / 343.0f;

    const float threshold = 1.0e-3f;   /* Pa: well above the engine's noise floor */
    float onset = -1.0f;
    int windowLeft = 0;
    double restSquares = 0.0;
    int restSamples = 0;

    int steps = (int)(8.0f / STEP);

    for (int s = 0; s < steps; ++s)
    {
        float peak = rig_step(&rig);
        float time = (float)s * STEP;   /* chunk s covers [s dt, (s + 1) dt] */

        if (onset < 0.0f && peak > threshold)
            for (int i = 0; i < FRAMES_PER_STEP; ++i)
                if (fmaxf(fabsf(rig.buffer[2 * i]), fabsf(rig.buffer[2 * i + 1])) > threshold)
                {
                    onset = time + (float)i / SAMPLE_RATE;
                    break;
                }

        r.peak = fmaxf(r.peak, peak);

        if (rig.sound.impactsLastStep > 0 && rig.sound.impactsTotal == 1 && windowLeft == 0 && r.impulse == 0.0f)
            windowLeft = 3;

        if (windowLeft > 0)
        {
            r.impulse += rig.sound.lastImpulse;
            windowLeft--;
        }

        /* Settled: 4 s to 8 s. */
        if (time >= 4.0f)
        {
            r.lateImpacts += rig.sound.impactsLastStep;
            r.slidingSteps += rig.sound.slidingContacts > 0;

            if (time >= 7.0f)
                for (int i = 0; i < 2 * FRAMES_PER_STEP; ++i)
                {
                    restSquares += (double)rig.buffer[i] * rig.buffer[i];
                    restSamples++;
                }
        }
    }

    r.audible = onset >= 0.0f;
    r.latency = onset - (touch + propagation);

    double rms = sqrt(restSquares / (restSamples > 0 ? restSamples : 1));

    r.restLevel = rms > 0.0 ? (float)(20.0 * log10(rms / fmax(r.peak, 1e-12))) : -999.0f;

    rig_destroy(&rig);

    return r;
}

static void test_drops(void)
{
    DropResult results[3];
    char detail[512];

    bool timing = true;
    bool silent = true;
    bool noSlide = true;

    for (int k = 0; k < 3; ++k)
    {
        results[k] = drop((PhysicsSolverKind)k, PHYSICS_MATERIAL_STEEL);

        const DropResult *r = &results[k];

        printf("     %-8s steel drop: onset %+.1f ms after touch+propagation, impulse %.2f N*s (m*v %.2f), "
               "peak %.3f Pa, settled: %d impacts, %d sliding steps, rest level %.0f dB\n",
               SOLVER_NAMES[k], 1000.0f * r->latency, r->impulse, r->expected, r->peak, r->lateImpacts,
               r->slidingSteps, r->restLevel);

        snprintf(detail, sizeof(detail), "[%s] a 1 m steel drop is heard", SOLVER_NAMES[k]);
        require(r->audible && r->peak > 0.01f, detail);

        timing = timing && fabsf(r->latency) <= STEP + 0.002f;
        silent = silent && r->lateImpacts == 0;
        noSlide = noSlide && r->slidingSteps == 0 && r->restLevel < -60.0f;
    }

    snprintf(detail, sizeof(detail), "impact onset within one physics step (16.7 ms): %+.1f / %+.1f / %+.1f ms",
             1000.0f * results[0].latency, 1000.0f * results[1].latency, 1000.0f * results[2].latency);
    verdict("H3", timing, detail);

    snprintf(detail, sizeof(detail), "no false impacts once settled (4-8 s): %d / %d / %d",
             results[0].lateImpacts, results[1].lateImpacts, results[2].lateImpacts);
    verdict("H4", silent, detail);

    snprintf(detail, sizeof(detail),
             "no phantom scraping at rest: sliding steps %d / %d / %d, level 7-8 s vs peak %.0f / %.0f / %.0f dB",
             results[0].slidingSteps, results[1].slidingSteps, results[2].slidingSteps, results[0].restLevel,
             results[1].restLevel, results[2].restLevel);
    verdict("H5", noSlide, detail);

    float lo = fminf(results[0].impulse, fminf(results[1].impulse, results[2].impulse));
    float hi = fmaxf(results[0].impulse, fmaxf(results[1].impulse, results[2].impulse));
    float plo = fminf(results[0].peak, fminf(results[1].peak, results[2].peak));
    float phi = fmaxf(results[0].peak, fmaxf(results[1].peak, results[2].peak));

    snprintf(detail, sizeof(detail),
             "solver choice barely changes the sound: impulse spread %.0f%%, peak pressure spread %.0f%% (XPBD / implicit / VBD)",
             100.0f * (hi / fmaxf(lo, 1e-9f) - 1.0f), 100.0f * (phi / fmaxf(plo, 1e-9f) - 1.0f));
    verdict("H7", hi <= 1.3f * lo && phi <= 1.3f * plo, detail);
}

/* ---------------------------------------------------------------- */
/* H6: temperature changes pitch through the stiffness                */
/* ---------------------------------------------------------------- */

static void test_temperature_pitch(void)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-5, 0, -5), vec3(5, 5, 5));
    physics_world_add_box(&w, vec3(-1, 1, 0), vec3(0.6f, 0.6f, 0.6f), quat_identity(), CELL,
                          PHYSICS_MATERIAL_RUBBER, vec3(1, 1, 1));
    physics_world_add_box(&w, vec3(1, 1, 0), vec3(0.6f, 0.6f, 0.6f), quat_identity(), CELL,
                          PHYSICS_MATERIAL_STEEL, vec3(1, 1, 1));

    SoundScene sound;

    sound_scene_init(&sound, &w, SAMPLE_RATE);

    float cold[2] = {sound_scene_body_frequency(&sound, &w, 0, 0), sound_scene_body_frequency(&sound, &w, 1, 0)};

    for (int i = 0; i < w.nodeCount; ++i)
        w.temperature[i] += 100.0;

    float hot[2] = {sound_scene_body_frequency(&sound, &w, 0, 0), sound_scene_body_frequency(&sound, &w, 1, 0)};

    float rubber = hot[0] / cold[0] - 1.0f;
    float steel = hot[1] / cold[1] - 1.0f;
    char detail[256];

    snprintf(detail, sizeof(detail), "+100 K: rubber %.0f -> %.0f Hz (%+.1f%%, expected +16%%), steel %.0f -> %.0f Hz (%+.1f%%, expected -1.3%%)",
             cold[0], hot[0], 100.0f * rubber, cold[1], hot[1], 100.0f * steel);
    verdict("H6", fabsf(rubber - 0.158f) < 0.02f && fabsf(steel + 0.013f) < 0.003f, detail);

    sound_scene_destroy(&sound);
    physics_world_destroy(&w);
}

/* ---------------------------------------------------------------- */
/* H8: cost on the application's scene                                */
/* ---------------------------------------------------------------- */

typedef struct
{
    Vec3 center, size, axis;
    float angle;
    PhysicsMaterialId material;

} Body;

static const Body SCENE[] = {
    {{-2.0f, 1.2f, -2.5f}, {0.50f, 1.20f, 0.50f}, {0, 0, 1}, 0.15f, PHYSICS_MATERIAL_WOOD},
    {{1.5f, 1.6f, -2.0f}, {1.00f, 0.35f, 0.60f}, {1, 0, 0}, 0.20f, PHYSICS_MATERIAL_ALUMINUM},
    {{0.0f, 2.2f, -3.5f}, {0.80f, 0.80f, 0.80f}, {1, 1, 0}, 0.35f, PHYSICS_MATERIAL_RUBBER},
    {{-0.5f, 0.9f, -1.0f}, {1.40f, 0.50f, 0.50f}, {0, 1, 0}, 0.30f, PHYSICS_MATERIAL_STEEL},
    {{2.5f, 2.8f, -3.5f}, {0.60f, 0.60f, 0.60f}, {1, 0, 1}, 0.50f, PHYSICS_MATERIAL_PLASTIC},
    {{0.0f, 3.4f, -1.2f}, {0.30f, 0.45f, 0.30f}, {0, 0, 1}, 0.60f, PHYSICS_MATERIAL_GLASS},
};

static void test_scene_cost(void)
{
    static Rig rig;

    rig_init_room(&rig, vec3(-6, 0, -6), vec3(6, 5, 6));

    for (size_t i = 0; i < sizeof(SCENE) / sizeof(SCENE[0]); ++i)
        physics_world_add_box(&rig.world, SCENE[i].center, SCENE[i].size,
                              quat_axis_angle(SCENE[i].axis, SCENE[i].angle), CELL, SCENE[i].material,
                              vec3(1, 1, 1));

    double t0 = now_seconds();

    sound_scene_init(&rig.sound, &rig.world, SAMPLE_RATE);

    double analysis = now_seconds() - t0;

    int modes = 0;

    for (int b = 0; b < rig.world.bodyCount; ++b)
        modes += rig.sound.modes[b].modeCount;

    double soundTime = 0.0;
    int steps = (int)(10.0f / STEP);
    int impacts = 0;
    int lateImpacts = 0;
    float peak = 0.0f;

    for (int s = 0; s < steps; ++s)
    {
        physics_world_step(&rig.world, STEP);

        double t = now_seconds();

        sound_scene_step(&rig.sound, &rig.world, &rig.acoustics, STEP);
        acoustics_render(&rig.acoustics, rig.buffer, FRAMES_PER_STEP);

        soundTime += now_seconds() - t;

        for (int i = 0; i < 2 * FRAMES_PER_STEP; ++i)
            peak = fmaxf(peak, fabsf(rig.buffer[i]));

        impacts += rig.sound.impactsLastStep;

        if (s * STEP >= 7.0f)
            lateImpacts += rig.sound.impactsLastStep;
    }

    double load = soundTime / (steps * (double)STEP);
    char detail[256];

    snprintf(detail, sizeof(detail),
             "6-body scene, %d modes: modal analysis %.2f s at load, sound %.1f%% of one core (native), "
             "%d impacts, peak %.2f Pa, impacts in 7-10 s: %d",
             modes, analysis, 100.0 * load, impacts, peak, lateImpacts);
    verdict("H8", load < 0.30 && analysis < 1.0, detail);

    require(impacts > 0 && peak > 0.01f, "the application's scene makes sound");
    require(isfinite(peak), "sound stays finite");

    rig_destroy(&rig);
}

int main(void)
{
    test_mesh_accuracy();
    test_solver_cannot_sing();
    test_temperature_pitch();
    test_drops();
    test_scene_cost();

    if (failures == 0)
        printf("ALL PASSED (0 failures)\n");
    else
        printf("FAILED (%d failure%s)\n", failures, failures == 1 ? "" : "s");

    return failures == 0 ? 0 : 1;
}
