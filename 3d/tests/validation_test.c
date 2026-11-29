/*
 * Validation of every workshop part, alone in the workshop room
 * (docs/validation.md): mechanical responses (M1-M4) and sounds (A1-A6),
 * each against a criterion written before the run.
 *
 * Usage: validation_test [mechanics|acoustics] (both by default).
 * WAV files go to build/validation/ (create it first, or they are skipped).
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lab.h"
#include "physics/contact_model.h"
#include "physics/modal.h"
#include "physics/shape.h"
#include "sound/acoustics.h"
#include "sound/sound_scene.h"

#define STEP (1.0f / 60.0f)
#define SAMPLE_RATE 48000
#define FRAMES_PER_STEP 800
#define PI_F 3.14159265f

static int failures = 0;
static int checks = 0;

static void verdict(const char *id, const char *object, bool ok, const char *detail)
{
    checks++;

    if (!ok)
        failures++;

    printf("%-3s %-4s %-46s %s\n", id, ok ? "ok" : "FAIL", object, detail);
}

static const PhysicsMaterial *concrete(const PhysicsWorld *w)
{
    return physics_material_get(w->boundaryMaterial);
}

static const PhysicsMaterial *surface_material(const PhysicsWorld *w, int body)
{
    /* The material of the body's lowest surface node (what touches the floor). */
    const PhysicsBody *b = &w->bodies[body];
    int lowest = b->firstNode;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        if (w->surfaceNode[i] && w->position[i].y < w->position[lowest].y)
            lowest = i;

    return physics_material_get((PhysicsMaterialId)w->nodeMaterial[lowest]);
}

/* Moves a part so its lowest point is `height` above the contact margin. */
static void place_lowest_at(PhysicsWorld *w, int body, float height)
{
    const PhysicsBody *b = &w->bodies[body];
    float lowest = 1e30f;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        lowest = fminf(lowest, w->position[i].y);

    float shift = w->settings.contactThickness + height - lowest;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        w->position[i].y += shift;
        w->previous[i].y += shift;
    }
}

/* Spawns a part resting (settled) at the room's centre. */
static int spawn_resting(PhysicsWorld *w, WorkshopObject object, Vec3 at)
{
    lab_room(w);

    int b = lab_spawn(w, object, vec3(at.x, 1.0f, at.z), quat_identity());

    place_lowest_at(w, b, 0.002f);
    lab_settle(w, b, 5.0f, NULL, NULL, NULL);

    return b;
}

/* ---------------------------------------------------------------- */
/* Mechanics                                                          */
/* ---------------------------------------------------------------- */

typedef struct
{
    bool flying;
    bool wasFlying;
    int flightSteps;
    Vec3 l0;
    Vec3 c0, v0;
    float worstMomentum;
    float worstParabola;
    double energyStart;
    double worstRise;
    float deepest;
    float apex;

} Flight;

static void watch_flight(PhysicsWorld *w, int body, int step, void *user)
{
    (void)step;

    Flight *f = user;
    LabState s = lab_state(w, body);
    double energy = s.kinetic + s.potential;

    f->worstRise = fmax(f->worstRise, energy - f->energyStart);
    f->deepest = fmaxf(f->deepest, w->settings.contactThickness - s.lowest);
    f->apex = fmaxf(f->apex, s.centre.y);

    /* Count any contact of this body (floor or walls). */
    bool touching = false;

    for (int i = 0; i < w->contactCount && !touching; ++i)
        touching = w->contacts[i].active && w->nodeBody[w->contacts[i].node] == body;

    /* Flying: no active contact and clearly airborne (lowest point 1 cm above the contact margin). */
    touching = touching || s.lowest < w->settings.contactThickness + 0.01f;

    if (!touching && f->flightSteps >= 0)
    {
        if (!f->flying)
        {
            f->flying = true;
            f->l0 = s.angularMomentum;
            f->c0 = s.centre;
            f->v0 = s.velocity;
            f->flightSteps = 0;
        }
        else
        {
            f->flightSteps++;

            /*
             * Starting velocity from the first two positions in flight
             * (exact for a parabola): the velocity a step reports is a
             * mid-substep one, which shifts the reference by ~5 mm/s.
             */
            if (f->flightSteps == 1)
                f->v0 = vec3((s.centre.x - f->c0.x) / STEP, (s.centre.y - f->c0.y) / STEP + 0.5f * 9.81f * STEP,
                             (s.centre.z - f->c0.z) / STEP);

            float t = (float)f->flightSteps * STEP;
            Vec3 exact = vec3(f->c0.x + f->v0.x * t, f->c0.y + f->v0.y * t - 0.5f * 9.81f * t * t, f->c0.z + f->v0.z * t);
            float l0 = vec3_length(f->l0);

            if (l0 > 1e-6f)
                f->worstMomentum = fmaxf(f->worstMomentum, vec3_length(vec3_sub(s.angularMomentum, f->l0)) / l0);

            f->worstParabola = fmaxf(f->worstParabola, vec3_length(vec3_sub(s.centre, exact)));
        }
    }
    else if (f->flying)
    {
        f->flying = false;
        f->flightSteps = -1;   /* only the first flight is compared with the parabola */
    }
}

/*
 * Resting height: the lowest point is above the real surface (y = 0) and
 * at most 2 mm above the contact margin. The margin (5 mm) is an
 * artificial skin: a resting part may sit partly inside it (rigid
 * manifolds hold only 4 points exactly) while still above the floor.
 */
static bool resting_height_ok(const PhysicsWorld *w, float lowest)
{
    return lowest > 0.0f && lowest < w->settings.contactThickness + 0.002f;
}

static void rest_checks(const char *id, const char *name, PhysicsWorld *w, int body, bool rested, float seconds,
                        const Flight *f)
{
    LabState s = lab_state(w, body);
    char detail[300];
    float sink = w->settings.contactThickness - s.lowest;

    snprintf(detail, sizeof(detail),
             "rest after %.1f s, support margin %+.1f mm, at rest %+.1f mm under margin, deepest %.1f mm, energy rise %.3f J",
             seconds, 1000.0f * s.supportMargin, 1000.0f * sink, 1000.0f * f->deepest, f->worstRise);
    verdict(id, name,
            rested && s.supportMargin >= 0.0f && resting_height_ok(w, s.lowest) && f->deepest < 0.010f &&
                f->worstRise < fmax(0.01, 0.01 * f->energyStart),
            detail);
}

static void test_impulses(WorkshopObject object)
{
    static PhysicsWorld w;
    const char *name = workshop_object_name(object);
    unsigned int seed = 1234u + (unsigned int)object * 77u;

    float worstMomentum = 0.0f, worstParabola = 0.0f;
    int flights = 0, allRested = 1, allHold = 1;
    float worstMargin = 1e9f, worstSink = 0.0f, worstDeep = 0.0f;
    double worstRise = 0.0;
    float longest = 0.0f;

    for (int k = 0; k < 8; ++k)
    {
        int b = spawn_resting(&w, object, vec3(0, 0, 0));

        LabState before = lab_state(&w, b);

        if (k == 0)
        {
            printf("     %s settled: ", name);
            lab_print(stdout, "", &before);
        }

        /* Upwards within 45 deg of vertical, enough to lift it 0.2-0.4 m. */
        float tilt = lab_random(&seed, 0.0f, 0.25f * PI_F);
        float azimuth = lab_random(&seed, 0.0f, 2.0f * PI_F);
        Vec3 direction = vec3(sinf(tilt) * cosf(azimuth), cosf(tilt), sinf(tilt) * sinf(azimuth));
        float speed = sqrtf(2.0f * 9.81f * lab_random(&seed, 0.2f, 0.4f));
        Vec3 point = lab_upper_surface_point(&w, b, &seed);

        lab_impulse(&w, b, point, vec3_scale(direction, w.bodies[b].mass * speed));

        LabState hit = lab_state(&w, b);
        Flight f = {0};

        f.energyStart = hit.kinetic + hit.potential;

        float seconds = 0.0f;
        bool rested = lab_settle(&w, b, 10.0f, &seconds, watch_flight, &f);
        LabState rest = lab_state(&w, b);

        if (f.flightSteps != 0 || f.worstParabola > 0.0f)
        {
            flights++;
            worstMomentum = fmaxf(worstMomentum, f.worstMomentum);
            worstParabola = fmaxf(worstParabola, f.worstParabola);
        }

        allRested &= rested;
        allHold &= rest.supportMargin >= 0.0f;
        worstMargin = fminf(worstMargin, rest.supportMargin);
        if (!resting_height_ok(&w, rest.lowest))
            allHold = 0;

        worstSink = fmaxf(worstSink, fabsf(w.settings.contactThickness - rest.lowest));
        worstDeep = fmaxf(worstDeep, f.deepest);
        worstRise = fmax(worstRise, f.worstRise / fmax(1.0, f.energyStart));
        longest = fmaxf(longest, seconds);

        physics_world_destroy(&w);
    }

    char detail[320];

    snprintf(detail, sizeof(detail), "8 hits, %d flights: angular momentum in flight %.2f%%, off parabola %.1f mm",
             flights, 100.0f * worstMomentum, 1000.0f * worstParabola);
    verdict("M1", name, worstMomentum < 0.02f && worstParabola < 0.01f, detail);

    snprintf(detail, sizeof(detail),
             "8 hits: rest within %.1f s (%s), worst support margin %+.1f mm, at rest %.1f mm off margin, deepest %.1f mm, energy rise %.2f%%",
             longest, allRested ? "all" : "NOT all", 1000.0f * worstMargin, 1000.0f * worstSink, 1000.0f * worstDeep,
             100.0 * worstRise);
    verdict("M1", name, allRested && allHold && worstDeep < 0.010f && worstRise < 0.01, detail);
}

static void test_throw(WorkshopObject object)
{
    static PhysicsWorld w;
    const char *name = workshop_object_name(object);
    unsigned int seed = 99u + (unsigned int)object;

    lab_room(&w);

    int b = lab_spawn(&w, object, vec3(0, 1.0f, 0), quat_axis_angle(vec3(lab_random(&seed, -1, 1), 1, lab_random(&seed, -1, 1)),
                                                                     lab_random(&seed, 0, 3)));
    Vec3 v = vec3(lab_random(&seed, -1.0f, 1.0f), lab_random(&seed, 1.0f, 3.0f), lab_random(&seed, -1.0f, 1.0f));

    lab_throw(&w, b, v, vec3(lab_random(&seed, -10, 10), lab_random(&seed, -10, 10), lab_random(&seed, -10, 10)));

    LabState start = lab_state(&w, b);
    Flight f = {0};

    f.energyStart = start.kinetic + start.potential;
    f.apex = start.centre.y;

    float seconds = 0.0f;
    bool rested = lab_settle(&w, b, 10.0f, &seconds, watch_flight, &f);
    float expected = start.centre.y + v.y * v.y / (2.0f * 9.81f);
    char detail[200];

    snprintf(detail, sizeof(detail), "apex %.3f m, ballistics %.3f m (%+.1f%%)", f.apex, expected,
             100.0f * (f.apex / expected - 1.0f));
    verdict("M2", name, fabsf(f.apex / expected - 1.0f) < 0.02f, detail);
    rest_checks("M2", name, &w, b, rested, seconds, &f);

    physics_world_destroy(&w);
}

/* Horizontal axis along which the part is longest (0 = x, 2 = z). */
static int long_axis(const PhysicsWorld *w, int body)
{
    const PhysicsBody *b = &w->bodies[body];
    float minX = 1e9f, maxX = -1e9f, minZ = 1e9f, maxZ = -1e9f;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        minX = fminf(minX, w->position[i].x); maxX = fmaxf(maxX, w->position[i].x);
        minZ = fminf(minZ, w->position[i].z); maxZ = fmaxf(maxZ, w->position[i].z);
    }

    return maxX - minX >= maxZ - minZ ? 0 : 2;
}

static float slide(PhysicsWorld *w, WorkshopObject object, float speed, float *distance, float *tilt, bool *rested,
                   LabStepCallback callback, void *user, int *bodyOut)
{
    lab_room(w);

    int b = lab_spawn(w, object, vec3(0, 1.0f, 0), quat_identity());

    place_lowest_at(w, b, 0.002f);
    lab_settle(w, b, 5.0f, NULL, NULL, NULL);

    /* Start 1.2 m from the wall behind, push along the long axis. */
    int axis = long_axis(w, b);
    LabState s0 = lab_state(w, b);
    Vec3 shift = axis == 0 ? vec3(-1.2f - s0.centre.x, 0, 0) : vec3(0, 0, -1.1f - s0.centre.z);
    const PhysicsBody *body = &w->bodies[b];

    for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
    {
        w->position[i] = vec3_add(w->position[i], shift);
        w->previous[i] = vec3_add(w->previous[i], shift);
    }

    lab_step(w, b, NULL, NULL);

    LabState start = lab_state(w, b);
    Vec3 direction = axis == 0 ? vec3(1, 0, 0) : vec3(0, 0, 1);

    lab_throw(w, b, vec3_scale(direction, speed), vec3(0, 0, 0));

    float seconds = 0.0f;

    *rested = lab_settle(w, b, 10.0f, &seconds, callback, user);

    LabState end = lab_state(w, b);
    Quat q0 = start.orientation, q1 = end.orientation;
    float dot = fabsf(q0.x * q1.x + q0.y * q1.y + q0.z * q1.z + q0.w * q1.w);

    *distance = vec3_length(vec3_sub(vec3(end.centre.x, 0, end.centre.z), vec3(start.centre.x, 0, start.centre.z)));
    *tilt = 2.0f * acosf(fminf(dot, 1.0f)) * 180.0f / PI_F;

    if (bodyOut != NULL)
        *bodyOut = b;

    return seconds;
}

static void test_slide(WorkshopObject object)
{
    static PhysicsWorld w;
    const char *name = workshop_object_name(object);
    float distance, tilt;
    bool rested;
    int b;

    slide(&w, object, 1.5f, &distance, &tilt, &rested, NULL, NULL, &b);

    const PhysicsMaterial *m = surface_material(&w, b);
    double mu = contact_kinetic_friction(m, concrete(&w));
    double expected = 1.5 * 1.5 / (2.0 * mu * 9.81);
    char detail[220];

    snprintf(detail, sizeof(detail), "pushed at 1.5 m/s: slid %.3f m, Coulomb (mu_k %.2f on concrete) %.3f m (%+.0f%%), turned %.0f deg",
             distance, mu, expected, 100.0 * (distance / expected - 1.0), tilt);
    verdict("M3", name, rested && fabs(distance / expected - 1.0) < 0.25 && tilt < 10.0f, detail);

    physics_world_destroy(&w);
}

typedef struct { int phase; float apex; float impactSpeed; } Bounce;

static void watch_bounce(PhysicsWorld *w, int body, int step, void *user)
{
    (void)step;

    Bounce *b = user;
    LabState s = lab_state(w, body);
    float height = s.lowest - w->settings.contactThickness;

    if (b->phase == 0 && s.floorContacts == 0)
        b->impactSpeed = fmaxf(b->impactSpeed, -s.velocity.y);

    if (b->phase == 0 && s.floorContacts > 0)
        b->phase = 1;                         /* touching */
    else if (b->phase == 1 && s.floorContacts == 0 && s.velocity.y > 0.0f)
        b->phase = 2;                         /* rebounding */
    else if (b->phase == 2)
    {
        b->apex = fmaxf(b->apex, height);

        if (s.velocity.y < 0.0f)
            b->phase = 3;
    }
}

static void test_bounce(WorkshopObject object)
{
    static PhysicsWorld w;
    const char *name = workshop_object_name(object);

    lab_room(&w);

    int b = lab_spawn(&w, object, vec3(0, 1.0f, 0), quat_identity());

    if (w.bodies[b].dynamics != PHYSICS_DYNAMICS_RIGID)
    {
        physics_world_destroy(&w);
        return;
    }

    place_lowest_at(&w, b, 0.30f);

    Bounce bounce = {0};

    for (int step = 0; step < 120 && bounce.phase < 3; ++step)
        lab_step(&w, b, watch_bounce, &bounce);

    double e = contact_restitution(surface_material(&w, b), concrete(&w), bounce.impactSpeed);
    float ratio = bounce.apex / 0.30f;
    char detail[200];

    snprintf(detail, sizeof(detail), "flat drop from 30 cm at %.2f m/s: rebound %.1f mm (h1/h0 %.3f), e^2 of the pair %.3f",
             bounce.impactSpeed, 1000.0f * bounce.apex, ratio, e * e);
    verdict("M4", name, fabsf(ratio - (float)(e * e)) < 0.15f, detail);

    physics_world_destroy(&w);
}

/* ---------------------------------------------------------------- */
/* Breaking point: escalating impulses (M5, M6)                       */
/* ---------------------------------------------------------------- */

typedef struct
{
    double energyStart;
    double worstRise;
    float deepest;
    float escaped;          /* m outside the room                  */
    bool finite;

} Health;

static void watch_health(PhysicsWorld *w, int body, int step, void *user)
{
    (void)step;

    Health *h = user;
    const PhysicsBody *b = &w->bodies[body];
    LabState s = lab_state(w, body);

    if (!isfinite(s.kinetic) || !isfinite(s.centre.x) || !isfinite(s.centre.y) || !isfinite(s.centre.z))
    {
        h->finite = false;
        return;
    }

    h->worstRise = fmax(h->worstRise, s.kinetic + s.potential - h->energyStart);

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        Vec3 x = w->position[i];

        h->deepest = fmaxf(h->deepest, w->settings.contactThickness - x.y);
        h->escaped = fmaxf(h->escaped, fmaxf(fmaxf(w->boundsMin.x - x.x, x.x - w->boundsMax.x),
                                             fmaxf(fmaxf(w->boundsMin.z - x.z, x.z - w->boundsMax.z), x.y - w->boundsMax.y)));
    }
}

/* Why a run broke, or NULL. */
static const char *broken(const Health *h, bool rested, double energyScale)
{
    if (!h->finite) return "non-finite state";
    if (h->escaped > 0.05f) return "left the room";
    if (h->worstRise > fmax(0.01, 0.01 * energyScale)) return "energy rose";
    if (h->deepest > 0.02f) return "sank > 2 cm into a surface";
    if (!rested) return "did not settle in 10 s";
    return NULL;
}

/* Signed volume of a body (sum of its elements). */
static double body_volume(const PhysicsWorld *w, int body)
{
    const PhysicsBody *b = &w->bodies[body];
    double v = 0.0;

    for (int t = b->firstTet; t < b->firstTet + b->tetCount; ++t)
    {
        const int *k = w->tets[t];
        Vec3 a = w->position[k[0]];

        v += vec3_dot(vec3_sub(w->position[k[1]], a), vec3_cross(vec3_sub(w->position[k[2]], a), vec3_sub(w->position[k[3]], a))) / 6.0;
    }

    return v;
}

static void test_breaking_point(WorkshopObject object)
{
    static PhysicsWorld w;
    const char *name = workshop_object_name(object);
    unsigned int seed = 4242u + (unsigned int)object;
    const float speeds[] = {1, 2, 4, 8, 16, 32, 64, 128};
    float survived = 0.0f;
    const char *why = NULL;
    float at = 0.0f;

    for (int k = 0; k < 8 && why == NULL; ++k)
    {
        int b = spawn_resting(&w, object, vec3(0, 0, 0));
        float tilt = lab_random(&seed, 0.0f, 0.25f * PI_F);
        float azimuth = lab_random(&seed, 0.0f, 2.0f * PI_F);
        Vec3 direction = vec3(sinf(tilt) * cosf(azimuth), cosf(tilt), sinf(tilt) * sinf(azimuth));
        Vec3 point = lab_upper_surface_point(&w, b, &seed);

        lab_impulse(&w, b, point, vec3_scale(direction, w.bodies[b].mass * speeds[k]));

        LabState hit = lab_state(&w, b);
        Health h = {hit.kinetic + hit.potential, 0.0, 0.0f, 0.0f, true};
        bool rested = lab_settle(&w, b, 10.0f, NULL, watch_health, &h);

        why = broken(&h, rested, h.energyStart);

        if (why == NULL)
            survived = speeds[k];
        else
            at = speeds[k];

        physics_world_destroy(&w);
    }

    char detail[220];

    if (why == NULL)
        snprintf(detail, sizeof(detail), "survives every upward hit up to dv = %.0f m/s", survived);
    else
        snprintf(detail, sizeof(detail), "survives up to dv = %.0f m/s; at %.0f m/s: %s", survived, at, why);

    /* "Good enough": a hit giving 8 m/s (thrown hard by hand) must not break the simulation. */
    verdict("M5", name, survived >= 8.0f, detail);
}

static void test_compress_stretch(WorkshopObject object)
{
    static PhysicsWorld w;
    const char *name = workshop_object_name(object);
    const float speeds[] = {1, 2, 4, 8, 16, 32};

    for (int mode = 0; mode < 2; ++mode)   /* 0 = compress, 1 = stretch */
    {
        float survived = 0.0f;
        const char *why = NULL;
        float at = 0.0f;
        float worstDrift = 0.0f, worstShape = 0.0f;

        for (int k = 0; k < 6 && why == NULL; ++k)
        {
            int b = spawn_resting(&w, object, vec3(0, 0, 0));
            const PhysicsBody *body = &w.bodies[b];
            int axis = long_axis(&w, b);

            /* The two extreme surface nodes along the long axis. */
            int low = body->firstNode, high = body->firstNode;

            for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
            {
                float c = axis == 0 ? w.position[i].x : w.position[i].z;

                if (c < (axis == 0 ? w.position[low].x : w.position[low].z)) low = i;
                if (c > (axis == 0 ? w.position[high].x : w.position[high].z)) high = i;
            }

            Vec3 direction = vec3_normalize(vec3_sub(w.position[high], w.position[low]));
            float sign = mode == 0 ? 1.0f : -1.0f;   /* compress: low pushed towards high */
            Vec3 impulse = vec3_scale(direction, sign * 0.5f * body->mass * speeds[k]);

            LabState before = lab_state(&w, b);
            double volume0 = body_volume(&w, b);
            Vec3 *rest = malloc(sizeof(Vec3) * (size_t)body->nodeCount);

            for (int i = 0; i < body->nodeCount; ++i)
                rest[i] = vec3_sub(w.position[body->firstNode + i], before.centre);

            lab_impulse(&w, b, w.position[low], impulse);
            lab_impulse(&w, b, w.position[high], vec3_neg(impulse));

            LabState hit = lab_state(&w, b);
            Health h = {hit.kinetic + hit.potential, 0.0, 0.0f, 0.0f, true};
            bool rested = lab_settle(&w, b, 10.0f, NULL, watch_health, &h);
            LabState after = lab_state(&w, b);

            /* Zero net impulse: the centre should not travel; a soft body should recover its shape. */
            float drift = vec3_length(vec3_sub(vec3(after.centre.x, 0, after.centre.z), vec3(before.centre.x, 0, before.centre.z)));
            float shape = (float)fabs(body_volume(&w, b) / volume0 - 1.0);

            why = broken(&h, rested, fmax(h.energyStart, 1.0));

            if (why == NULL)
            {
                survived = speeds[k];
                worstDrift = fmaxf(worstDrift, drift);
                worstShape = fmaxf(worstShape, shape);
            }
            else
            {
                at = speeds[k];
            }

            free(rest);
            physics_world_destroy(&w);
        }

        char detail[260];

        if (why == NULL)
            snprintf(detail, sizeof(detail), "%s: survives up to dv = %.0f m/s per end; centre drift %.1f mm, volume change %.2f%%",
                     mode == 0 ? "compress" : "stretch", survived, 1000.0f * worstDrift, 100.0f * worstShape);
        else
            snprintf(detail, sizeof(detail), "%s: survives up to dv = %.0f m/s per end (drift %.1f mm, volume %.2f%%); at %.0f m/s: %s",
                     mode == 0 ? "compress" : "stretch", survived, 1000.0f * worstDrift, 100.0f * worstShape, at, why);

        /* Good enough: survives 8 m/s; no net travel (< 2 cm); shape recovered (volume within 1%). */
        verdict("M6", name, survived >= 8.0f && worstDrift < 0.02f && worstShape < 0.01f, detail);
    }
}

/* ---------------------------------------------------------------- */
/* Acoustics                                                          */
/* ---------------------------------------------------------------- */

typedef struct
{
    SoundScene sound;
    Acoustics acoustics;
    float *mono;            /* Pa at the listener (mean of the ears) */
    float *stereo;
    int samples;
    int capacity;
    int firstContactStep;
    int impactSamples[64];      /* sample index of each impact event */
    int impacts;

} Recorder;

static Recorder recorder;

static void record_step(PhysicsWorld *w, int body, int step, void *user)
{
    (void)step;

    Recorder *r = user;
    float buffer[2 * FRAMES_PER_STEP];

    sound_scene_step(&r->sound, w, &r->acoustics, STEP);
    acoustics_render(&r->acoustics, buffer, FRAMES_PER_STEP);

    if (r->samples + FRAMES_PER_STEP > r->capacity)
    {
        r->capacity = 2 * (r->capacity + FRAMES_PER_STEP);
        r->mono = realloc(r->mono, sizeof(float) * (size_t)r->capacity);
        r->stereo = realloc(r->stereo, sizeof(float) * 2 * (size_t)r->capacity);
    }

    for (int i = 0; i < FRAMES_PER_STEP; ++i)
    {
        r->mono[r->samples + i] = 0.5f * (buffer[2 * i] + buffer[2 * i + 1]);
        r->stereo[2 * (r->samples + i)] = buffer[2 * i];
        r->stereo[2 * (r->samples + i) + 1] = buffer[2 * i + 1];
    }

    if (r->sound.impactsLastStep > 0 && r->impacts < 64)
        r->impactSamples[r->impacts++] = r->samples;

    r->samples += FRAMES_PER_STEP;

    if (r->firstContactStep < 0)
    {
        LabState s = lab_state(w, body);

        if (s.floorContacts > 0)
            r->firstContactStep = r->samples / FRAMES_PER_STEP - 1;
    }
}

static void recorder_start(Recorder *r, PhysicsWorld *w, Vec3 listener)
{
    r->samples = 0;
    r->firstContactStep = -1;
    r->impacts = 0;
    acoustics_init(&r->acoustics, SAMPLE_RATE);

    float lo[3] = {w->boundsMin.x, w->boundsMin.y, w->boundsMin.z};
    float hi[3] = {w->boundsMax.x, w->boundsMax.y, w->boundsMax.z};

    acoustics_set_room(&r->acoustics, lo, hi, concrete(w)->acousticAbsorption);
    sound_scene_init(&r->sound, w, SAMPLE_RATE);
    sound_scene_listener(&r->acoustics, listener, vec3(0, 0, 1));
}

static void recorder_stop(Recorder *r)
{
    sound_scene_destroy(&r->sound);
}

/* 16-bit stereo WAV, full scale = 2 Pa (100 dB SPL), like the application at full volume. */
static void write_wav(const char *path, const float *stereo, int frames)
{
    FILE *f = fopen(path, "wb");

    if (f == NULL)
        return;

    int dataBytes = frames * 4;
    int value;
    short s;

    fwrite("RIFF", 1, 4, f); value = 36 + dataBytes; fwrite(&value, 4, 1, f);
    fwrite("WAVEfmt ", 1, 8, f); value = 16; fwrite(&value, 4, 1, f);
    s = 1; fwrite(&s, 2, 1, f); s = 2; fwrite(&s, 2, 1, f);
    value = SAMPLE_RATE; fwrite(&value, 4, 1, f); value = SAMPLE_RATE * 4; fwrite(&value, 4, 1, f);
    s = 4; fwrite(&s, 2, 1, f); s = 16; fwrite(&s, 2, 1, f);
    fwrite("data", 1, 4, f); fwrite(&dataBytes, 4, 1, f);

    for (int i = 0; i < 2 * frames; ++i)
    {
        float x = fminf(fmaxf(stereo[i] / 2.0f, -1.0f), 1.0f);
        short q = (short)(x * 32767.0f);

        fwrite(&q, 2, 1, f);
    }

    fclose(f);
}

static double spl(double pascal)
{
    return pascal > 0.0 ? 20.0 * log10(pascal / 20e-6) : -999.0;
}

/* In-place radix-2 FFT of n complex values (re, im). */
static void fft(float *re, float *im, int n)
{
    for (int i = 1, j = 0; i < n; ++i)
    {
        int bit = n >> 1;

        for (; j & bit; bit >>= 1)
            j ^= bit;

        j ^= bit;

        if (i < j)
        {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }

    for (int length = 2; length <= n; length <<= 1)
    {
        float angle = -2.0f * PI_F / (float)length;

        for (int i = 0; i < n; i += length)
            for (int k = 0; k < length / 2; ++k)
            {
                float wr = cosf(angle * (float)k), wi = sinf(angle * (float)k);
                float ur = re[i + k], ui = im[i + k];
                float vr = re[i + k + length / 2] * wr - im[i + k + length / 2] * wi;
                float vi = re[i + k + length / 2] * wi + im[i + k + length / 2] * wr;

                re[i + k] = ur + vr; im[i + k] = ui + vi;
                re[i + k + length / 2] = ur - vr; im[i + k + length / 2] = ui - vi;
            }
    }
}

/* Frequency of the strongest spectral peak above 100 Hz in [start, end) (zero-padded to 16384). */
static float dominant_frequency(const float *x, int count, int start, int end)
{
    enum { N = 16384 };
    static float re[N], im[N];
    int length = end - start < N ? end - start : N;

    for (int i = 0; i < N; ++i)
    {
        float hann = i < length ? 0.5f - 0.5f * cosf(2.0f * PI_F * (float)i / (float)(length - 1)) : 0.0f;

        re[i] = start + i < count && i < length ? x[start + i] * hann : 0.0f;
        im[i] = 0.0f;
    }

    fft(re, im, N);

    int best = 0;
    float bestMagnitude = 0.0f;
    int lo = (int)(100.0f * N / SAMPLE_RATE);

    for (int k = lo; k < N / 2; ++k)
    {
        float m = re[k] * re[k] + im[k] * im[k];

        if (m > bestMagnitude)
        {
            bestMagnitude = m;
            best = k;
        }
    }

    return (float)best * SAMPLE_RATE / N;
}

/*
 * Decay time T60 of the component at `frequency` in [start, end):
 * demodulated envelope (5 ms averages), log-linear fit of its decay.
 */
static float mode_decay(const float *x, int start, int end, float frequency)
{
    int frame = SAMPLE_RATE / 200;
    double sumT = 0, sumL = 0, sumTT = 0, sumTL = 0;
    int n = 0;

    for (int f = start; f + frame <= end; f += frame)
    {
        double re = 0, im = 0;

        for (int i = 0; i < frame; ++i)
        {
            double phase = 2.0 * 3.14159265358979 * frequency * (double)(f + i) / SAMPLE_RATE;

            re += x[f + i] * cos(phase);
            im += x[f + i] * sin(phase);
        }

        double amplitude = sqrt(re * re + im * im) / frame;

        if (amplitude <= 0.0)
            continue;

        double t = (double)(f - start) / SAMPLE_RATE;
        double l = log(amplitude);

        sumT += t; sumL += l; sumTT += t * t; sumTL += t * l; n++;
    }

    if (n < 4)
        return 0.0f;

    double slope = (n * sumTL - sumT * sumL) / (n * sumTT - sumT * sumT);   /* 1/s, amplitude */

    return slope < 0.0 ? (float)(6.91 / -slope) : 99.0f;
}

static double rms(const float *x, int from, int to)
{
    double sum = 0.0;

    if (to <= from)
        return 0.0;

    for (int i = from; i < to; ++i)
        sum += (double)x[i] * x[i];

    return sqrt(sum / (to - from));
}

static void test_drop_sound(WorkshopObject object)
{
    static PhysicsWorld w;
    const char *name = workshop_object_name(object);
    Recorder *r = &recorder;

    lab_room(&w);

    int b = lab_spawn(&w, object, vec3(0, 1.0f, 0), quat_identity());

    place_lowest_at(&w, b, 0.30f);
    recorder_start(r, &w, vec3(1.0f, 0.4f, 0.0f));

    /* Fall, land, settle, then one more second of listening. */
    lab_settle(&w, b, 8.0f, NULL, record_step, r);

    int restSample = r->samples;

    for (int step = 0; step < 60; ++step)
        lab_step(&w, b, record_step, r);

    char path[160];

    snprintf(path, sizeof(path), "build/validation/%02d_drop.wav", (int)object);
    write_wav(path, r->stereo, r->samples);

    /* Onset: first sample above 1% of the peak. */
    float peak = 0.0f;

    for (int i = 0; i < r->samples; ++i)
        peak = fmaxf(peak, fabsf(r->mono[i]));

    int onset = 0;

    while (onset < r->samples && fabsf(r->mono[onset]) < 0.01f * peak)
        ++onset;

    double touch = sqrt(2.0 * 0.30 / 9.81);
    double propagation = sqrt(1.0 + 0.4 * 0.4) / 343.0;
    double onsetTime = (double)onset / SAMPLE_RATE;
    char detail[300];

    snprintf(detail, sizeof(detail), "peak %.1f dB SPL at 1 m (%.3f Pa)", spl(peak), peak);
    verdict("A1", name, spl(peak) >= 70.0 && spl(peak) <= 115.0, detail);

    const PhysicsMaterial *m = surface_material(&w, b);
    const BodyModes *modes = &r->sound.modes[b];
    /*
     * The ring (what A2 and A3 are about) is measured from 25 ms after
     * the onset: the first milliseconds hold the click of the impact
     * itself (rigid-body acceleration, 0.15-4 ms long), which is
     * broadband and would dominate both the spectrum and the decay.
     */
    int ring = onset + (int)(0.025f * SAMPLE_RATE);
    int ringEnd = r->samples;

    /* The ring lasts until the next impact (a bounce adds its own click). */
    for (int k = 0; k < r->impacts; ++k)
        if (r->impactSamples[k] > ring + (int)(0.01f * SAMPLE_RATE))
        {
            ringEnd = r->impactSamples[k];
            break;
        }

    if (ringEnd > ring + SAMPLE_RATE / 2)
        ringEnd = ring + SAMPLE_RATE / 2;

    float f = dominant_frequency(r->mono, r->samples, ring, ringEnd);
    float nearest = 1e30f;

    for (int k = 0; k < modes->modeCount; ++k)
        if (fabsf(modes->frequency[k] - f) < fabsf(nearest - f))
            nearest = modes->frequency[k];

    float physicalLoss = physics_material_get(w.bodies[b].material)->lossFactor;

    if (physicalLoss < 0.05f)
    {
        snprintf(detail, sizeof(detail), "ring %.0f-%.0f ms: dominant peak %.0f Hz, nearest mode %.0f Hz (%+.1f%%), %d modes from %.0f Hz",
                 1000.0f * (float)(ring - onset) / SAMPLE_RATE, 1000.0f * (float)(ringEnd - onset) / SAMPLE_RATE,
                 f, nearest, 100.0f * (f / nearest - 1.0f), modes->modeCount,
                 modes->modeCount ? modes->frequency[0] : 0.0f);
        verdict("A2", name, fabsf(f / nearest - 1.0f) < 0.05f, detail);
    }

    float t60 = mode_decay(r->mono, ring, ringEnd, f);
    PhysicsMaterialId id = w.bodies[b].material;
    bool metal = id == PHYSICS_MATERIAL_STEEL || id == PHYSICS_MATERIAL_ALUMINUM || id == PHYSICS_MATERIAL_COPPER;
    bool damped = id == PHYSICS_MATERIAL_RUBBER || id == PHYSICS_MATERIAL_EPS_FOAM || id == PHYSICS_MATERIAL_SILICONE_GEL;

    snprintf(detail, sizeof(detail), "T60 %.2f s of the %.0f Hz ring over %.0f ms (%s, loss factor %.3f)", t60, f,
             1000.0f * (float)(ringEnd - ring) / SAMPLE_RATE, metal ? "metal: > 0.3 s" : damped ? "damped: < 0.15 s" : "no bound",
             physicalLoss);
    verdict("A3", name, metal ? t60 > 0.3f : damped ? t60 < 0.15f : true, detail);

    snprintf(detail, sizeof(detail), "onset at %.1f ms, contact + propagation %.1f ms (%+.1f ms)", 1000.0 * onsetTime,
             1000.0 * (touch + propagation), 1000.0 * (onsetTime - touch - propagation));
    verdict("A4", name, fabs(onsetTime - touch - propagation) <= STEP + 0.002, detail);

    double quiet = rms(r->mono, restSample, r->samples);

    snprintf(detail, sizeof(detail), "1 s after rest: %.1f dB SPL rms (%.2g Pa)", spl(quiet), quiet);
    verdict("A5", name, quiet < 20e-6, detail);

    (void)m;
    recorder_stop(r);
    physics_world_destroy(&w);
}

static void test_slide_sound(WorkshopObject object)
{
    const char *name = workshop_object_name(object);
    Recorder *r = &recorder;
    double level[2] = {0, 0}, after[2] = {0, 0};
    const float speeds[2] = {0.7f, 1.5f};

    for (int k = 0; k < 2; ++k)
    {
        bool rested;

        /* Settle silently, then record from the push on. */
        static PhysicsWorld v;

        lab_room(&v);

        int b = lab_spawn(&v, object, vec3(0, 1.0f, 0), quat_identity());
        place_lowest_at(&v, b, 0.002f);
        lab_settle(&v, b, 5.0f, NULL, NULL, NULL);

        int axis = long_axis(&v, b);
        LabState s0 = lab_state(&v, b);
        Vec3 shift = axis == 0 ? vec3(-1.2f - s0.centre.x, 0, 0) : vec3(0, 0, -1.1f - s0.centre.z);
        const PhysicsBody *body = &v.bodies[b];

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
        {
            v.position[i] = vec3_add(v.position[i], shift);
            v.previous[i] = vec3_add(v.previous[i], shift);
        }

        lab_step(&v, b, NULL, NULL);
        recorder_start(r, &v, vec3_add(lab_state(&v, b).centre, vec3(axis == 0 ? 1.2f : 1.0f, 0.4f, axis == 0 ? 1.0f : 1.1f)));

        Vec3 direction = axis == 0 ? vec3(1, 0, 0) : vec3(0, 0, 1);

        lab_throw(&v, b, vec3_scale(direction, speeds[k]), vec3(0, 0, 0));

        float seconds = 0.0f;

        rested = lab_settle(&v, b, 10.0f, &seconds, record_step, r);

        int stop = r->samples - 30 * FRAMES_PER_STEP;   /* lab_settle waits 0.5 s of calm */

        for (int step = 0; step < 60; ++step)
            lab_step(&v, b, record_step, r);

        level[k] = rms(r->mono, 0, stop > 0 ? stop : r->samples);
        after[k] = rms(r->mono, stop + (int)(0.3f * SAMPLE_RATE), r->samples);

        char path[160];

        snprintf(path, sizeof(path), "build/validation/%02d_slide_%.1f.wav", (int)object, speeds[k]);
        write_wav(path, r->stereo, r->samples);

        recorder_stop(r);
        physics_world_destroy(&v);

        (void)rested;
    }

    char detail[300];

    snprintf(detail, sizeof(detail), "sliding: %.1f dB SPL at 0.7 m/s, %.1f dB at 1.5 m/s; 0.3 s after stopping: %.1f / %.1f dB",
             spl(level[0]), spl(level[1]), spl(after[0]), spl(after[1]));
    verdict("A6", name, spl(level[0]) > 0.0 && level[1] > level[0] && after[0] < 20e-6 && after[1] < 20e-6, detail);
}

int main(int argc, char **argv)
{
    bool mechanics = argc < 2 || strcmp(argv[1], "mechanics") == 0;
    bool acoustics = argc < 2 || strcmp(argv[1], "acoustics") == 0;

    if (mechanics)
    {
        printf("== Mechanics (docs/validation.md M1-M4)\n");

        for (int o = 0; o < WORKSHOP_OBJECT_COUNT; ++o)
        {
            test_impulses((WorkshopObject)o);
            test_throw((WorkshopObject)o);
            test_slide((WorkshopObject)o);
            test_bounce((WorkshopObject)o);
            test_breaking_point((WorkshopObject)o);
            test_compress_stretch((WorkshopObject)o);
        }
    }

    if (acoustics)
    {
        printf("== Acoustics (docs/validation.md A1-A6), WAV files in build/validation/\n");

        for (int o = 0; o < WORKSHOP_OBJECT_COUNT; ++o)
        {
            test_drop_sound((WorkshopObject)o);
            test_slide_sound((WorkshopObject)o);
        }
    }

    printf("%d of %d checks passed\n", checks - failures, checks);

    return failures == 0 ? 0 : 1;
}
