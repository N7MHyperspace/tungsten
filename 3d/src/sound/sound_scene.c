#include "sound/sound_scene.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "physics/contact_model.h"
#include "physics/thermal.h"

#define PI 3.14159265358979323846

#define SPEED_OF_SOUND_AIR 343.0
#define AIR_DENSITY 1.2                 /* kg/m^3 */
/*
 * Residual viscous air loss, 1/s (radiation damping is computed per mode
 * from the radiated power; this placeholder used to be 2/s and made
 * metals stop ringing too early).
 */
#define AIR_DAMPING 0.1
#define MAX_AUDIBLE_FREQUENCY 16000.0f

/* Hertz contact radius of curvature at a mesh corner (as in 2D). */
#define CONTACT_RADIUS 0.005

/* Steps after first touch during which the solver's impulse kicks the modes. */
#define IMPACT_WINDOW_STEPS 3

/*
 * Fraction of an impact's kinetic energy (centre-of-mass frame) that
 * becomes structural vibration: a few percent for solid bodies
 * (measured; same value as the 2D engine). The impulse projection
 * decides which modes ring; this budget decides how much.
 */
#define VIBRATION_ENERGY_FRACTION 0.03

/* Band of the diffuse friction noise, Hz. */
#define DIFFUSE_MIN_FREQUENCY 500.0
#define DIFFUSE_MAX_FREQUENCY 5000.0

static uint64_t body_key(int body)
{
    return body < 0 ? SOUND_GROUND_KEY : (uint64_t)body + 1u;
}

static double radiation_efficiency(double frequency, double radius)
{
    double ka = 2.0 * PI * frequency / SPEED_OF_SOUND_AIR * radius;

    return ka * ka / (1.0 + ka * ka);
}

/* Spectrum of a half-sine force pulse of duration tau, 1 at 0 Hz. */
static double contact_spectrum(double frequency, double tau)
{
    double x = 2.0 * frequency * tau;
    double denominator = 1.0 - x * x;

    if (fabs(denominator) < 1.0e-6)
        return PI / 4.0;

    return fabs(cos(PI * frequency * tau) / denominator);
}

/* Loss factor at temperature T (same law as the solver's damping). */
static double loss_factor(const PhysicsMaterial *m, float temperature, float ambient)
{
    return m->lossFactor * fmax(1.0 + m->dampingTemperatureCoefficient * (temperature - ambient), 0.1);
}

/* ---------------------------------------------------------------- */
/* Setup                                                              */
/* ---------------------------------------------------------------- */

static Vec3 body_centre(const PhysicsWorld *world, int body, Vec3 *velocity)
{
    const PhysicsBody *b = &world->bodies[body];
    Vec3 c = vec3(0, 0, 0);
    Vec3 v = vec3(0, 0, 0);
    float mass = 0.0f;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        c = vec3_madd(c, world->position[i], world->mass[i]);
        v = vec3_madd(v, world->velocity[i], world->mass[i]);
        mass += world->mass[i];
    }

    if (velocity != NULL)
        *velocity = vec3_scale(v, 1.0f / mass);

    return vec3_scale(c, 1.0f / mass);
}

bool sound_scene_init(SoundScene *sound, PhysicsWorld *world, float sampleRate)
{
    memset(sound, 0, sizeof(*sound));

    sound->sampleRate = sampleRate;
    sound->bodyCount = world->bodyCount;
    sound->restOffset = malloc(sizeof(Vec3) * (size_t)world->nodeCount);

    if (sound->restOffset == NULL)
        return false;

    float maxFrequency = fminf(MAX_AUDIBLE_FREQUENCY, 0.35f * sampleRate);

    for (int b = 0; b < world->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];
        BodyModes *modes = &sound->modes[b];

        Vec3 centre = body_centre(world, b, &sound->velocity[b]);

        /* The modes live in the rest frame of world->restOffset. */
        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
            sound->restOffset[i] = world->restOffset[i];

        sound->rotation[b] = mat3_identity();
        sound->centre[b] = centre;

        /* A private copy of the physics' cached modes (rescaled below). */
        const BodyModes *shared = physics_world_body_modes(world, b);

        memset(modes, 0, sizeof(*modes));

        if (shared == NULL)
            continue;

        modes->body = b;
        modes->nodeCount = shared->nodeCount;
        modes->surfaceArea = shared->surfaceArea;

        for (int m = 0; m < shared->modeCount && shared->frequency[m] <= maxFrequency; ++m)
        {
            size_t size = sizeof(float) * 3 * (size_t)shared->nodeCount;

            modes->shape[m] = malloc(size);

            if (modes->shape[m] == NULL)
                break;

            memcpy(modes->shape[m], shared->shape[m], size);
            modes->frequency[m] = shared->frequency[m];
            modes->surfaceNormalRms[m] = shared->surfaceNormalRms[m];
            modes->modeCount = m + 1;
        }

        /*
         * Rescale each mass-normalized shape to a peak surface
         * displacement of 1: couplings are then dimensionless (as in
         * the 2D models) and the modal mass is the scale squared.
         */
        for (int m = 0; m < modes->modeCount; ++m)
        {
            float peak = 0.0f;

            for (int f = body->firstTriangle; f < body->firstTriangle + body->triangleCount; ++f)
                for (int k = 0; k < 3; ++k)
                {
                    int local = world->triangles[f][k] - body->firstNode;
                    const float *phi = &modes->shape[m][3 * local];
                    peak = fmaxf(peak, sqrtf(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2]));
                }

            float scale = peak > 0.0f ? 1.0f / peak : 1.0f;

            for (int i = 0; i < 3 * modes->nodeCount; ++i)
                modes->shape[m][i] *= scale;

            modes->surfaceNormalRms[m] *= scale;
            sound->modalMass[b][m] = scale * scale;
        }
    }

    return true;
}

void sound_scene_rebind(SoundScene *sound, const PhysicsWorld *world)
{
    for (int b = 0; b < world->bodyCount && b < sound->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];
        Vec3 centre = body_centre(world, b, &sound->velocity[b]);

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
            sound->restOffset[i] = world->restOffset[i];

        sound->centre[b] = centre;
        sound->rotation[b] = mat3_identity();
    }

    memset(sound->impactWindow, 0, sizeof(sound->impactWindow));
    sound->impactsTotal = 0;
}

void sound_scene_destroy(SoundScene *sound)
{
    for (int b = 0; b < sound->bodyCount; ++b)
        modal_free(&sound->modes[b]);

    free(sound->restOffset);
    memset(sound, 0, sizeof(*sound));
}

/* ---------------------------------------------------------------- */
/* Per step                                                           */
/* ---------------------------------------------------------------- */

/* Rotation of the body from its rest frame (polar decomposition). */
static Mat3 body_rotation(const SoundScene *sound, const PhysicsWorld *world, int body, Vec3 centre,
                          Mat3 previous)
{
    const PhysicsBody *b = &world->bodies[body];
    Mat3 a = mat3_zero();

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        a = mat3_add(a, mat3_scale(mat3_outer(vec3_sub(world->position[i], centre), sound->restOffset[i]),
                                   world->mass[i]));

    if (fabsf(mat3_determinant(a)) < 1.0e-12f)
        return previous;

    /* Newton iteration for the orthogonal factor: R <- (R + R^-T) / 2. */
    Mat3 r = a;

    for (int iteration = 0; iteration < 12; ++iteration)
    {
        float det = mat3_determinant(r);

        if (fabsf(det) < 1.0e-20f)
            return previous;

        r = mat3_scale(mat3_add(r, mat3_transpose(mat3_inverse(r))), 0.5f);
    }

    return r;
}

/* Mode shape (rest frame) at a node, projected on a world direction. */
static void node_coupling(const SoundScene *sound, const PhysicsWorld *world, int body, int node,
                          Vec3 direction, float weight, float *coupling)
{
    const BodyModes *modes = &sound->modes[body];
    int local = node - world->bodies[body].firstNode;
    Vec3 rest = mat3_mul_vec(mat3_transpose(sound->rotation[body]), direction);

    for (int m = 0; m < modes->modeCount; ++m)
    {
        const float *phi = &modes->shape[m][3 * local];
        coupling[m] += weight * (phi[0] * rest.x + phi[1] * rest.y + phi[2] * rest.z);
    }
}

/* Couplings at a contact point: the node for side A, the triangle for B. */
static void point_coupling(const SoundScene *sound, const PhysicsWorld *world, const PhysicsContact *c,
                           bool sideA, Vec3 direction, float *coupling)
{
    if (sideA)
    {
        node_coupling(sound, world, world->nodeBody[c->node], c->node, direction, 1.0f, coupling);
        return;
    }

    int body = world->triangleBody[c->triangle];

    for (int k = 0; k < 3; ++k)
        node_coupling(sound, world, body, world->triangles[c->triangle][k], direction, c->bary[k], coupling);
}

static Vec3 point_velocity(const PhysicsWorld *world, const PhysicsContact *c, bool sideA)
{
    if (sideA)
        return world->velocity[c->node];

    if (c->kind != PHYSICS_CONTACT_TRIANGLE)
        return vec3(0, 0, 0);

    Vec3 v = vec3(0, 0, 0);

    for (int k = 0; k < 3; ++k)
        v = vec3_madd(v, world->velocity[world->triangles[c->triangle][k]], c->bary[k]);

    return v;
}

/*
 * Statistical (diffuse) vibration of the body's dense high modes, as in
 * the 2D model (contact_sound.c): the body is treated as a plate of
 * half its surface area and the thickness that gives its mass.
 */
static double diffuse_gain(const PhysicsWorld *world, const SoundScene *sound, int body, double frequency,
                           double lossFactor)
{
    if (body < 0)
        return 0.0;

    const PhysicsBody *b = &world->bodies[body];
    const PhysicsMaterial *material = physics_material_get(b->material);

    double surface = sound->modes[body].surfaceArea;
    double area = 0.5 * surface;
    double thickness = b->mass / (material->density * area);
    double nu = material->poissonRatio;
    double rigidity = material->youngModulus * thickness * thickness * thickness / (12.0 * (1.0 - nu * nu));
    double mobility = 1.0 / (8.0 * sqrt(rigidity * material->density * thickness));

    double omega = 2.0 * PI * frequency;
    double efficiency = radiation_efficiency(frequency, sqrt(surface / PI));

    /*
     * Below the coincidence frequency f_c = c^2 / (2 pi) sqrt(rho h / D)
     * bending waves are slower than sound and radiate poorly
     * (efficiency ~ sqrt(f / f_c)). A soft gel's f_c is far above the
     * audible range: without this its sliding was 106 dB.
     */
    double coincidence = SPEED_OF_SOUND_AIR * SPEED_OF_SOUND_AIR / (2.0 * PI) *
                         sqrt(material->density * thickness / rigidity);

    if (frequency < coincidence)
        efficiency *= sqrt(frequency / coincidence);
    double modalDensity = 0.5 * area * sqrt(material->density * thickness / rigidity);
    double overlap = frequency * lossFactor * modalDensity;

    return AIR_DENSITY * SPEED_OF_SOUND_AIR *
           sqrt(efficiency * surface * mobility / (4.0 * PI * omega * lossFactor * b->mass) *
                overlap / (1.0 + overlap));
}

typedef struct
{
    int a;                      /* body of the node                        */
    int b;                      /* other body, -1 = room                   */

    float force;                /* N, sum                                  */
    float slip;                 /* force-weighted                          */
    float approach;             /* m/s, fastest closing node               */
    int strongest;              /* contact index with the largest force    */
    int count;

} Pair;

/* f ~ sqrt(E): the solver's thermal law, applied to the true modulus. */
static double pitch_factor(const PhysicsWorld *world, int body)
{
    const PhysicsMaterial *material = physics_material_get(world->bodies[body].material);
    float temperature = physics_thermal_body_temperature(world, body);

    return sqrt(fmax(physics_thermal_modulus_factor(material, temperature, world->thermal.ambient), 1.0e-4));
}

float sound_scene_body_frequency(const SoundScene *sound, const PhysicsWorld *world, int body, int mode)
{
    if (body < 0 || body >= sound->bodyCount || mode < 0 || mode >= sound->modes[body].modeCount)
        return 0.0f;

    return (float)(sound->modes[body].frequency[mode] * pitch_factor(world, body));
}

static void push_bodies(SoundScene *sound, const PhysicsWorld *world, Acoustics *acoustics)
{
    float ambient = world->thermal.ambient;

    for (int b = 0; b < world->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];
        const PhysicsMaterial *material = physics_material_get(body->material);
        const BodyModes *modes = &sound->modes[b];

        float temperature = physics_thermal_body_temperature(world, b);

        double pitch = pitch_factor(world, b);
        double eta = loss_factor(material, temperature, ambient);

        SoundBody out;

        memset(&out, 0, sizeof(out));

        out.key = body_key(b);
        out.modeCount = modes->modeCount < SOUND_MAX_MODES ? modes->modeCount : SOUND_MAX_MODES;
        out.radiatingArea = modes->surfaceArea;
        out.x = sound->centre[b].x;
        out.y = sound->centre[b].y;
        out.z = sound->centre[b].z;

        double radius = sqrt(modes->surfaceArea / PI);

        for (int m = 0; m < out.modeCount; ++m)
        {
            double frequency = modes->frequency[m] * pitch;
            double efficiency = radiation_efficiency(frequency, radius);
            double ka = 2.0 * PI * frequency / SPEED_OF_SOUND_AIR * radius;
            double rms = modes->surfaceNormalRms[m];

            /*
             * Radiation damping: the sound a mode radiates,
             * P = rho c sigma S <v_n^2>, is energy it loses; amplitude
             * decay rate rho c sigma S rms^2 / (2 m). Without it, bodies
             * driving each other through the air form a loop that can
             * gain energy (light bodies: foam, plank, thin sheet).
             */
            double radiationDamping = AIR_DENSITY * SPEED_OF_SOUND_AIR * efficiency * modes->surfaceArea *
                                      rms * rms / (2.0 * sound->modalMass[b][m]);

            out.frequency[m] = (float)frequency;
            out.decay[m] = (float)(PI * frequency * eta + AIR_DAMPING + radiationDamping);
            out.modalMass[m] = sound->modalMass[b][m];
            out.radiation[m] = (float)(AIR_DENSITY * SPEED_OF_SOUND_AIR *
                                       sqrt(efficiency * modes->surfaceArea / (4.0 * PI)) * rms);
            out.airCoupling[m] = (float)(rms * fmin(1.0, ka));
        }

        acoustics_update_body(acoustics, &out);
    }
}

void sound_scene_step(SoundScene *sound, const PhysicsWorld *world, Acoustics *acoustics, float dt)
{
    /*
     * Impulse each body received from its contacts this step, from its
     * momentum change (exact for every solver, whatever its contact
     * force model): J = m (dv - g dt).
     */
    float bodyImpulse[PHYSICS_MAX_BODIES];

    for (int b = 0; b < world->bodyCount && b < sound->bodyCount; ++b)
    {
        Vec3 previous = sound->velocity[b];

        sound->centre[b] = body_centre(world, b, &sound->velocity[b]);

        Vec3 change = vec3_sub(vec3_sub(sound->velocity[b], previous), vec3_scale(world->gravity, dt));

        bodyImpulse[b] = world->bodies[b].mass * vec3_length(change);
        sound->rotation[b] = body_rotation(sound, world, b, sound->centre[b], sound->rotation[b]);
    }

    acoustics_begin_step(acoustics);

    push_bodies(sound, world, acoustics);

    /* Group node contacts into body pairs. */
    Pair pairs[ACOUSTICS_MAX_CONTACTS];
    int pairCount = 0;

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        if (!c->active || c->normalForce <= 0.0f)
            continue;

        int a = world->nodeBody[c->node];
        int b = c->kind == PHYSICS_CONTACT_TRIANGLE ? world->triangleBody[c->triangle] : -1;

        int p = 0;

        while (p < pairCount && !(pairs[p].a == a && pairs[p].b == b))
            ++p;

        if (p == pairCount)
        {
            if (pairCount == ACOUSTICS_MAX_CONTACTS)
                continue;

            pairs[pairCount++] = (Pair){.a = a, .b = b, .strongest = i};
        }

        Pair *pair = &pairs[p];

        if (c->normalForce > world->contacts[pair->strongest].normalForce)
            pair->strongest = i;

        pair->force += c->normalForce;
        pair->slip += c->normalForce * c->slipSpeed;
        pair->approach = fmaxf(pair->approach, c->approachSpeed);
        pair->count++;
    }

    sound->impactsLastStep = 0;
    sound->slidingContacts = 0;
    sound->lastImpulse = 0.0f;
    sound->lastImpactSpeed = 0.0f;

    /* Contact force on each body, to share its impulse among its pairs. */
    float bodyForce[PHYSICS_MAX_BODIES];

    memset(bodyForce, 0, sizeof(bodyForce));

    for (int p = 0; p < pairCount; ++p)
    {
        bodyForce[pairs[p].a] += pairs[p].force;

        if (pairs[p].b >= 0)
            bodyForce[pairs[p].b] += pairs[p].force;
    }

    bool touching[PHYSICS_MAX_BODIES + 1][PHYSICS_MAX_BODIES + 1];

    memset(touching, 0, sizeof(touching));

    float ambient = world->thermal.ambient;

    for (int p = 0; p < pairCount; ++p)
    {
        Pair *pair = &pairs[p];
        const PhysicsContact *strongest = &world->contacts[pair->strongest];

        /* Surface materials where the pair touches (composite bodies). */
        const PhysicsMaterial *ma = physics_material_get((PhysicsMaterialId)world->nodeMaterial[strongest->node]);
        const PhysicsMaterial *mb = physics_material_get(pair->b >= 0
            ? (PhysicsMaterialId)world->triangleMaterial[strongest->triangle]
            : world->boundaryMaterial);

        int ia = pair->a + 1;
        int ib = pair->b + 1;

        touching[ia][ib] = true;

        /* ---- impacts: the solver's impulse, at its own contact points ---- */
        if (pair->approach > SOUND_IMPACT_SPEED && sound->impactWindow[ia][ib] == 0)
        {
            sound->impactWindow[ia][ib] = IMPACT_WINDOW_STEPS;
            sound->impactsLastStep++;
            sound->impactsTotal++;
            sound->lastImpactSpeed = fmaxf(sound->lastImpactSpeed, pair->approach);
        }

        if (sound->impactWindow[ia][ib] > 0)
        {
            double speed = fmax(pair->approach, SOUND_IMPACT_SPEED);
            double tau = contact_duration(ma, mb, speed);

            SoundImpact kickA;
            SoundImpact kickB;

            memset(&kickA, 0, sizeof(kickA));
            memset(&kickB, 0, sizeof(kickB));

            kickA.key = body_key(pair->a);
            kickB.key = body_key(pair->b);

            /*
             * The pair's impulse: its share of the body's impulse (by
             * contact force), the larger of the two bodies' estimates;
             * spread over the pair's contacts by force.
             */
            float pairImpulse = bodyImpulse[pair->a] * pair->force / fmaxf(bodyForce[pair->a], 1.0e-12f);

            if (pair->b >= 0)
                pairImpulse = fmaxf(pairImpulse,
                                    bodyImpulse[pair->b] * pair->force / fmaxf(bodyForce[pair->b], 1.0e-12f));

            float impulse = 0.0f;
            float couplingA[MODAL_MAX_MODES];
            float couplingB[MODAL_MAX_MODES];

            for (int i = 0; i < world->contactCount; ++i)
            {
                const PhysicsContact *c = &world->contacts[i];

                if (!c->active || c->normalForce <= 0.0f || world->nodeBody[c->node] != pair->a)
                    continue;

                int other = c->kind == PHYSICS_CONTACT_TRIANGLE ? world->triangleBody[c->triangle] : -1;

                if (other != pair->b)
                    continue;

                float j = pairImpulse * c->normalForce / pair->force;

                impulse += j;

                memset(couplingA, 0, sizeof(couplingA));
                memset(couplingB, 0, sizeof(couplingB));

                point_coupling(sound, world, c, true, c->normal, couplingA);

                for (int m = 0; m < sound->modes[pair->a].modeCount && m < SOUND_MAX_MODES; ++m)
                    kickA.velocityKick[m] += j * couplingA[m] / sound->modalMass[pair->a][m] *
                                             (float)contact_spectrum(sound->modes[pair->a].frequency[m], tau);

                if (pair->b >= 0)
                {
                    point_coupling(sound, world, c, false, vec3_neg(c->normal), couplingB);

                    for (int m = 0; m < sound->modes[pair->b].modeCount && m < SOUND_MAX_MODES; ++m)
                        kickB.velocityKick[m] += j * couplingB[m] / sound->modalMass[pair->b][m] *
                                                 (float)contact_spectrum(sound->modes[pair->b].frequency[m], tau);
                }
            }

            sound->lastImpulse = fmaxf(sound->lastImpulse, impulse);

            /* Rigid-body acceleration pulse (first step of the impact only). */
            bool first = sound->impactWindow[ia][ib] == IMPACT_WINDOW_STEPS;
            double ka = 2.0 * PI * (0.5 / tau) / SPEED_OF_SOUND_AIR;
            double efficiencyScale = ka * ka;

            for (int side = 0; side < 2; ++side)
            {
                int body = side == 0 ? pair->a : pair->b;
                SoundImpact *kick = side == 0 ? &kickA : &kickB;

                if (body < 0)
                    continue;

                /*
                 * Energy budget: the kicks of this step carry at most the
                 * body's share of VIBRATION_ENERGY_FRACTION of the impact
                 * energy, spread over the impact window. A raw projection
                 * of the impulse on every mode (sum of phi^2 at one point)
                 * can exceed the impact's whole kinetic energy.
                 */
                {
                    double massA = world->bodies[pair->a].mass;
                    double massB = pair->b >= 0 ? world->bodies[pair->b].mass : 0.0;
                    double reduced = massB > 0.0 ? massA * massB / (massA + massB) : massA;
                    double share = contact_energy_share(ma, mb);
                    double bodyShare = side == 0 ? share : 1.0 - share;
                    double budget = VIBRATION_ENERGY_FRACTION * 0.5 * reduced * speed * speed * bodyShare /
                                    IMPACT_WINDOW_STEPS;
                    double energy = 0.0;

                    for (int m = 0; m < sound->modes[body].modeCount && m < SOUND_MAX_MODES; ++m)
                        energy += 0.5 * sound->modalMass[body][m] * kick->velocityKick[m] * kick->velocityKick[m];

                    if (energy > budget && energy > 0.0)
                    {
                        float scale = (float)sqrt(budget / energy);

                        for (int m = 0; m < SOUND_MAX_MODES; ++m)
                            kick->velocityKick[m] *= scale;
                    }
                }

                if (first)
                {
                    double area = sound->modes[body].surfaceArea;
                    double radiusSquared = area / PI;
                    double efficiency = efficiencyScale * radiusSquared / (1.0 + efficiencyScale * radiusSquared);
                    /*
                     * The body's own velocity change (its momentum change),
                     * at most (1 + e) <= 2 times the approach speed: the
                     * pair's impulse divided by a light body's mass (30 g
                     * foam under a plank) would give tens of m/s.
                     */
                    double velocityChange = fmin(bodyImpulse[body] / world->bodies[body].mass, 2.0 * speed);

                    kick->pulseDuration = (float)tau;
                    kick->pulseStrength = (float)(AIR_DENSITY * SPEED_OF_SOUND_AIR * velocityChange *
                                                  sqrt(efficiency * area / (4.0 * PI)));
                }

                acoustics_impact(acoustics, kick);
            }
        }

        /* ---- persistent contact: coupling, friction, texture ---- */
        float load = pair->force;
        float slip = pair->force > 0.0f ? pair->slip / pair->force : 0.0f;

        if (slip < SOUND_SLIP_SPEED)
            slip = 0.0f;
        else
            sound->slidingContacts++;

        Vec3 normal = strongest->normal;
        Vec3 relative = vec3_sub(point_velocity(world, strongest, true), point_velocity(world, strongest, false));
        Vec3 tangential = vec3_sub(relative, vec3_scale(normal, vec3_dot(relative, normal)));
        float tangentialSpeed = vec3_length(tangential);
        Vec3 tangent = tangentialSpeed > 1.0e-6f
            ? vec3_scale(tangential, 1.0f / tangentialSpeed)
            : vec3_normalize(vec3_cross(normal, fabsf(normal.x) < 0.9f ? vec3(1, 0, 0) : vec3(0, 0, 1)));

        SoundContact out;

        memset(&out, 0, sizeof(out));

        out.key = ((uint64_t)ia << 32) | (uint64_t)ib;
        out.bodyA = body_key(pair->a);
        out.bodyB = body_key(pair->b);

        point_coupling(sound, world, strongest, true, normal, out.normalCouplingA);
        point_coupling(sound, world, strongest, true, tangent, out.tangentCouplingA);

        if (pair->b >= 0)
        {
            point_coupling(sound, world, strongest, false, vec3_neg(normal), out.normalCouplingB);
            point_coupling(sound, world, strongest, false, vec3_neg(tangent), out.tangentCouplingB);
        }

        double modulus = contact_effective_modulus(ma, mb);
        double perPoint = fmax(load / (float)pair->count, 0.0);
        double radius = cbrt(3.0 * perPoint * CONTACT_RADIUS / (4.0 * modulus));
        double stiffness = 2.0 * modulus * radius * pair->count;

        double share = contact_energy_share(ma, mb);
        float temperatureA = physics_thermal_body_temperature(world, pair->a);
        float temperatureB = pair->b >= 0 ? physics_thermal_body_temperature(world, pair->b) : ambient;
        double etaA = loss_factor(ma, temperatureA, ambient);
        double etaB = loss_factor(mb, temperatureB, ambient);
        double lossFactor = etaA * share + etaB * (1.0 - share);

        double massA = world->bodies[pair->a].mass;
        double massB = pair->b >= 0 ? world->bodies[pair->b].mass : 0.0;
        double lighter = massB > 0.0 ? fmin(massA, massB) : massA;

        out.stiffness = (float)stiffness;
        out.damping = (float)(lossFactor * sqrt(stiffness * lighter));

        if (pair->b < 0)
        {
            double waveSpeed = sqrt(mb->youngModulus / mb->density);
            out.groundDamping = (float)(mb->density * waveSpeed * PI * radius * radius * pair->count);
        }

        out.staticFriction = (float)contact_static_friction(ma, mb);
        out.kineticFriction = (float)contact_kinetic_friction(ma, mb);
        out.stribeckVelocity = (float)contact_stribeck_velocity(ma, mb);
        out.roughnessSlope = (float)contact_roughness_slope(ma, mb);
        out.textureFrequency = (float)contact_texture_frequency(ma, mb, slip);

        double band = fmin(fmax(0.5 * out.textureFrequency, DIFFUSE_MIN_FREQUENCY), DIFFUSE_MAX_FREQUENCY);

        out.diffuseGainA = (float)diffuse_gain(world, sound, pair->a, band, etaA);
        out.diffuseGainB = (float)diffuse_gain(world, sound, pair->b, band, etaB);

        out.normalForce = load;
        out.slipSpeed = slip;

        acoustics_update_contact(acoustics, &out);
    }

    /* Impact windows count down; separated pairs re-arm. */
    for (int a = 0; a <= PHYSICS_MAX_BODIES; ++a)
        for (int b = 0; b <= PHYSICS_MAX_BODIES; ++b)
        {
            if (!touching[a][b])
                sound->impactWindow[a][b] = 0;
            else if (sound->impactWindow[a][b] > 0)
                sound->impactWindow[a][b]--;
        }

    acoustics_end_step(acoustics);
}

void sound_scene_listener(Acoustics *acoustics, Vec3 position, Vec3 right)
{
    float p[3] = {position.x, position.y, position.z};
    float r[3] = {right.x, right.y, right.z};

    acoustics_set_listener(acoustics, p, r);
}
