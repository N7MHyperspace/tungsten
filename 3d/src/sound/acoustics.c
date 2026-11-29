#include "sound/acoustics.h"

#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846

#define SPEED_OF_SOUND_AIR 343.0f       /* m/s */
#define EAR_SPACING 0.18f               /* m   */

/* Bodies closer than this are treated as this far apart for 1/r. */
#define MIN_AIR_DISTANCE 0.25f          /* m */

/* Smoothing time constants. */
#define DELAY_SMOOTHING_TIME 0.02f      /* s: moving sources glide (Doppler) */
#define PARAMETER_SMOOTHING_TIME 0.005f /* s: physics-rate values            */

/* Below this, sliding noise is sub-audio motion that does not radiate. */
#define DIFFUSE_HIGH_PASS 100.0f        /* Hz */

/* Lowest texture frequency (very slow sliding). */
#define MIN_TEXTURE_FREQUENCY 0.5f      /* Hz */

/* Fraction of the integrator's stability limit used by couplings. */
#define STABILITY_MARGIN 0.5f

/* Reset a body whose vibration exceeds this (numerical safety). */
#define MAX_MODAL_VELOCITY 1000.0f      /* m/s */

#define DELAY_MASK (ACOUSTICS_DELAY_SIZE - 1)

/* Slip speed above which surface texture is excited at all, m/s. */
#define SLIDING_TEXTURE_SPEED 0.02f

/* Slip speed at which the texture fluctuation has its nominal amplitude, m/s. */
#define SLIDING_REFERENCE_SPEED 1.0f

/* ---------------------------------------------------------------- */
/* Lookup                                                             */
/* ---------------------------------------------------------------- */

static int find_body(const Acoustics *acoustics, uint64_t key)
{
    if (key == SOUND_GROUND_KEY)
        return -1;

    for (int i = 0; i < ACOUSTICS_MAX_BODIES; ++i)
    {
        if (acoustics->bodies[i].active && acoustics->bodies[i].key == key)
            return i;
    }

    return -1;
}

static int find_contact(const Acoustics *acoustics, uint64_t key)
{
    for (int i = 0; i < ACOUSTICS_MAX_CONTACTS; ++i)
    {
        if (acoustics->contacts[i].active && acoustics->contacts[i].key == key)
            return i;
    }

    return -1;
}

/* Fractional delay read with linear interpolation (delay >= 1). */
static float read_delayed(const float *history, int writePosition, float delay)
{
    int whole = (int)delay;
    float fraction = delay - (float)whole;

    float a = history[(writePosition - whole) & DELAY_MASK];
    float b = history[(writePosition - whole - 1) & DELAY_MASK];

    return a + (b - a) * fraction;
}

static float clamp_delay(float delay)
{
    float maximum = (float)(ACOUSTICS_DELAY_SIZE - 2);

    if (delay < 1.0f) return 1.0f;
    if (delay > maximum) return maximum;

    return delay;
}

/* ---------------------------------------------------------------- */
/* Setup                                                              */
/* ---------------------------------------------------------------- */

void acoustics_init(Acoustics *acoustics, float sampleRate)
{
    memset(acoustics, 0, sizeof(*acoustics));

    acoustics->sampleRate = sampleRate;
    acoustics->timeStep = 1.0f / sampleRate;

    acoustics->delaySmoothing =
        1.0f - expf(-1.0f / (DELAY_SMOOTHING_TIME * sampleRate));
    acoustics->parameterSmoothing =
        1.0f - expf(-1.0f / (PARAMETER_SMOOTHING_TIME * sampleRate));

    /* Rest gap of the contact springs: tracks over ~50 ms. */
    acoustics->restGapTracking = 1.0f - expf(-1.0f / (0.05f * sampleRate));
    acoustics->diffuseHighPass =
        expf(-2.0f * (float)PI * DIFFUSE_HIGH_PASS / sampleRate);

    for (int a = 0; a < 3; ++a)
    {
        acoustics->roomMin[a] = -5.0f;
        acoustics->roomMax[a] = 5.0f;
        acoustics->rightAxis[a] = a == 0 ? 1.0f : 0.0f;
        acoustics->leftEar[a] = a == 0 ? -0.5f * EAR_SPACING : 0.0f;
        acoustics->rightEar[a] = a == 0 ? 0.5f * EAR_SPACING : 0.0f;
    }

    acoustics->wallReflection = 1.0f;
}

void acoustics_set_room(
    Acoustics *acoustics,
    const float minimum[3],
    const float maximum[3],
    float wallAbsorption
)
{
    for (int a = 0; a < 3; ++a)
    {
        acoustics->roomMin[a] = minimum[a];
        acoustics->roomMax[a] = maximum[a];
    }

    /* Energy absorption alpha -> pressure reflection sqrt(1 - alpha). */
    float absorption = fminf(fmaxf(wallAbsorption, 0.0f), 1.0f);

    acoustics->wallReflection = sqrtf(1.0f - absorption);
}

void acoustics_set_listener(
    Acoustics *acoustics,
    const float position[3],
    const float right[3]
)
{
    for (int a = 0; a < 3; ++a)
    {
        acoustics->rightAxis[a] = right[a];
        acoustics->leftEar[a] = position[a] - 0.5f * EAR_SPACING * right[a];
        acoustics->rightEar[a] = position[a] + 0.5f * EAR_SPACING * right[a];
    }
}

/* ---------------------------------------------------------------- */
/* Geometry: paths to the ears and between bodies                      */
/* ---------------------------------------------------------------- */

static void update_paths(Acoustics *acoustics, AcousticBody *body)
{
    float position[3] = {body->x, body->y, body->z};
    float reflection = acoustics->wallReflection;

    /* Direct path, then the image of the source in each of the 6 faces. */
    float source[ACOUSTICS_PATHS][3];
    float sourceGain[ACOUSTICS_PATHS];

    for (int a = 0; a < 3; ++a)
        source[0][a] = position[a];

    sourceGain[0] = 1.0f;

    for (int face = 0; face < 6; ++face)
    {
        int axis = face / 2;
        float wall = face % 2 == 0 ? acoustics->roomMin[axis] : acoustics->roomMax[axis];

        for (int a = 0; a < 3; ++a)
            source[face + 1][a] = position[a];

        source[face + 1][axis] = 2.0f * wall - position[axis];
        sourceGain[face + 1] = reflection;
    }

    float samplesPerMeter = acoustics->sampleRate / SPEED_OF_SOUND_AIR;

    float head[3];

    for (int a = 0; a < 3; ++a)
        head[a] = 0.5f * (acoustics->leftEar[a] + acoustics->rightEar[a]);

    for (int ear = 0; ear < 2; ++ear)
    {
        const float *earPosition = ear == 0 ? acoustics->leftEar : acoustics->rightEar;
        float side = ear == 0 ? -1.0f : 1.0f;

        for (int p = 0; p < ACOUSTICS_PATHS; ++p)
        {
            float d[3];
            float toHead[3];

            for (int a = 0; a < 3; ++a)
            {
                d[a] = source[p][a] - earPosition[a];
                toHead[a] = source[p][a] - head[a];
            }

            float distance = fmaxf(sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]), MIN_AIR_DISTANCE);
            float headDistance = fmaxf(sqrtf(toHead[0] * toHead[0] + toHead[1] * toHead[1] +
                                             toHead[2] * toHead[2]), MIN_AIR_DISTANCE);

            /*
             * Head shadow: the ear facing away from the source gets
             * less (simple interaural level difference).
             */
            float lateral = (toHead[0] * acoustics->rightAxis[0] + toHead[1] * acoustics->rightAxis[1] +
                             toHead[2] * acoustics->rightAxis[2]) / headDistance;
            float shadow = 1.0f + 0.3f * side * lateral;

            body->pathDelayTarget[ear][p] = clamp_delay(distance * samplesPerMeter);
            body->pathGain[ear][p] = sourceGain[p] * shadow / distance;
        }
    }
}

static void update_air_paths(Acoustics *acoustics)
{
    float samplesPerMeter = acoustics->sampleRate / SPEED_OF_SOUND_AIR;

    for (int receiver = 0; receiver < ACOUSTICS_MAX_BODIES; ++receiver)
    {
        AcousticBody *body = &acoustics->bodies[receiver];

        if (!body->active)
            continue;

        for (int source = 0; source < ACOUSTICS_MAX_BODIES; ++source)
        {
            const AcousticBody *other = &acoustics->bodies[source];

            if (source == receiver || !other->active)
            {
                body->airGain[source] = 0.0f;
                continue;
            }

            float dx = other->x - body->x;
            float dy = other->y - body->y;
            float dz = other->z - body->z;
            float distance = fmaxf(sqrtf(dx * dx + dy * dy + dz * dz), MIN_AIR_DISTANCE);

            body->airDelayTarget[source] = clamp_delay(distance * samplesPerMeter);
            body->airGain[source] = 1.0f / distance;
        }
    }
}

/* ---------------------------------------------------------------- */
/* Per-step updates                                                    */
/* ---------------------------------------------------------------- */

void acoustics_begin_step(Acoustics *acoustics)
{
    for (int i = 0; i < ACOUSTICS_MAX_BODIES; ++i)
        acoustics->bodies[i].touched = false;

    for (int i = 0; i < ACOUSTICS_MAX_CONTACTS; ++i)
        acoustics->contacts[i].touched = false;
}

void acoustics_update_body(Acoustics *acoustics, const SoundBody *source)
{
    if (source->key == SOUND_GROUND_KEY)
        return;

    int index = find_body(acoustics, source->key);
    bool created = false;

    if (index < 0)
    {
        for (int i = 0; i < ACOUSTICS_MAX_BODIES; ++i)
        {
            if (!acoustics->bodies[i].active)
            {
                index = i;
                break;
            }
        }

        if (index < 0)
            return;

        created = true;
    }

    AcousticBody *body = &acoustics->bodies[index];

    if (created)
    {
        memset(body, 0, sizeof(*body));

        body->active = true;
        body->key = source->key;

        float dt = acoustics->timeStep;
        int count = source->modeCount;

        if (count > SOUND_MAX_MODES)
            count = SOUND_MAX_MODES;

        for (int i = 0; i < count; ++i)
        {
            /*
             * Symplectic Euler rings at Omega where
             * 2 sin(Omega dt / 2) = omega dt: pre-warp omega so the
             * simulated frequency is exactly the physical one.
             */
            double omega = 2.0 * PI * source->frequency[i];
            double warped = 2.0 / dt * sin(omega * dt / 2.0);

            body->omegaSquared[i] = (float)(warped * warped);
            body->damping[i] = 2.0f * source->decay[i];
            body->inverseMass[i] = 1.0f / source->modalMass[i];
            body->radiation[i] = source->radiation[i];
            body->airCoupling[i] = source->airCoupling[i];
        }

        body->modeCount = count;
        body->radiatingArea = source->radiatingArea;
    }

    body->touched = true;
    body->x = source->x;
    body->y = source->y;
    body->z = source->z;

    update_paths(acoustics, body);

    /* New bodies start with settled delays (no glide from zero). */
    if (created)
        memcpy(body->pathDelay, body->pathDelayTarget, sizeof(body->pathDelay));
}

/* Sum of coupling^2 / modal mass: how easily the contact point moves. */
/*
 * Stability budget the modes coupled at a point leave for a contact.
 * Symplectic Euler on m x'' + c x' + k x = 0 is stable while
 * w^2 dt^2 + 2 (c/m) dt < 4. Each coupled mode already uses its own
 * w^2 dt^2 and damping; the contact may only add what remains
 * (dimensionless, in units of 1 / dt^2).
 */
static float stability_budget(const AcousticBody *body, const float *coupling, float dt)
{
    if (body == NULL)
        return 4.0f;

    float budget = 4.0f;

    for (int i = 0; i < body->modeCount; ++i)
    {
        if (coupling[i] == 0.0f)
            continue;

        float used = body->omegaSquared[i] * dt * dt + body->damping[i] * dt;

        budget = fminf(budget, 4.0f - used);
    }

    return fmaxf(budget, 0.0f);
}

static float point_mobility(const AcousticBody *body, const float *coupling)
{
    if (body == NULL)
        return 0.0f;

    float sum = 0.0f;

    for (int i = 0; i < body->modeCount; ++i)
        sum += coupling[i] * coupling[i] * body->inverseMass[i];

    return sum;
}

static float point_value(const AcousticBody *body, const float *coupling, const float *state);

void acoustics_update_contact(Acoustics *acoustics, const SoundContact *source)
{
    int bodyA = find_body(acoustics, source->bodyA);
    int bodyB = find_body(acoustics, source->bodyB);

    /* Nothing vibrates on either side. */
    if (bodyA < 0 && bodyB < 0)
        return;

    int index = find_contact(acoustics, source->key);
    bool created = false;

    if (index < 0)
    {
        for (int i = 0; i < ACOUSTICS_MAX_CONTACTS; ++i)
        {
            if (!acoustics->contacts[i].active)
            {
                index = i;
                break;
            }
        }

        if (index < 0)
            return;

        created = true;
    }

    AcousticContact *contact = &acoustics->contacts[index];

    if (created)
    {
        memset(contact, 0, sizeof(*contact));

        contact->active = true;
        contact->key = source->key;
        contact->random = 0x9E3779B9u ^ (uint32_t)source->key;
        contact->normalForce = source->normalForce;
        contact->slipSpeed = source->slipSpeed;
    }

    contact->touched = true;
    contact->bodyA = bodyA;
    contact->bodyB = bodyB;
    contact->parameters = *source;

    const AcousticBody *a = bodyA >= 0 ? &acoustics->bodies[bodyA] : NULL;
    const AcousticBody *b = bodyB >= 0 ? &acoustics->bodies[bodyB] : NULL;

    /* A new contact starts from the physics' coupling and its current gap. */
    if (!contact->couplingsReady)
    {
        memcpy(contact->normalCouplingA, source->normalCouplingA, sizeof(contact->normalCouplingA));
        memcpy(contact->normalCouplingB, source->normalCouplingB, sizeof(contact->normalCouplingB));
        contact->gapOffset = point_value(a, source->normalCouplingA, a ? a->displacement : NULL) -
                             point_value(b, source->normalCouplingB, b ? b->displacement : NULL);
        contact->couplingsReady = true;
    }

    float dt = acoustics->timeStep;

    /*
     * Keep the explicit integration stable: the contact coordinate
     * sees stiffness k * M and damping c * M, where M is the summed
     * point mobility of both sides.
     */
    float normalMobility =
        point_mobility(a, source->normalCouplingA) +
        point_mobility(b, source->normalCouplingB);

    contact->rawStiffness = source->stiffness;
    contact->rawDamping = source->damping + source->groundDamping;

    if (normalMobility > 0.0f)
    {
        /*
         * (Refined in acoustics_end_step, where the budget is shared
         * among all contacts of a body.) What the coupled modes leave (high modes near 16 kHz already
         * use ~3 of the 4), shared half to stiffness, half to damping.
         * Without this, a contact on a 11 kHz mode pushed it past the
         * stability limit and the scene "rang" at 160 dB at rest.
         */
        float budget = STABILITY_MARGIN * fminf(stability_budget(a, source->normalCouplingA, dt),
                                                stability_budget(b, source->normalCouplingB, dt));
        float maxStiffness = 0.5f * budget / (dt * dt * normalMobility);
        float maxDamping = 0.5f * budget / (2.0f * dt * normalMobility);

        contact->parameters.stiffness = fminf(source->stiffness, maxStiffness);
        contact->parameters.damping =
            fminf(source->damping + source->groundDamping, maxDamping);
    }
    else
    {
        contact->parameters.damping = source->damping + source->groundDamping;
    }

    /*
     * Friction: F = N mu tanh(v / eps) has slope N mu / eps at v = 0,
     * a damper on the tangential coordinate; eps keeps it stable.
     */
    float tangentMobility =
        point_mobility(a, source->tangentCouplingA) +
        point_mobility(b, source->tangentCouplingB);

    contact->epsilon = fmaxf(
        1.0e-4f,
        source->normalForce * source->staticFriction * tangentMobility * dt /
            STABILITY_MARGIN);

    /* Texture noise filter, normalized to unit rms. */
    /*
     * The texture is crossed at slip / spacing asperities per second:
     * slow sliding only makes sub-audio fluctuations.
     */
    float cutoff = fminf(fmaxf(source->textureFrequency, MIN_TEXTURE_FREQUENCY),
                         0.45f * acoustics->sampleRate);

    float coefficient = expf(-2.0f * (float)PI * cutoff / acoustics->sampleRate);

    contact->noiseCoefficient = coefficient;
    contact->noiseGain =
        sqrtf(3.0f * (1.0f + coefficient) / fmaxf(1.0f - coefficient, 1.0e-6f));
}

void acoustics_impact(Acoustics *acoustics, const SoundImpact *impact)
{
    int index = find_body(acoustics, impact->key);

    if (index < 0)
        return;

    AcousticBody *body = &acoustics->bodies[index];

    for (int i = 0; i < body->modeCount; ++i)
        body->velocity[i] += impact->velocityKick[i];

    if (impact->pulseStrength <= 0.0f)
        return;

    /*
     * Half-sine pulse; when shorter than a few samples, keep its area
     * (what the ear integrates) rather than its peak.
     */
    float samples = impact->pulseDuration * acoustics->sampleRate;
    int length = (int)ceilf(samples);

    if (length < 2)
        length = 2;

    for (int p = 0; p < ACOUSTICS_MAX_PULSES; ++p)
    {
        AcousticPulse *pulse = &body->pulses[p];

        if (pulse->position < pulse->length)
            continue;

        pulse->length = length;
        pulse->position = 0;
        pulse->strength = impact->pulseStrength * samples / (float)length;

        break;
    }
}

void acoustics_end_step(Acoustics *acoustics)
{
    for (int i = 0; i < ACOUSTICS_MAX_CONTACTS; ++i)
    {
        if (!acoustics->contacts[i].touched)
            acoustics->contacts[i].active = false;
    }

    /*
     * Share each body's stability budget among all contacts acting on
     * it: two contacts each taking the whole budget (a bar on the floor
     * and on a beam) pushed its modes past the limit again.
     */
    int count[ACOUSTICS_MAX_BODIES] = {0};

    for (int i = 0; i < ACOUSTICS_MAX_CONTACTS; ++i)
    {
        const AcousticContact *c = &acoustics->contacts[i];

        if (!c->active)
            continue;

        if (c->bodyA >= 0) count[c->bodyA]++;
        if (c->bodyB >= 0) count[c->bodyB]++;
    }

    float dt = acoustics->timeStep;

    for (int i = 0; i < ACOUSTICS_MAX_CONTACTS; ++i)
    {
        AcousticContact *c = &acoustics->contacts[i];

        if (!c->active)
            continue;

        const AcousticBody *a = c->bodyA >= 0 ? &acoustics->bodies[c->bodyA] : NULL;
        const AcousticBody *b = c->bodyB >= 0 ? &acoustics->bodies[c->bodyB] : NULL;

        float mobility = point_mobility(a, c->parameters.normalCouplingA) +
                         point_mobility(b, c->parameters.normalCouplingB);

        if (mobility <= 0.0f)
            continue;

        float shareA = a != NULL ? stability_budget(a, c->parameters.normalCouplingA, dt) / (float)count[c->bodyA] : 4.0f;
        float shareB = b != NULL ? stability_budget(b, c->parameters.normalCouplingB, dt) / (float)count[c->bodyB] : 4.0f;
        float budget = STABILITY_MARGIN * fminf(shareA, shareB);

        /*
         * One budget for everything this contact does to these modes:
         * a third to the normal spring, a third to its damping, a third
         * to friction (near zero slip, N mu tanh(v / eps) is a damper of
         * slope N mu / eps on the same modes). Each sized alone, they
         * added up past the limit and a resting steel rod rang at 140 dB.
         */
        c->parameters.stiffness = fminf(c->rawStiffness, budget / (3.0f * dt * dt * mobility));
        c->parameters.damping = fminf(c->rawDamping, budget / (3.0f * 2.0f * dt * mobility));

        float tangentMobility = point_mobility(a, c->parameters.tangentCouplingA) +
                                point_mobility(b, c->parameters.tangentCouplingB);

        if (tangentMobility > 0.0f)
        {
            float shareFriction = budget / 3.0f;

            c->epsilon = fmaxf(1.0e-4f, c->parameters.normalForce * c->parameters.staticFriction * tangentMobility * dt /
                                            fmaxf(shareFriction, 1.0e-6f));
        }
    }

    for (int i = 0; i < ACOUSTICS_MAX_BODIES; ++i)
    {
        if (!acoustics->bodies[i].touched)
            acoustics->bodies[i].active = false;
    }

    update_air_paths(acoustics);
}

/* ---------------------------------------------------------------- */
/* Rendering                                                           */
/* ---------------------------------------------------------------- */

static float next_noise(AcousticContact *contact)
{
    /* xorshift32 -> uniform [-1, 1] */
    uint32_t x = contact->random;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;

    contact->random = x;

    float white = (float)x * (2.0f / 4294967296.0f) - 1.0f;

    contact->noise = white + contact->noiseCoefficient * (contact->noise - white);

    return contact->noise * contact->noiseGain;
}

static float stribeck(const SoundContact *p, float speed)
{
    float ratio = speed / fmaxf(p->stribeckVelocity, 1.0e-6f);

    return p->kineticFriction +
           (p->staticFriction - p->kineticFriction) * expf(-ratio * ratio);
}

static float point_value(const AcousticBody *body, const float *coupling,
                         const float *state)
{
    if (body == NULL)
        return 0.0f;

    float sum = 0.0f;

    for (int i = 0; i < body->modeCount; ++i)
        sum += coupling[i] * state[i];

    return sum;
}

static void apply_force(AcousticBody *body, const float *coupling, float force)
{
    if (body == NULL)
        return;

    for (int i = 0; i < body->modeCount; ++i)
        body->force[i] += force * coupling[i];
}

static void contact_forces(Acoustics *acoustics, AcousticContact *contact)
{
    const SoundContact *p = &contact->parameters;

    AcousticBody *a = contact->bodyA >= 0 ? &acoustics->bodies[contact->bodyA] : NULL;
    AcousticBody *b = contact->bodyB >= 0 ? &acoustics->bodies[contact->bodyB] : NULL;

    float smoothing = acoustics->parameterSmoothing;

    contact->normalForce += (p->normalForce - contact->normalForce) * smoothing;
    contact->slipSpeed += (p->slipSpeed - contact->slipSpeed) * smoothing;

    /*
     * Normal spring-damper on the relative normal vibration. The
     * static load is carried by the rigid-body simulation; only the
     * vibration around it is exchanged here.
     */
    /* Couplings glide to the physics' values (no jumps at the physics rate). */
    for (int i = 0; i < SOUND_MAX_MODES; ++i)
    {
        contact->normalCouplingA[i] += (p->normalCouplingA[i] - contact->normalCouplingA[i]) * smoothing;
        contact->normalCouplingB[i] += (p->normalCouplingB[i] - contact->normalCouplingB[i]) * smoothing;
    }

    float gap =
        point_value(a, contact->normalCouplingA, a ? a->displacement : NULL) -
        point_value(b, contact->normalCouplingB, b ? b->displacement : NULL);

    float gapRate =
        point_value(a, contact->normalCouplingA, a ? a->velocity : NULL) -
        point_value(b, contact->normalCouplingB, b ? b->velocity : NULL);

    /* The rest gap follows slowly: the spring carries vibration, not the static load. */
    contact->gapOffset += (gap - contact->gapOffset) * acoustics->restGapTracking;

    float normal = p->stiffness * (gap - contact->gapOffset) + p->damping * gapRate;

    apply_force(a, contact->normalCouplingA, -normal);
    apply_force(b, contact->normalCouplingB, normal);

    /* Friction on the relative tangential velocity. */
    if (contact->normalForce <= 0.0f)
        return;

    float relative =
        contact->slipSpeed +
        point_value(a, p->tangentCouplingA, a ? a->velocity : NULL) -
        point_value(b, p->tangentCouplingB, b ? b->velocity : NULL);

    /*
     * Ploughing over the asperities: delta mu = slope x texture noise,
     * only while sliding (asperities are crossed at the slip speed). At
     * zero slip, N x noise x tanh(v / eps) became a damper of random
     * sign on the modes: half the time negative, it pumped a rod that
     * had just stopped sliding to 140 dB.
     */
    float slipSpeed = fabsf(contact->slipSpeed);
    float sliding = fminf(slipSpeed / SLIDING_TEXTURE_SPEED, 1.0f);

    /*
     * Asperities are crossed more often and harder at higher speed:
     * measured roughness noise rises about 20 log10(v) dB. The
     * fluctuation scales with v / 1 m/s.
     */
    float texture = p->roughnessSlope * next_noise(contact) * sliding * (slipSpeed / SLIDING_REFERENCE_SPEED);

    float direction = tanhf(relative / contact->epsilon);

    float friction =
        contact->normalForce * (stribeck(p, fabsf(relative)) + texture) * direction;

    apply_force(a, p->tangentCouplingA, -friction);
    apply_force(b, p->tangentCouplingB, friction);

    /*
     * The same fluctuating force excites the bodies' dense high
     * modes (statistical layer); only while actually sliding.
     */
    float fluctuation = contact->normalForce * texture * fabsf(direction);

    if (a != NULL)
        a->diffuse += p->diffuseGainA * fluctuation;

    if (b != NULL)
        b->diffuse += p->diffuseGainB * fluctuation;
}

static void air_forces(Acoustics *acoustics, AcousticBody *body, int self)
{
    float pressure = 0.0f;

    for (int source = 0; source < ACOUSTICS_MAX_BODIES; ++source)
    {
        const AcousticBody *other = &acoustics->bodies[source];

        if (source == self || !other->active)
            continue;

        body->airDelay[source] +=
            (body->airDelayTarget[source] - body->airDelay[source]) *
            acoustics->delaySmoothing;

        pressure += body->airGain[source] *
                    read_delayed(other->history, acoustics->writePosition,
                                 body->airDelay[source]);
    }

    float load = pressure * body->radiatingArea;

    for (int i = 0; i < body->modeCount; ++i)
        body->force[i] += load * body->airCoupling[i];
}

static float integrate_body(Acoustics *acoustics, AcousticBody *body)
{
    float dt = acoustics->timeStep;
    float source = 0.0f;
    bool unstable = false;

    for (int i = 0; i < body->modeCount; ++i)
    {
        float acceleration =
            -body->omegaSquared[i] * body->displacement[i] -
            body->damping[i] * body->velocity[i] +
            body->force[i] * body->inverseMass[i];

        body->velocity[i] += dt * acceleration;
        body->displacement[i] += dt * body->velocity[i];

        source += body->radiation[i] * body->velocity[i];

        if (!(fabsf(body->velocity[i]) < MAX_MODAL_VELOCITY))
            unstable = true;

        body->force[i] = 0.0f;
    }

    if (unstable)
    {
        memset(body->velocity, 0, sizeof(body->velocity));
        memset(body->displacement, 0, sizeof(body->displacement));
        source = 0.0f;
    }

    /* Diffuse layer through the high-pass. */
    float highPassed =
        acoustics->diffuseHighPass *
        (body->diffuseOutput + body->diffuse - body->diffuseInput);

    body->diffuseInput = body->diffuse;
    body->diffuseOutput = highPassed;
    body->diffuse = 0.0f;

    source += highPassed;

    for (int p = 0; p < ACOUSTICS_MAX_PULSES; ++p)
    {
        AcousticPulse *pulse = &body->pulses[p];

        if (pulse->position >= pulse->length)
            continue;

        float phase = ((float)pulse->position + 0.5f) / (float)pulse->length;

        source += pulse->strength * sinf((float)PI * phase);

        pulse->position++;
    }

    return source;
}

void acoustics_render(Acoustics *acoustics, float *stereo, int frames)
{
    for (int frame = 0; frame < frames; ++frame)
    {
        /* Structure-borne forces through the contacts. */
        for (int c = 0; c < ACOUSTICS_MAX_CONTACTS; ++c)
        {
            if (acoustics->contacts[c].active)
                contact_forces(acoustics, &acoustics->contacts[c]);
        }

        /* Air-borne forces from the other bodies' sound. */
        for (int b = 0; b < ACOUSTICS_MAX_BODIES; ++b)
        {
            if (acoustics->bodies[b].active)
                air_forces(acoustics, &acoustics->bodies[b], b);
        }

        /* Advance every body and record what it radiates. */
        int write = (acoustics->writePosition + 1) & DELAY_MASK;

        for (int b = 0; b < ACOUSTICS_MAX_BODIES; ++b)
        {
            AcousticBody *body = &acoustics->bodies[b];

            if (body->active)
                body->history[write] = integrate_body(acoustics, body);
        }

        acoustics->writePosition = write;

        /* Propagate to the ears along every path. */
        float left = 0.0f;
        float right = 0.0f;

        for (int b = 0; b < ACOUSTICS_MAX_BODIES; ++b)
        {
            AcousticBody *body = &acoustics->bodies[b];

            if (!body->active)
                continue;

            for (int p = 0; p < ACOUSTICS_PATHS; ++p)
            {
                for (int ear = 0; ear < 2; ++ear)
                {
                    float *delay = &body->pathDelay[ear][p];

                    *delay += (body->pathDelayTarget[ear][p] - *delay) *
                              acoustics->delaySmoothing;

                    float value = body->pathGain[ear][p] *
                        read_delayed(body->history, write, *delay);

                    if (ear == 0)
                        left += value;
                    else
                        right += value;
                }
            }
        }

        stereo[2 * frame] = left;
        stereo[2 * frame + 1] = right;
    }
}
