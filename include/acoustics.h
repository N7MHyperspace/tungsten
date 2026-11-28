#ifndef ACOUSTICS_H
#define ACOUSTICS_H

#include <stdbool.h>
#include <stdint.h>

#include "modal_sound.h"

/*
 * Real-time acoustic simulation of the scene (pure C, no SDL).
 *
 * Structure-borne sound
 *   Every body is a persistent bank of modal oscillators (physical
 *   units: modal mass, stiffness, damping). Impacts kick the modal
 *   velocities; persistent contacts couple the bodies through Hertz
 *   contact springs (vibration travels body to body) and drive them
 *   with the Stribeck friction law (stick-slip, texture noise); the
 *   massive walls absorb what enters them.
 *
 * Air-borne sound
 *   Each body radiates a pressure wave that travels at 343 m/s,
 *   falls off as 1/r and reflects on the concrete walls, floor and
 *   ceiling (image sources). The listener stands in front of the
 *   screen; each ear receives every path with its own delay, so the
 *   sound comes from where the object is. The same waves reach the
 *   other bodies and drive their modes (sympathetic vibration).
 *
 * Integration: semi-implicit (symplectic) Euler per sample, with
 * frequencies pre-warped so modes ring exactly at their frequency,
 * and couplings limited to the integrator's stability range.
 */

#define ACOUSTICS_MAX_BODIES 16
#define ACOUSTICS_MAX_CONTACTS 32
#define ACOUSTICS_PATHS 5               /* direct + 4 wall reflections */
#define ACOUSTICS_DELAY_SIZE 8192       /* samples, power of two       */
#define ACOUSTICS_MAX_PULSES 4

typedef struct
{
    int length;
    int position;
    float strength;                     /* Pa*m per sample peak        */

} AcousticPulse;

typedef struct
{
    bool active;
    bool touched;
    uint64_t key;

    int modeCount;
    float omegaSquared[SOUND_MAX_MODES];    /* pre-warped, 1/s^2         */
    float damping[SOUND_MAX_MODES];         /* 2 alpha, 1/s              */
    float inverseMass[SOUND_MAX_MODES];     /* 1/kg                      */
    float radiation[SOUND_MAX_MODES];       /* Pa*m per m/s              */
    float airCoupling[SOUND_MAX_MODES];

    float displacement[SOUND_MAX_MODES];    /* modal coordinates, m      */
    float velocity[SOUND_MAX_MODES];        /* m/s                       */
    float force[SOUND_MAX_MODES];           /* this sample, N            */

    float radiatingArea;
    float x;
    float y;

    /*
     * Sleeping: a body whose vibration has died out is skipped until
     * a force, impact or pulse wakes it (like rigid-body sleeping).
     */
    bool sleeping;
    bool excited;                       /* received a force this sample */

    /* Diffuse (statistical) vibration radiated this sample, Pa*m. */
    float diffuse;

    /* High-pass on the diffuse part: air cannot carry sub-audio motion. */
    float diffuseInput;
    float diffuseOutput;

    AcousticPulse pulses[ACOUSTICS_MAX_PULSES];

    /* Radiated source signal p * r (Pa*m), for propagation delays. */
    float history[ACOUSTICS_DELAY_SIZE];

    /* Paths to the ears [ear][path]: smoothed and target delays. */
    float pathDelay[2][ACOUSTICS_PATHS];
    float pathDelayTarget[2][ACOUSTICS_PATHS];
    float pathGain[2][ACOUSTICS_PATHS];

    /* Air paths from every other body (index = source slot). */
    float airDelay[ACOUSTICS_MAX_BODIES];
    float airDelayTarget[ACOUSTICS_MAX_BODIES];
    float airGain[ACOUSTICS_MAX_BODIES];

} AcousticBody;

typedef struct
{
    bool active;
    bool touched;
    uint64_t key;

    int bodyA;                          /* slot, or -1 for the ground  */
    int bodyB;

    SoundContact parameters;

    /* Smoothed per sample to avoid steps at the physics rate. */
    float normalForce;
    float slipSpeed;

    /* Regularization of sign(v) keeping the friction stable. */
    float epsilon;

    /* Texture noise: white noise through a one-pole low-pass. */
    uint32_t random;
    float noise;
    float noiseCoefficient;
    float noiseGain;

} AcousticContact;

typedef struct
{
    float sampleRate;
    float timeStep;

    AcousticBody bodies[ACOUSTICS_MAX_BODIES];
    AcousticContact contacts[ACOUSTICS_MAX_CONTACTS];

    int writePosition;

    /* Room: walls at x = 0 and x = width, floor y = 0, ceiling y = height. */
    float roomWidth;
    float roomHeight;
    float wallReflection;               /* pressure reflection factor  */

    /* Listener centred in front of the screen. */
    float listenerX;
    float listenerY;
    float listenerDistance;             /* m in front of the scene     */

    float delaySmoothing;               /* per-sample smoothing factor */
    float diffuseHighPass;              /* one-pole high-pass pole     */
    float parameterSmoothing;

} Acoustics;

void acoustics_init(Acoustics *acoustics, float sampleRate);

/* Room size (m) and the walls' acoustic absorption coefficient (0..1). */
void acoustics_set_room(
    Acoustics *acoustics,
    float width,
    float height,
    float wallAbsorption
);

void acoustics_set_listener(
    Acoustics *acoustics,
    float x,
    float y,
    float distance
);

/*
 * Per physics step: begin, update every body and contact that exists,
 * add impacts, end. Bodies and contacts not updated since begin are
 * removed at end.
 */
void acoustics_begin_step(Acoustics *acoustics);
void acoustics_update_body(Acoustics *acoustics, const SoundBody *body);
void acoustics_update_contact(Acoustics *acoustics, const SoundContact *contact);
void acoustics_impact(Acoustics *acoustics, const SoundImpact *impact);
void acoustics_end_step(Acoustics *acoustics);

/* Renders interleaved stereo pressure at the ears, Pa. */
void acoustics_render(Acoustics *acoustics, float *stereo, int frames);

#endif
