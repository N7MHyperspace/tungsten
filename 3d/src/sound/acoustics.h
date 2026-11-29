#ifndef ACOUSTICS_H
#define ACOUSTICS_H

#include <stdbool.h>
#include <stdint.h>

#include "sound/modal_sound.h"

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
 *   falls off as 1/r and reflects on the six faces of the room
 *   (first-order image sources). The listener is the camera; each ear
 *   receives every path with its own delay, so the sound comes from
 *   where the object is relative to where you stand and look. The same waves reach the
 *   other bodies and drive their modes (sympathetic vibration).
 *
 * Integration: semi-implicit (symplectic) Euler per sample, with
 * frequencies pre-warped so modes ring exactly at their frequency,
 * and couplings limited to the integrator's stability range.
 */

#define ACOUSTICS_MAX_BODIES 16
#define ACOUSTICS_MAX_CONTACTS 32
#define ACOUSTICS_PATHS 7               /* direct + 6 wall reflections */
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
    float z;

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

    /* As given by the physics, before the stability clamp (end of step). */
    float rawStiffness;
    float rawDamping;

    /*
     * Slowly tracked rest gap (~50 ms): the spring carries vibration,
     * not the static load. Re-zeroing it every physics step stopped the
     * energy pumping of a rolling body but snapped the force at 60 Hz
     * (an audible buzz at 60 Hz harmonics).
     */
    float gapOffset;

    /*
     * Couplings in use (per sample): they glide to the physics' new
     * values over a few ms instead of jumping every physics step.
     */
    float normalCouplingA[SOUND_MAX_MODES];
    float normalCouplingB[SOUND_MAX_MODES];
    bool couplingsReady;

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

    /* Room: an axis-aligned box. */
    float roomMin[3];
    float roomMax[3];
    float wallReflection;               /* pressure reflection factor  */

    /* Listener: ear positions and the head's right direction. */
    float leftEar[3];
    float rightEar[3];
    float rightAxis[3];

    float delaySmoothing;               /* per-sample smoothing factor */
    float diffuseHighPass;              /* one-pole high-pass pole     */
    float parameterSmoothing;
    float restGapTracking;              /* per sample, ~50 ms         */

} Acoustics;

void acoustics_init(Acoustics *acoustics, float sampleRate);

/* Room box (m) and the walls' acoustic absorption coefficient (0..1). */
void acoustics_set_room(
    Acoustics *acoustics,
    const float minimum[3],
    const float maximum[3],
    float wallAbsorption
);

/* Listener head: position, right direction (unit), ear spacing 18 cm. */
void acoustics_set_listener(
    Acoustics *acoustics,
    const float position[3],
    const float right[3]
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
