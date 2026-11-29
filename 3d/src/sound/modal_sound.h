#ifndef MODAL_SOUND_H
#define MODAL_SOUND_H

#include <stdint.h>

/*
 * Plain data passed from the sound models (vibration, impact_sound,
 * contact_sound) to the acoustics engine. Physical units throughout.
 * No dependencies, so the models and the engine stay independent.
 *
 * Mode arrays are indexed by the body's mode list (SoundBody); the
 * models and the engine build that list the same way, so index i
 * always means the same mode of the same body.
 */

#define SOUND_MAX_MODES 24

/* Key of the immovable surroundings (walls, floor, ceiling). */
#define SOUND_GROUND_KEY 0u

/* A vibrating body of the scene. */
typedef struct
{
    uint64_t key;                           /* stable id, never 0          */

    int modeCount;
    float frequency[SOUND_MAX_MODES];       /* Hz                          */
    float decay[SOUND_MAX_MODES];           /* amplitude decay rate, 1/s   */
    float modalMass[SOUND_MAX_MODES];       /* kg                          */
    float radiation[SOUND_MAX_MODES];       /* Pa*m per m/s                */
    float airCoupling[SOUND_MAX_MODES];     /* N per (Pa * m^2)            */

    float radiatingArea;                         /* m^2                         */

    float x;                                /* centre in the room, m       */
    float y;
    float z;

} SoundBody;

/* An impact on one body. */
typedef struct
{
    uint64_t key;                           /* body hit                    */

    /* Instantaneous change of each modal velocity, m/s. */
    float velocityKick[SOUND_MAX_MODES];

    /*
     * Rigid-body acceleration noise: a half-sine pressure pulse,
     * given as pressure x distance (Pa*m).
     */
    float pulseDuration;                    /* s                           */
    float pulseStrength;                    /* Pa*m                        */

} SoundImpact;

/*
 * A persistent contact between two bodies (or a body and the ground).
 *
 * Structural coupling: a spring-damper across the contact, acting on
 * the bodies' vibration along the contact normal, carries vibration
 * from one body to the other.
 *
 * Friction: the Stribeck friction law acts on the relative tangential
 * velocity (sliding speed + vibration), producing stick-slip and
 * texture noise that drive the modes of both bodies.
 */
typedef struct
{
    uint64_t key;                           /* stable contact id           */

    uint64_t bodyA;                         /* SOUND_GROUND_KEY = ground   */
    uint64_t bodyB;

    /* Mode shape x direction at the contact point, per mode. */
    float normalCouplingA[SOUND_MAX_MODES];
    float normalCouplingB[SOUND_MAX_MODES];
    float tangentCouplingA[SOUND_MAX_MODES];
    float tangentCouplingB[SOUND_MAX_MODES];

    /* Normal contact spring (Hertz) and its damping. */
    float stiffness;                        /* N/m                         */
    float damping;                          /* N*s/m                       */

    /* Energy carried away into an immovable massive partner. */
    float groundDamping;                    /* N*s/m                       */

    /*
     * Diffuse (high-frequency) vibration: radiated pressure x distance
     * per newton of fluctuating friction force, for each body
     * (statistical energy analysis, see contact_sound.c).
     */
    float diffuseGainA;                     /* Pa*m per N                  */
    float diffuseGainB;

    /* Friction law of the pair. */
    float staticFriction;
    float kineticFriction;
    float stribeckVelocity;                 /* m/s                         */
    float roughnessSlope;                   /* friction fluctuation, rms   */
    float textureFrequency;                 /* Hz at the current speed     */

    /* State from the last physics step. */
    float normalForce;                      /* N                           */
    float slipSpeed;                        /* m/s, A relative to B        */

} SoundContact;

#endif
