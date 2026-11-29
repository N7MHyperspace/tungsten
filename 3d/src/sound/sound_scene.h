#ifndef TUNGSTEN_SOUND_SCENE_H
#define TUNGSTEN_SOUND_SCENE_H

#include <stdbool.h>

#include "core/math3d.h"
#include "physics/mat3.h"
#include "physics/world.h"
#include "sound/acoustics.h"
#include "sound/modal.h"

/*
 * Bridge from the physics to the acoustics engine.
 *
 *   bodies    -> vibration modes of each body's own mesh with the true
 *                material (modal.c), frequencies and damping following
 *                the body's temperature, position for propagation
 *   impacts   -> each contact that closes faster than SOUND_IMPACT_SPEED
 *                gives its body the impulse the solver applied, projected
 *                on the modes (mode shape at the node, along the normal),
 *                filtered by the Hertz contact spectrum
 *   contacts  -> one acoustic contact per touching pair: Hertz spring
 *                between the bodies' modes (vibration passes between
 *                them), friction law and texture driven by the solver's
 *                normal force and slip speed
 *   listener  -> the camera: position and right axis
 *
 * Modes are computed in each body's rest frame and rotated with it
 * (rotation from shape matching).
 */

#define SOUND_IMPACT_SPEED 0.3f         /* m/s, closing speed of an impact   */
#define SOUND_SLIP_SPEED 0.02f          /* m/s, slower counts as resting     */

typedef struct
{
    BodyModes modes[PHYSICS_MAX_BODIES];
    int bodyCount;

    float sampleRate;

    /* Mode shapes rescaled to a peak surface displacement of 1. */
    float modalMass[PHYSICS_MAX_BODIES][MODAL_MAX_MODES];       /* kg  */

    /* Rest frame: node offsets from the centre of mass at init. */
    Vec3 *restOffset;

    /* Rotation of each body (rest frame -> world), and centre of mass. */
    Mat3 rotation[PHYSICS_MAX_BODIES];
    Vec3 centre[PHYSICS_MAX_BODIES];
    Vec3 velocity[PHYSICS_MAX_BODIES];

    /* Steps left in the impact window of each pair (key = pair). */
    int impactWindow[PHYSICS_MAX_BODIES + 1][PHYSICS_MAX_BODIES + 1];

    /* Diagnostics for tests and the HUD. */
    int impactsLastStep;
    int impactsTotal;
    int slidingContacts;
    float lastImpulse;              /* N*s, largest impact of the last step */
    float lastImpactSpeed;          /* m/s                                  */

} SoundScene;

/* Modal analysis of every body (call after the bodies are created). */
bool sound_scene_init(SoundScene *sound, const PhysicsWorld *world, float sampleRate);
void sound_scene_destroy(SoundScene *sound);

/*
 * After the same bodies were re-created (scene reset): keeps the modes
 * (the meshes and materials are unchanged) and re-anchors the rest
 * frame and the impact state. Avoids re-running the modal analysis.
 */
void sound_scene_rebind(SoundScene *sound, const PhysicsWorld *world);

/*
 * Pushes one physics step's sound data to the engine (between
 * acoustics_begin_step / end_step, done here). `dt` is the step.
 */
void sound_scene_step(
    SoundScene *sound,
    const PhysicsWorld *world,
    Acoustics *acoustics,
    float dt
);

/* Frequency of a body's mode at its current temperature, Hz. */
float sound_scene_body_frequency(const SoundScene *sound, const PhysicsWorld *world, int body, int mode);

/* Listener at the camera. */
void sound_scene_listener(Acoustics *acoustics, Vec3 position, Vec3 right);

#endif
