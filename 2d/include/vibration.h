#ifndef VIBRATION_H
#define VIBRATION_H

#include "material.h"
#include "modal_sound.h"

/*
 * Vibration modes of a rectangular body, driven at one point.
 *
 * The body is modelled along each of its two axes as
 *   - a free-free Euler-Bernoulli beam (bending, driven by force
 *     across the axis), and
 *   - a free-free rod (longitudinal, driven by force along the axis).
 *
 * For each mode the model gives everything a simulator needs to turn
 * forces into sound: frequency, decay, modal mass, how strongly the
 * driving point couples to the mode, how much sound pressure the mode
 * radiates, and how strongly an incoming sound wave drives it.
 * Physical units throughout. Pure math: no SDL, Box2D or Flecs.
 */

#define VIBRATION_MAX_MODES 24

typedef struct
{
    float frequency;    /* Hz                                              */
    float decay;        /* amplitude decay rate alpha, 1/s                 */
    float modalMass;    /* kg                                              */
    float coupling;     /* mode shape at the drive point x force direction */
    float radiation;    /* far-field pressure x distance per modal
                           velocity, Pa*m / (m/s)                          */
    float airCoupling;  /* generalized force per (incident Pa * face m^2)  */

} VibrationMode;

typedef struct
{
    int count;
    VibrationMode modes[VIBRATION_MAX_MODES];

} VibrationModes;

typedef struct
{
    const Material *material;

    float width;        /* size along local x, m                           */
    float height;       /* size along local y, m                           */
    float mass;         /* kg                                              */
    float radiatingArea;     /* area that pushes the air (edges x depth), m^2     */

    float pointX;       /* drive point, body-local, m (origin at centre)   */
    float pointY;

    float directionX;   /* unit force direction, body-local                */
    float directionY;

} VibrationDrive;

/*
 * Fills `modes` with every mode below `maxFrequency` (Hz). The mode
 * list depends only on the body (material, size, mass), never on the
 * drive point or direction, so it is stable while a contact moves.
 */
void vibration_modes_build(
    const VibrationDrive *drive,
    float maxFrequency,
    VibrationModes *modes
);

/*
 * Fills the mode list of `body` (frequency, decay, modal mass,
 * radiation, air coupling) and its face area. The caller sets the
 * key and position.
 */
void vibration_sound_body(
    const VibrationDrive *drive,
    float maxFrequency,
    SoundBody *body
);

#endif
