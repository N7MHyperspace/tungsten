#ifndef CONTACT_SOUND_H
#define CONTACT_SOUND_H

#include <stdbool.h>
#include <stdint.h>

#include "material.h"
#include "modal_sound.h"

/*
 * Physically based model of a persistent contact (resting, stacked
 * or sliding bodies).
 *
 *   - Structural coupling: a Hertz contact spring (stiffness grows
 *     with the load) plus material damping. It carries vibration
 *     across the interface; impedance mismatch (steel on rubber)
 *     makes it reflect most of it, matched materials pass it on.
 *   - Ground: an immovable massive partner (the concrete walls)
 *     absorbs the vibration that enters it, like a semi-infinite
 *     solid: damping = rho c * contact area.
 *   - Friction: the Stribeck law of the pair plus the surface
 *     texture, which the acoustics engine turns into stick-slip and
 *     sliding noise.
 *
 * Pure math: no SDL, Box2D or Flecs.
 */

/* One side of a contact, in that body's own frame. */
typedef struct
{
    uint64_t key;                   /* SOUND_GROUND_KEY for the walls     */
    const Material *material;

    /* Body geometry (ignored for the ground). */
    float width;
    float height;
    float mass;
    float radiatingArea;

    float pointX;                   /* contact point, body-local, m       */
    float pointY;
    float normalX;                  /* contact normal A -> B, body-local  */
    float normalY;
    float tangentX;                 /* contact tangent, body-local        */
    float tangentY;

} ContactSide;

typedef struct
{
    uint64_t key;                   /* stable contact id                  */

    ContactSide a;
    ContactSide b;

    float normalForce;              /* N                                  */
    float slipSpeed;                /* tangential speed of A relative to
                                       B, m/s                             */

} ContactDescription;

bool contact_sound_build(
    const ContactDescription *contact,
    float sampleRate,
    SoundContact *sound
);

#endif
