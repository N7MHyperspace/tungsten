#ifndef IMPACT_SOUND_H
#define IMPACT_SOUND_H

#include <stdbool.h>
#include <stdint.h>

#include "material.h"
#include "modal_sound.h"

/*
 * Physically based impact excitation (energy-consistent).
 *
 *   1. A fraction of the impact's kinetic energy (centre-of-mass
 *      frame) becomes structural vibration.
 *   2. It is shared between the two bodies by compliance: the softer
 *      body deforms more, stores more and receives more
 *      (contact_energy_share). Rubber hit by steel takes almost all
 *      of it, which is why steel dropped on rubber barely rings.
 *   3. Within the body it is spread over the modes by how strongly
 *      the contact couples to each (mode shape x force direction),
 *      the contact spectrum (Hertzian contact time) and modal mass.
 *
 * The result is a velocity kick per mode, given to the acoustics
 * engine, where the body keeps ringing, exchanges vibration with the
 * bodies it touches and radiates into the room.
 *
 * Pure math: no SDL, Box2D or Flecs.
 */

typedef struct
{
    uint64_t key;                   /* the vibrating body                 */

    const Material *material;
    const Material *otherMaterial;  /* what it collided with              */

    float width;                    /* body size along local x, m         */
    float height;                   /* body size along local y, m         */
    float mass;                     /* body mass, kg                      */
    float radiatingArea;                 /* area that pushes the air, m^2           */
    float otherMass;                /* other body's mass, 0 = immovable   */

    float hitX;                     /* contact point, body-local, m       */
    float hitY;                     /*   (origin at the body centre)      */

    float forceX;                   /* direction of the force acting on   */
    float forceY;                   /*   this body, body-local, unit      */

    float speed;                    /* approach speed, m/s                */

} ImpactDescription;

/* Highest mode frequency used for `sampleRate` (shared by all models). */
float sound_max_frequency(float sampleRate);

/* Returns false when the impact excites nothing audible. */
bool impact_sound_build(
    const ImpactDescription *impact,
    float sampleRate,
    SoundImpact *sound
);

#endif
