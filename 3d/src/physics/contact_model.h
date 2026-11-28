#ifndef TUNGSTEN_CONTACT_MODEL_H
#define TUNGSTEN_CONTACT_MODEL_H

#include "physics/material.h"

/*
 * Contact mechanics between two materials.
 *
 * One place for the physics shared by the soft-body simulation
 * (restitution, friction) and the sound models (contact duration,
 * energy partition, friction law, surface noise), so mechanics and
 * acoustics always agree. Pure math, no dependencies.
 */

/* Impact speed used for the per-pair restitution table, m/s. */
#define CONTACT_REFERENCE_SPEED 2.0

/*
 * Effective (Hertz) contact modulus, Pa:
 *   1/E* = (1 - nu1^2)/E1 + (1 - nu2^2)/E2
 */
double contact_effective_modulus(const PhysicsMaterial *a, const PhysicsMaterial *b);

/*
 * Duration of a Hertzian impact at `speed` (m/s), seconds:
 *   tau ~ E*^(-2/5) * v^(-1/5)
 */
double contact_duration(const PhysicsMaterial *a, const PhysicsMaterial *b, double speed);

/*
 * Coefficient of restitution of an impact at `speed` (m/s):
 * plastic losses (Thornton's elastic-perfectly-plastic model) times
 * viscoelastic losses (internal damping during the contact).
 */
double contact_restitution(const PhysicsMaterial *a, const PhysicsMaterial *b, double speed);

/*
 * Share of the contact's elastic energy stored by `a` (0..1). The
 * more compliant body deforms more, stores more energy and is the
 * one that is excited (and absorbs) the most.
 */
double contact_energy_share(const PhysicsMaterial *a, const PhysicsMaterial *b);

/*
 * Friction of the pair. The softer surface governs (Bowden-Tabor
 * adhesion theory: mu = shear strength / hardness of the softer
 * material), for the static and kinetic values and the Stribeck
 * velocity alike.
 */
double contact_static_friction(const PhysicsMaterial *a, const PhysicsMaterial *b);
double contact_kinetic_friction(const PhysicsMaterial *a, const PhysicsMaterial *b);
double contact_stribeck_velocity(const PhysicsMaterial *a, const PhysicsMaterial *b);

/*
 * Stribeck friction law at sliding speed v (m/s):
 *   mu(v) = mu_k + (mu_s - mu_k) * exp(-(v / v_s)^2)
 * Shared by the physics (friction force) and the friction sound.
 */
double contact_friction_law(
    double staticFriction,
    double kineticFriction,
    double stribeckVelocity,
    double speed
);

/*
 * Root-mean-square slope of the two surface textures combined. In
 * the ploughing model of friction, asperity slope is the friction
 * fluctuation: delta mu ~ slope.
 */
double contact_roughness_slope(const PhysicsMaterial *a, const PhysicsMaterial *b);

/*
 * Highest frequency of the texture excitation at sliding speed v:
 * the finer texture is crossed at v / spacing asperities per second.
 */
double contact_texture_frequency(
    const PhysicsMaterial *a,
    const PhysicsMaterial *b,
    double speed
);

#endif
