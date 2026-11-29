#ifndef TUNGSTEN_THERMAL_H
#define TUNGSTEN_THERMAL_H

#include "physics/world.h"

/*
 * Thermal model of the scene.
 *
 * State: one temperature per mesh node (lumped heat capacity m c_p),
 * the room air temperature, and the walls (a reservoir at constant
 * temperature).
 *
 * Heat sources (each step):
 *   The amount is exactly the mechanical energy the solver dissipated
 *   (through a ledger that carries solver fluctuations as a temporary
 *   debt), so total energy is conserved and heat never exceeds what was
 *   lost. It is placed in proportion to the local mechanisms:
 *   - friction work at sliding contacts, shared between the two
 *     surfaces by thermal effusivity sqrt(k rho c) (Blok's partition);
 *   - material damping power in every element (damping stress on the
 *     strain rate);
 *   - impact energy m v^2 at the contacts that were hit, shared by
 *     compliance (the softer side deforms and heats more).
 * Heat transfer:
 *   - conduction inside the bodies (linear finite elements on the same
 *     tetrahedra);
 *   - conduction through contacts (constriction conductance 2 a k of a
 *     Hertz contact of radius a), into the walls for wall contacts;
 *   - convection to the room air and radiation to the walls from every
 *     surface triangle; air to walls by convection.
 * Effect on the mechanics (before each step):
 *   - thermal expansion of every element's rest shape;
 *   - temperature-dependent Young's modulus and damping, and softening
 *     above the glass transition.
 */

/* Initializes a body's thermal state (ambient temperature). */
void physics_thermal_add_body(PhysicsWorld *world, int body);

/*
 * Updates every element's rest shape and material from its temperature.
 * Returns the change of elastic energy this causes (thermoelastic
 * exchange, J), which the energy books move to or from heat.
 */
float physics_thermal_update_materials(PhysicsWorld *world);

/*
 * Advances the temperatures by dt, given the mechanical energy the step
 * dissipated (J).
 */
void physics_thermal_step(PhysicsWorld *world, float dt, double dissipated);

/*
 * Young's modulus at temperature T relative to ambient (expansion
 * excluded): E(T) / E(ambient). Shared with the sound model, whose
 * frequencies scale with sqrt(E).
 */
float physics_thermal_modulus_factor(const PhysicsMaterial *material, float temperature, float ambient);

/* Mean temperature of a body's nodes, K. */
float physics_thermal_body_temperature(const PhysicsWorld *world, int body);

/* Heat stored above ambient in the bodies and the air, J. */
double physics_thermal_stored_heat(const PhysicsWorld *world);

#endif
