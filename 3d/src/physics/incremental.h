#ifndef TUNGSTEN_INCREMENTAL_H
#define TUNGSTEN_INCREMENTAL_H

/*
 * Shared terms of the incremental potential used by the optimization
 * based solvers (implicit midpoint and Vertex Block Descent):
 *
 *   Phi(x) = sum m/(2 h^2) |x - y|^2  - sum m g.x          inertia, gravity
 *          + sum V Psi(F(x))                               elasticity
 *          + sum k/2 gap(x)^2   (gap < 0)                  contact penalty
 *          + k_d/2 |p(x) - target|^2                       drag spring
 *
 * plus dissipative forces evaluated at the step velocity (x - x0)/h:
 * stiffness-proportional material damping, contact damping (from the
 * restitution coefficient) and smoothed Coulomb friction.
 */

#include "physics/solver.h"

typedef struct
{
    float mu[PHYSICS_MAX_BODIES];
    float lambda[PHYSICS_MAX_BODIES];
    float beta[PHYSICS_MAX_BODIES];         /* material damping, s */

} IncrementalMaterials;

/* Lame parameters (stiffness-limited) and damping of every body. */
void incremental_materials(const PhysicsWorld *world, IncrementalMaterials *materials);

/* Penalty stiffness of a contact for step h, N/m. */
float incremental_contact_stiffness(const PhysicsWorld *world, const PhysicsContact *contact, float h);

/* Damping that gives the contact's restitution coefficient, N*s/m. */
float incremental_contact_damping(const PhysicsWorld *world, const PhysicsContact *contact, float stiffness);

/* Regularization speed of the friction direction, m/s. */
#define INCREMENTAL_FRICTION_EPSILON 1.0e-4f

#endif
