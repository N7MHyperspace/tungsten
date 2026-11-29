#ifndef TUNGSTEN_PHYSICS_SOLVER_H
#define TUNGSTEN_PHYSICS_SOLVER_H

#include "physics/world.h"

/*
 * Solver interface. A solver advances the world's state by one step;
 * it may keep caches (adjacency, colors, multipliers) built from the
 * world's topology when it is created.
 *
 * Contract for step():
 *   in:  positions, velocities, world->contacts (candidates for the
 *        step, found by the collision module), world->drag
 *   out: new positions and velocities; for each contact, `active`,
 *        `normalForce`, `slipSpeed` and `frictionPower` (the friction
 *        work actually done, for the heat) over the step
 */

typedef struct PhysicsSolver
{
    const char *name;

    void (*step)(struct PhysicsSolver *solver, PhysicsWorld *world, float dt);
    void (*destroy)(struct PhysicsSolver *solver);

} PhysicsSolver;

PhysicsSolver *physics_solver_xpbd_create(const PhysicsWorld *world);
PhysicsSolver *physics_solver_implicit_create(const PhysicsWorld *world);
PhysicsSolver *physics_solver_vbd_create(const PhysicsWorld *world);

/*
 * Rigid + modal dynamics (solver_rigid.c), for bodies whose dynamics
 * resolve to PHYSICS_DYNAMICS_RIGID. It runs before the soft solver;
 * the soft solver then sees rigid nodes as fixed obstacles.
 */
void physics_rigid_resolve(PhysicsWorld *world);
void physics_rigid_step(PhysicsWorld *world, float dt);
void physics_rigid_write_nodes(PhysicsWorld *world);
void physics_rigid_update_deflection(PhysicsWorld *world);
void physics_rigid_collect_reactions(PhysicsWorld *world, float dt);
bool physics_world_has_dynamics(const PhysicsWorld *world, PhysicsDynamics dynamics);

/* True for contacts the rigid solver handles (rigid node against a wall or a rigid body). */
bool physics_contact_rigid_owned(const PhysicsWorld *world, const PhysicsContact *contact);

/* Shared compliance of a soft-rigid contact (0 otherwise), m/N. */
float physics_contact_soft_compliance(const PhysicsWorld *world, const PhysicsContact *contact);

/* ---------------------------------------------------------------- */
/* Helpers shared by the solvers                                      */
/* ---------------------------------------------------------------- */

/*
 * Gradient vectors b_0..b_3 of a tetrahedron: F = sum_i x_i b_i^T,
 * so dPsi/dx_i = V P b_i.
 */
void physics_tet_shape_gradients(const PhysicsWorld *world, int tet, Vec3 b[4]);

/* Contact point on the other side (wall projection or triangle point). */
Vec3 physics_contact_anchor(const PhysicsWorld *world, const Vec3 *positions, const PhysicsContact *contact);

/* Signed gap minus thickness: < 0 means penetrating. */
float physics_contact_gap(const PhysicsWorld *world, const Vec3 *positions, const PhysicsContact *contact);

/* Point on the drag triangle. */
Vec3 physics_drag_point(const PhysicsWorld *world, const Vec3 *positions);

/* Element damping coefficient (stiffness-proportional, s) for a body. */
float physics_body_damping(const PhysicsWorld *world, int body);

#endif
