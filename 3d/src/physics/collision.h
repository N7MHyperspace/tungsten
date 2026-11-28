#ifndef TUNGSTEN_COLLISION_H
#define TUNGSTEN_COLLISION_H

#include "physics/world.h"

/*
 * Contact candidates for the next step, shared by all solvers:
 *   - every node near a room wall (6 planes),
 *   - every surface node near another body's surface triangle
 *     (spatial hash over the room, one closest triangle per node).
 * The search radius covers the thickness plus the distance the node
 * can travel during the step, so fast bodies do not tunnel.
 */
void physics_collision_detect(PhysicsWorld *world, float dt);

/* Releases the collision module's buffers. */
void physics_collision_shutdown(void);

#endif
