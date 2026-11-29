#ifndef TUNGSTEN_WORKSHOP_H
#define TUNGSTEN_WORKSHOP_H

#include "physics/world.h"

/*
 * The workshop demo scene: realistic, manufacturable objects, built only
 * through the engine API (shapes, materials, dynamics AUTO). No graphics
 * dependency, so tests build the same scene as the application.
 *
 * Room: 4 m x 2.7 m x 3 m (x, y, z), floor at y = 0.
 */

#define WORKSHOP_MIN_X -2.0f
#define WORKSHOP_MAX_X 2.0f
#define WORKSHOP_HEIGHT 2.7f
#define WORKSHOP_MIN_Z -1.5f
#define WORKSHOP_MAX_Z 1.5f

typedef enum
{
    WORKSHOP_GEL_PAD,
    WORKSHOP_STEEL_ROD,
    WORKSHOP_I_BEAM,
    WORKSHOP_COPPER_BAR,
    WORKSHOP_OAK_PLANK,
    WORKSHOP_RUBBER_PUCK,
    WORKSHOP_PTFE_SHEET,
    WORKSHOP_BATTERY,
    WORKSHOP_FOAM_BLOCK,

    WORKSHOP_OBJECT_COUNT

} WorkshopObject;

/* Adds every object; body[i] receives each object's body index. Returns false on failure. */
bool workshop_populate(PhysicsWorld *world, int body[WORKSHOP_OBJECT_COUNT]);

const char *workshop_object_name(WorkshopObject object);

#endif
