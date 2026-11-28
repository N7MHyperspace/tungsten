#ifndef TUNGSTEN_ROOM_H
#define TUNGSTEN_ROOM_H

#include "core/math3d.h"
#include "render/mesh.h"

/*
 * The closed volume the scene lives in: an axis-aligned box with a
 * floor at y = min.y, walls and a ceiling. Everything (bodies, the
 * camera, sound) stays inside it.
 */

typedef struct
{
    Vec3 min;           /* m */
    Vec3 max;           /* m */

    Vec3 floorColor;
    Vec3 wallColor;
    Vec3 ceilingColor;

} Room;

/* 12 m x 5 m x 12 m, floor at y = 0, centred on x = z = 0. */
void room_init_default(Room *room);

/* Interior faces (normals pointing into the room), with the 1 m grid. */
void room_build_mesh(const Room *room, MeshBuilder *builder);

/* Position of the ceiling light. */
Vec3 room_light_position(const Room *room);

/* The room shrunk by `margin` on every side (to keep things inside). */
void room_inner_bounds(const Room *room, float margin, Vec3 *min, Vec3 *max);

#endif
