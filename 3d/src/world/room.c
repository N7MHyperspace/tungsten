#include "world/room.h"

#include "world/workshop.h"

void room_init_default(Room *room)
{
    /* The workshop: 4 m x 2.7 m x 3 m (world/workshop.h). */
    room->min = vec3(WORKSHOP_MIN_X, 0.0f, WORKSHOP_MIN_Z);
    room->max = vec3(WORKSHOP_MAX_X, WORKSHOP_HEIGHT, WORKSHOP_MAX_Z);

    room->floorColor = vec3(0.34f, 0.33f, 0.31f);
    room->wallColor = vec3(0.55f, 0.55f, 0.53f);
    room->ceilingColor = vec3(0.62f, 0.62f, 0.60f);
}

/* Adds quad a-b-c-d so that its front face points along `normal`. */
static void add_facing(
    MeshBuilder *builder,
    Vec3 a, Vec3 b, Vec3 c, Vec3 d,
    Vec3 normal,
    Vec3 color
)
{
    Vec3 winding = vec3_cross(vec3_sub(b, a), vec3_sub(c, a));

    if (vec3_dot(winding, normal) >= 0.0f)
        mesh_builder_add_quad(builder, a, b, c, d, color, 1.0f);
    else
        mesh_builder_add_quad(builder, d, c, b, a, color, 1.0f);
}

void room_build_mesh(const Room *room, MeshBuilder *builder)
{
    Vec3 lo = room->min;
    Vec3 hi = room->max;

    /* Floor and ceiling */
    add_facing(builder,
               vec3(lo.x, lo.y, lo.z), vec3(hi.x, lo.y, lo.z),
               vec3(hi.x, lo.y, hi.z), vec3(lo.x, lo.y, hi.z),
               vec3(0.0f, 1.0f, 0.0f), room->floorColor);

    add_facing(builder,
               vec3(lo.x, hi.y, lo.z), vec3(hi.x, hi.y, lo.z),
               vec3(hi.x, hi.y, hi.z), vec3(lo.x, hi.y, hi.z),
               vec3(0.0f, -1.0f, 0.0f), room->ceilingColor);

    /* Walls at x = lo / hi */
    add_facing(builder,
               vec3(lo.x, lo.y, lo.z), vec3(lo.x, lo.y, hi.z),
               vec3(lo.x, hi.y, hi.z), vec3(lo.x, hi.y, lo.z),
               vec3(1.0f, 0.0f, 0.0f), room->wallColor);

    add_facing(builder,
               vec3(hi.x, lo.y, lo.z), vec3(hi.x, lo.y, hi.z),
               vec3(hi.x, hi.y, hi.z), vec3(hi.x, hi.y, lo.z),
               vec3(-1.0f, 0.0f, 0.0f), room->wallColor);

    /* Walls at z = lo / hi */
    add_facing(builder,
               vec3(lo.x, lo.y, lo.z), vec3(hi.x, lo.y, lo.z),
               vec3(hi.x, hi.y, lo.z), vec3(lo.x, hi.y, lo.z),
               vec3(0.0f, 0.0f, 1.0f), room->wallColor);

    add_facing(builder,
               vec3(lo.x, lo.y, hi.z), vec3(hi.x, lo.y, hi.z),
               vec3(hi.x, hi.y, hi.z), vec3(lo.x, hi.y, hi.z),
               vec3(0.0f, 0.0f, -1.0f), room->wallColor);
}

Vec3 room_light_position(const Room *room)
{
    return vec3(0.5f * (room->min.x + room->max.x),
                room->max.y - 0.3f,
                0.5f * (room->min.z + room->max.z));
}

void room_inner_bounds(const Room *room, float margin, Vec3 *min, Vec3 *max)
{
    *min = vec3_add(room->min, vec3(margin, margin, margin));
    *max = vec3_sub(room->max, vec3(margin, margin, margin));
}
