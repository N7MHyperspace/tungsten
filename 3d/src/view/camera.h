#ifndef TUNGSTEN_CAMERA_H
#define TUNGSTEN_CAMERA_H

#include "core/math3d.h"

/*
 * First-person camera: position plus yaw (around y) and pitch.
 * yaw = 0 looks towards -z; positive yaw turns right.
 * Movement is tangent to the ground (pitch does not make you fly);
 * up and down are separate.
 */

typedef struct
{
    Vec3 position;          /* m                              */
    float yaw;              /* rad                            */
    float pitch;            /* rad, limited to +-89 degrees   */

    float fieldOfView;      /* vertical, rad                  */
    float nearPlane;        /* m                              */
    float farPlane;         /* m                              */

    float moveSpeed;        /* m/s                            */
    float lookSensitivity;  /* rad per mouse pixel            */
    float radius;           /* distance kept from the walls   */

} Camera;

void camera_init(Camera *camera, Vec3 position, float yaw, float pitch);

Vec3 camera_forward(const Camera *camera);  /* view direction          */
Vec3 camera_right(const Camera *camera);    /* horizontal              */
Vec3 camera_up(const Camera *camera);

/* Turns by a mouse movement in pixels. */
void camera_look(Camera *camera, float deltaX, float deltaY);

/*
 * Moves by `direction` (x = right, y = up, z = forward, each -1..1)
 * for `deltaTime` seconds, staying inside [boundsMin, boundsMax]
 * shrunk by the camera radius.
 */
void camera_move(
    Camera *camera,
    Vec3 direction,
    float deltaTime,
    Vec3 boundsMin,
    Vec3 boundsMax
);

Mat4 camera_view_projection(const Camera *camera, float aspect);

/* World-space ray through a point of the screen (x, y in -1..1, y up). */
void camera_ray(
    const Camera *camera,
    float aspect,
    float screenX,
    float screenY,
    Vec3 *origin,
    Vec3 *direction
);

#endif
