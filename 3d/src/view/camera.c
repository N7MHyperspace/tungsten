#include "view/camera.h"

#define MAX_PITCH (89.0f * TG_PI / 180.0f)

void camera_init(Camera *camera, Vec3 position, float yaw, float pitch)
{
    camera->position = position;
    camera->yaw = yaw;
    camera->pitch = tg_clampf(pitch, -MAX_PITCH, MAX_PITCH);

    camera->fieldOfView = tg_radians(70.0f);
    camera->nearPlane = 0.05f;
    camera->farPlane = 100.0f;

    camera->moveSpeed = 3.0f;
    camera->lookSensitivity = tg_radians(0.15f);
    camera->radius = 0.25f;
}

Vec3 camera_forward(const Camera *camera)
{
    float cp = cosf(camera->pitch);

    return vec3(sinf(camera->yaw) * cp, sinf(camera->pitch), -cosf(camera->yaw) * cp);
}

Vec3 camera_right(const Camera *camera)
{
    return vec3(cosf(camera->yaw), 0.0f, sinf(camera->yaw));
}

Vec3 camera_up(const Camera *camera)
{
    return vec3_cross(camera_right(camera), camera_forward(camera));
}

void camera_look(Camera *camera, float deltaX, float deltaY)
{
    camera->yaw += deltaX * camera->lookSensitivity;
    camera->pitch = tg_clampf(camera->pitch - deltaY * camera->lookSensitivity,
                              -MAX_PITCH, MAX_PITCH);

    /* Keep yaw in (-pi, pi] to avoid precision loss over time. */
    if (camera->yaw > TG_PI) camera->yaw -= 2.0f * TG_PI;
    if (camera->yaw <= -TG_PI) camera->yaw += 2.0f * TG_PI;
}

void camera_move(
    Camera *camera,
    Vec3 direction,
    float deltaTime,
    Vec3 boundsMin,
    Vec3 boundsMax
)
{
    /* Tangent to the ground: forward is the view direction flattened. */
    Vec3 forward = vec3(sinf(camera->yaw), 0.0f, -cosf(camera->yaw));
    Vec3 right = camera_right(camera);
    Vec3 up = vec3(0.0f, 1.0f, 0.0f);

    Vec3 motion = vec3_add(vec3_add(vec3_scale(right, direction.x),
                                    vec3_scale(up, direction.y)),
                           vec3_scale(forward, direction.z));

    /* Diagonal movement is not faster. */
    float length = vec3_length(motion);

    if (length > 1.0f)
        motion = vec3_scale(motion, 1.0f / length);

    Vec3 position = vec3_madd(camera->position, motion, camera->moveSpeed * deltaTime);

    Vec3 margin = vec3(camera->radius, camera->radius, camera->radius);

    camera->position = vec3_clamp(position,
                                  vec3_add(boundsMin, margin),
                                  vec3_sub(boundsMax, margin));
}

Mat4 camera_view_projection(const Camera *camera, float aspect)
{
    Vec3 forward = camera_forward(camera);
    Vec3 right = vec3_normalize(vec3_cross(forward, vec3(0.0f, 1.0f, 0.0f)));
    Vec3 up = vec3_cross(right, forward);

    Mat4 view = mat4_view(camera->position, right, up, forward);
    Mat4 projection = mat4_perspective(camera->fieldOfView, aspect,
                                       camera->nearPlane, camera->farPlane);

    return mat4_mul(projection, view);
}

void camera_ray(
    const Camera *camera,
    float aspect,
    float screenX,
    float screenY,
    Vec3 *origin,
    Vec3 *direction
)
{
    Vec3 forward = camera_forward(camera);
    Vec3 right = vec3_normalize(vec3_cross(forward, vec3(0.0f, 1.0f, 0.0f)));
    Vec3 up = vec3_cross(right, forward);

    float tanHalf = tanf(camera->fieldOfView * 0.5f);

    *origin = camera->position;
    *direction = vec3_normalize(vec3_add(forward,
        vec3_add(vec3_scale(right, screenX * tanHalf * aspect),
                 vec3_scale(up, screenY * tanHalf))));
}
