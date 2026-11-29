#include "world/scene.h"

#include <SDL.h>
#include <string.h>

/* Element size of the soft-body meshes, m. */
#define CELL_SIZE 0.2f

typedef struct
{
    Vec3 center;
    Vec3 size;
    Vec3 axis;              /* initial rotation axis (unnormalized) */
    float angle;            /* rad                                    */
    PhysicsMaterialId material;
    Vec3 color;             /* linear RGB                             */

} BodyDefinition;

/* Dropped from different heights so they collide on the way down. */
static const BodyDefinition BODIES[] = {
    {{-2.0f, 1.2f, -2.5f}, {0.50f, 1.20f, 0.50f}, {0, 0, 1}, 0.15f, PHYSICS_MATERIAL_WOOD,     {0.03f, 0.35f, 0.27f}},
    {{ 1.5f, 1.6f, -2.0f}, {1.00f, 0.35f, 0.60f}, {1, 0, 0}, 0.20f, PHYSICS_MATERIAL_ALUMINUM, {0.82f, 0.55f, 0.15f}},
    {{ 0.0f, 2.2f, -3.5f}, {0.80f, 0.80f, 0.80f}, {1, 1, 0}, 0.35f, PHYSICS_MATERIAL_RUBBER,   {0.79f, 0.04f, 0.06f}},
    {{-0.5f, 0.9f, -1.0f}, {1.40f, 0.50f, 0.50f}, {0, 1, 0}, 0.30f, PHYSICS_MATERIAL_STEEL,    {0.06f, 0.20f, 0.34f}},
    {{ 2.5f, 2.8f, -3.5f}, {0.60f, 0.60f, 0.60f}, {1, 0, 1}, 0.50f, PHYSICS_MATERIAL_PLASTIC,  {0.91f, 0.36f, 0.12f}},
    {{ 0.0f, 3.4f, -1.2f}, {0.30f, 0.45f, 0.30f}, {0, 0, 1}, 0.60f, PHYSICS_MATERIAL_GLASS,    {0.33f, 0.11f, 0.78f}},
};

#define BODY_COUNT (int)(sizeof(BODIES) / sizeof(BODIES[0]))

static void remember_balance(Scene *scene)
{
    PhysicsEnergy energy;

    physics_world_energy(&scene->physics, &energy);
    scene->initialBalance = energy.balance;
}

static void populate(Scene *scene)
{
    physics_world_clear(&scene->physics);

    for (int i = 0; i < BODY_COUNT; ++i)
    {
        const BodyDefinition *d = &BODIES[i];

        physics_world_add_box(&scene->physics, d->center, d->size,
                              quat_axis_angle(d->axis, d->angle), CELL_SIZE,
                              d->material, d->color);
    }

    remember_balance(scene);
}

bool scene_init(Scene *scene, const Room *room)
{
    memset(scene, 0, sizeof(*scene));

    scene->room = *room;

    if (!physics_world_init(&scene->physics, room->min, room->max))
        return false;

    mesh_builder_init(&scene->builder);

    populate(scene);

    return true;
}

void scene_destroy(Scene *scene)
{
    mesh_destroy(&scene->mesh);
    mesh_builder_free(&scene->builder);
    physics_world_destroy(&scene->physics);
}

void scene_reset(Scene *scene)
{
    scene_release(scene);
    populate(scene);
}

void scene_set_solver(Scene *scene, PhysicsSolverKind kind)
{
    /*
     * Interactive profile. The library defaults favour accuracy (the
     * energy-momentum solver converges as far as single precision
     * allows); in the browser that costs seconds per step on this
     * scene, so the app trades some accuracy for ~55 ms per step.
     */
    PhysicsSettings *settings = &scene->physics.settings;
    PhysicsSettings defaults = physics_default_settings();

    settings->newtonIterations = kind == PHYSICS_SOLVER_IMPLICIT ? 6 : defaults.newtonIterations;
    settings->cgIterations = kind == PHYSICS_SOLVER_IMPLICIT ? 30 : defaults.cgIterations;
    settings->maxStepSplits = kind == PHYSICS_SOLVER_IMPLICIT ? 0 : defaults.maxStepSplits;

    physics_world_set_solver(&scene->physics, kind);
}

void scene_step(Scene *scene, float dt)
{
    Uint64 start = SDL_GetPerformanceCounter();

    physics_world_step(&scene->physics, dt);

    scene->stepMilliseconds = 1000.0 * (double)(SDL_GetPerformanceCounter() - start) /
                              (double)SDL_GetPerformanceFrequency();
}

/*
 * Temperature colour map (linear RGB) for a temperature rise in K:
 * ambient dark blue, then red, orange, yellow, white at +300 K;
 * below ambient towards cyan.
 */
static Vec3 heat_color(float rise)
{
    static const Vec3 STOPS[5] = {
        {0.05f, 0.07f, 0.20f},
        {0.70f, 0.03f, 0.02f},
        {1.00f, 0.30f, 0.02f},
        {1.00f, 0.80f, 0.10f},
        {1.00f, 1.00f, 0.85f}
    };

    if (rise < 0.0f)
    {
        float u = tg_clampf(-rise / 50.0f, 0.0f, 1.0f);

        return vec3_add(vec3_scale(STOPS[0], 1.0f - u), vec3_scale(vec3(0.1f, 0.6f, 0.9f), u));
    }

    float u = tg_clampf(rise / 300.0f, 0.0f, 1.0f) * 4.0f;
    int i = (int)u;

    if (i >= 4)
        return STOPS[4];

    float f = u - (float)i;

    return vec3_add(vec3_scale(STOPS[i], 1.0f - f), vec3_scale(STOPS[i + 1], f));
}

void scene_draw(Scene *scene, Renderer *renderer)
{
    const PhysicsWorld *w = &scene->physics;

    MeshBuilder *builder = &scene->builder;

    mesh_builder_clear(builder);

    for (int f = 0; f < w->triangleCount; ++f)
    {
        const int *t = w->triangles[f];

        if (scene->showTemperature)
        {
            float ambient = w->thermal.ambient;

            mesh_builder_add_triangle_colors(builder,
                w->position[t[0]], w->position[t[1]], w->position[t[2]],
                heat_color((float)w->temperature[t[0]] - ambient),
                heat_color((float)w->temperature[t[1]] - ambient),
                heat_color((float)w->temperature[t[2]] - ambient));
        }
        else
        {
            mesh_builder_add_triangle(builder, w->position[t[0]], w->position[t[1]], w->position[t[2]],
                                      w->bodies[w->triangleBody[f]].color, 0.0f);
        }
    }

    if (w->heater.active && w->heater.triangle < w->triangleCount)
    {
        const int *t = w->triangles[w->heater.triangle];
        const float *b = w->heater.bary;

        Vec3 spot = vec3_add(vec3_add(vec3_scale(w->position[t[0]], b[0]),
                                      vec3_scale(w->position[t[1]], b[1])),
                             vec3_scale(w->position[t[2]], b[2]));

        mesh_builder_add_box(builder, spot, vec3(0.03f, 0.03f, 0.03f), vec3(1.0f, 0.35f, 0.05f));
    }

    /* Drag spring: markers at the grabbed point and at the target. */
    if (w->drag.active)
    {
        Vec3 half = vec3(0.025f, 0.025f, 0.025f);

        mesh_builder_add_box(builder, physics_world_drag_point(w), half, vec3(1.0f, 1.0f, 1.0f));
        mesh_builder_add_box(builder, w->drag.target, half, vec3(1.0f, 0.85f, 0.2f));
    }

    mesh_upload(&scene->mesh, builder);
    renderer_draw(renderer, &scene->mesh);
}

bool scene_grab(Scene *scene, Vec3 origin, Vec3 direction, Vec3 viewForward)
{
    PhysicsRayHit hit;

    if (!physics_world_raycast(&scene->physics, origin, direction, &hit))
        return false;

    physics_world_drag_begin(&scene->physics, &hit);

    scene->dragging = true;
    scene->dragPlanePoint = hit.point;
    scene->dragPlaneNormal = viewForward;

    return true;
}

void scene_drag(Scene *scene, Vec3 origin, Vec3 direction)
{
    if (!scene->dragging)
        return;

    float facing = vec3_dot(direction, scene->dragPlaneNormal);

    if (fabsf(facing) < 1.0e-4f)
        return;

    float distance = vec3_dot(vec3_sub(scene->dragPlanePoint, origin), scene->dragPlaneNormal) / facing;

    if (distance <= 0.0f)
        return;

    Vec3 target = vec3_madd(origin, direction, distance);

    /* Keep the target inside the room. */
    Vec3 lo;
    Vec3 hi;

    room_inner_bounds(&scene->room, 0.05f, &lo, &hi);

    physics_world_drag_move(&scene->physics, vec3_clamp(target, lo, hi));
}

void scene_heat(Scene *scene, Vec3 origin, Vec3 direction, float power)
{
    PhysicsRayHit hit;

    if (physics_world_raycast(&scene->physics, origin, direction, &hit))
        physics_world_heat(&scene->physics, &hit, power);
    else
        physics_world_heat_off(&scene->physics);
}

void scene_heat_off(Scene *scene)
{
    physics_world_heat_off(&scene->physics);
}

void scene_release(Scene *scene)
{
    scene->dragging = false;
    physics_world_drag_end(&scene->physics);
}
