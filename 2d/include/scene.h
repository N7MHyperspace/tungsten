#ifndef SCENE_H
#define SCENE_H

#include <stdbool.h>
#include <flecs.h>

#include "components.h"
#include "contact_sound.h"
#include "impact_sound.h"
#include "material.h"
#include "physics.h"
#include "renderer.h"

/*
 * The scene owns the Flecs world. Every rectangle is an entity with
 * PhysicsBody, BoxSize, BoxColor and BoxMaterial components. The
 * scene connects those entities to the physics, rendering and sound
 * modules.
 */
typedef struct
{
    ecs_world_t *world;
    ecs_query_t *rectangles;

    Physics *physics;

    /* Material of the walls, floor and ceiling. */
    const Material *boundaryMaterial;

} Scene;

bool scene_init(Scene *scene, Physics *physics);
void scene_destroy(Scene *scene);

/*
 * Creates a rectangle entity. Position, width and height are in
 * meters; (x, y) is the centre, y measured from the floor.
 */
ecs_entity_t scene_spawn_rectangle(
    Scene *scene,
    float x,
    float y,
    float width,
    float height,
    BoxColor color,
    MaterialId material
);

/* Starts dragging the topmost rectangle under the pointer, if any. */
bool scene_begin_drag(Scene *scene, float pixelX, float pixelY);
void scene_update_drag(Scene *scene, float pixelX, float pixelY);
void scene_end_drag(Scene *scene);

/* A rectangle as the sound models see it. */
typedef struct
{
    uint64_t key;               /* entity id, stable, never 0       */
    const Material *material;
    float width;                /* m                                */
    float height;
    float mass;                 /* kg                               */
    float radiatingArea;             /* m^2                              */
    float x;                    /* centre in the world, m           */
    float y;

} SceneBody;

/* Material of the walls, floor and ceiling. */
const Material *scene_get_boundary_material(const Scene *scene);

/* Every rectangle. Returns the number written to `bodies`. */
int scene_describe_bodies(Scene *scene, SceneBody *bodies, int maxBodies);

/*
 * Turns the persistent contacts of the last step into contact
 * descriptions (geometry in each body's frame; walls become the
 * ground). Returns the number written to `descriptions`.
 */
int scene_describe_contacts(
    Scene *scene,
    const PhysicsContact *contacts,
    int contactCount,
    ContactDescription *descriptions,
    int maxDescriptions
);

/*
 * Turns the physics hits of the last step into one impact
 * description per rectangle involved (two for rectangle-rectangle
 * hits). Returns the number written to `impacts`.
 */
int scene_describe_impacts(
    Scene *scene,
    const PhysicsHit *hits,
    int hitCount,
    ImpactDescription *impacts,
    int maxImpacts
);

/* Call after the physics viewport changed size. */
void scene_on_resize(Scene *scene);

void scene_draw(Scene *scene, Renderer *renderer);

#endif
