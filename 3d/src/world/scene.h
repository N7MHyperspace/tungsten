#ifndef TUNGSTEN_SCENE_H
#define TUNGSTEN_SCENE_H

#include <stdbool.h>

#include "core/math3d.h"
#include "physics/world.h"
#include "render/mesh.h"
#include "render/renderer.h"
#include "world/room.h"

/*
 * The simulated scene: the workshop's objects (world/workshop.h) in
 * the room. Connects the physics library to rendering and to the
 * user's drag spring.
 */

typedef struct
{
    PhysicsWorld physics;
    Room room;

    MeshBuilder builder;
    Mesh mesh;

    /* Drag: the target moves on the plane through the grabbed point
     * facing the camera. */
    bool dragging;
    Vec3 dragPlanePoint;
    Vec3 dragPlaneNormal;

    /* Last step's cost, for the HUD. */
    double stepMilliseconds;

    /* Temperature overlay instead of the material colours. */
    bool showTemperature;

    /* Energy balance at the last reset (the books should stay there). */
    double initialBalance;

    /*
     * Initial state, restored by scene_reset() (rebuilding would redo
     * the meshing and the modal analysis, about a second).
     */
    int savedNodes;
    Vec3 *savedPosition;
    Vec3 *savedVelocity;
    double *savedTemperature;
    PhysicsRigidState savedRigid[PHYSICS_MAX_BODIES];
    PhysicsThermal savedThermal;

} Scene;

bool scene_init(Scene *scene, const Room *room);
void scene_destroy(Scene *scene);

/* Puts every body back at its starting pose. */
void scene_reset(Scene *scene);

void scene_set_solver(Scene *scene, PhysicsSolverKind kind);

void scene_step(Scene *scene, float dt);

void scene_draw(Scene *scene, Renderer *renderer);

/* Grabs the surface hit by the ray; false if the ray misses. */
bool scene_grab(Scene *scene, Vec3 origin, Vec3 direction, Vec3 viewForward);

/* Moves the drag target to where the ray meets the drag plane. */
void scene_drag(Scene *scene, Vec3 origin, Vec3 direction);

void scene_release(Scene *scene);

/* Heat gun on the surface under the ray (power in W), or off. */
void scene_heat(Scene *scene, Vec3 origin, Vec3 direction, float power);
void scene_heat_off(Scene *scene);

#endif
