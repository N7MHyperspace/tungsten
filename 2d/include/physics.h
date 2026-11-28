#ifndef PHYSICS_H
#define PHYSICS_H

#include <stdbool.h>
#include <stdint.h>
#include <box2d/box2d.h>

/*
 * The world is always 5 meters high. Its width follows the aspect
 * ratio of the viewport, and the pixels-per-meter scale follows the
 * viewport height (600 px -> 120 px/m).
 */
#define PHYSICS_WORLD_HEIGHT 5.0f

/* Impacts slower than this (m/s) are not reported as hits. */
#define PHYSICS_HIT_SPEED_THRESHOLD 0.3f

/* Maximum number of hits kept per step. */
#define PHYSICS_MAX_HITS 64

/* Maximum number of persistent contacts reported per step. */
#define PHYSICS_MAX_CONTACTS 64

/* Maximum number of dynamic boxes. */
#define PHYSICS_MAX_BODIES 32

/* Most materials a contact table can describe. */
#define PHYSICS_MAX_MATERIALS 16

/* Surface and mass properties of a body, in simulation terms. */
typedef struct
{
    float density;      /* kg/m^2 (mass per area of the 2D shape)     */
    float friction;     /* used when no contact table entry applies   */
    float restitution;  /* used when no contact table entry applies   */

    /*
     * Index into the contact table set with physics_set_contact_table(),
     * or -1 to always use the values above.
     */
    int contactIndex;

} PhysicsMaterial;

/*
 * Friction law: coefficient at sliding speed `speed` (m/s) from the
 * pair's static and kinetic friction and Stribeck velocity.
 */
typedef float PhysicsFrictionLaw(
    float staticFriction,
    float kineticFriction,
    float stribeckVelocity,
    float speed
);

/*
 * Per-pair contact properties: entry [a * count + b] applies when a
 * shape with contactIndex a touches one with contactIndex b.
 *
 * Friction is speed dependent: every step, each box records how fast
 * it slides on its contacts, and the pair's friction law turns that
 * into the coefficient Box2D uses (static friction when sticking,
 * kinetic when sliding fast).
 */
typedef struct
{
    int count;

    float staticFriction[PHYSICS_MAX_MATERIALS * PHYSICS_MAX_MATERIALS];
    float kineticFriction[PHYSICS_MAX_MATERIALS * PHYSICS_MAX_MATERIALS];
    float stribeckVelocity[PHYSICS_MAX_MATERIALS * PHYSICS_MAX_MATERIALS];
    float restitution[PHYSICS_MAX_MATERIALS * PHYSICS_MAX_MATERIALS];

    PhysicsFrictionLaw *frictionLaw;

} PhysicsContactTable;

/* One impact reported by the last step. */
typedef struct
{
    b2ShapeId shapeA;
    b2ShapeId shapeB;

    b2Vec2 point;       /* world position, m            */
    b2Vec2 normal;      /* unit vector from A towards B */
    float speed;        /* approach speed, m/s          */

} PhysicsHit;

/* A persistent contact (touching shapes) after the last step. */
typedef struct
{
    uint64_t key;       /* stable while the shapes keep touching    */

    b2ShapeId shapeA;
    b2ShapeId shapeB;

    b2Vec2 point;       /* world position, m (manifold centre)      */
    b2Vec2 normal;      /* unit vector from A towards B             */
    b2Vec2 tangent;     /* unit vector, normal rotated +90 degrees  */

    float normalForce;  /* N                                        */
    float slipSpeed;    /* (velocity of A - velocity of B) . tangent */

} PhysicsContact;

typedef struct
{
    b2BodyId body;
    b2ShapeId shape;

} PhysicsBox;

typedef struct
{
    b2WorldId world;

    b2BodyId boundaries[4];
    PhysicsMaterial boundaryMaterial;

    PhysicsHit hits[PHYSICS_MAX_HITS];
    int hitCount;

    PhysicsContact contacts[PHYSICS_MAX_CONTACTS];
    int contactCount;

    /* Dynamic boxes, for contact queries and friction state. */
    b2BodyId bodies[PHYSICS_MAX_BODIES];
    b2ShapeId bodyShapes[PHYSICS_MAX_BODIES];
    int bodyContactIndex[PHYSICS_MAX_BODIES];
    int bodyCount;

    int viewportWidth;
    int viewportHeight;
    float pixelsPerMeter;
    float worldWidth;

    bool dragging;
    b2BodyId dragBody;
    b2Vec2 dragLocalAnchor;
    b2Vec2 dragTarget;

} Physics;

bool physics_init(Physics *physics, int viewportWidth, int viewportHeight);
void physics_destroy(Physics *physics);

/*
 * Installs the per-pair contact table. Box2D's mixing callbacks have
 * no user context, so the table is shared by all Physics instances
 * of the process.
 */
void physics_set_contact_table(
    Physics *physics,
    const PhysicsContactTable *table
);

/* Sets the walls' material and rebuilds them. */
void physics_set_boundary_material(
    Physics *physics,
    const PhysicsMaterial *material
);

/*
 * Rebuilds the boundaries for a new viewport size.
 * Returns true when the size actually changed.
 */
bool physics_resize(Physics *physics, int viewportWidth, int viewportHeight);

/*
 * Creates a dynamic box centred at `center` (meters).
 */
PhysicsBox physics_create_box(
    Physics *physics,
    b2Vec2 center,
    float width,
    float height,
    const PhysicsMaterial *material
);

void physics_destroy_box(Physics *physics, PhysicsBox box);

/*
 * Moves a body back inside the world if it is outside.
 * `radius` is the distance from its centre to its farthest corner.
 */
void physics_keep_inside(Physics *physics, b2BodyId body, float radius);

/*
 * Advances the simulation by one fixed step and records its hits.
 */
void physics_step(Physics *physics, float deltaTime);

/*
 * Hits recorded by the last step. The array stays valid until the
 * next step. Returns the number of hits.
 */
int physics_get_hits(const Physics *physics, const PhysicsHit **hits);

/*
 * Persistent contacts after the last step (touching shapes with at
 * least one box). Returns the number of contacts.
 */
int physics_get_contacts(
    const Physics *physics,
    const PhysicsContact **contacts
);

bool physics_shape_contains_pixel(
    const Physics *physics,
    b2ShapeId shape,
    float pixelX,
    float pixelY
);

void physics_begin_drag(
    Physics *physics,
    b2BodyId body,
    float pixelX,
    float pixelY
);

void physics_update_drag(Physics *physics, float pixelX, float pixelY);
void physics_end_drag(Physics *physics);

float physics_get_world_width(const Physics *physics);
float physics_get_pixels_per_meter(const Physics *physics);

void physics_pixel_to_world(
    const Physics *physics,
    float pixelX,
    float pixelY,
    b2Vec2 *worldPosition
);

void physics_world_to_pixel(
    const Physics *physics,
    b2Vec2 worldPosition,
    float *pixelX,
    float *pixelY
);

#endif
