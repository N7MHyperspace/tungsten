#include "scene.h"

#include "contact.h"

#include <math.h>
#include <string.h>

#define RADIANS_TO_DEGREES 57.29577951308232

ECS_COMPONENT_DECLARE(PhysicsBody);
ECS_COMPONENT_DECLARE(BoxSize);
ECS_COMPONENT_DECLARE(BoxColor);
ECS_COMPONENT_DECLARE(BoxMaterial);

#define BOUNDARY_MATERIAL MATERIAL_CONCRETE

/*
 * Thickness of every body into the screen, m. The simulation is 2D,
 * so mass = density * area * depth.
 */
#define BODY_DEPTH 0.1f

/*
 * The rectangles created at startup.
 *
 * x is a fraction of the world width (the width depends on the
 * window), y is the centre height in meters. Each rectangle has its
 * own height band so none of them overlap at startup, whatever the
 * window size.
 */
typedef struct
{
    float x;
    float y;
    float width;
    float height;
    BoxColor color;
    MaterialId material;

} RectangleDefinition;

static const RectangleDefinition RECTANGLES[] = {
    /*   x      y     width  height   color (r, g, b, a)    material                         */
    { 0.30f, 0.70f, 0.50f, 1.20f, { 42, 157, 143, 255}, MATERIAL_WOOD     }, /* teal pillar   */
    { 0.70f, 1.60f, 1.00f, 0.35f, {233, 196, 106, 255}, MATERIAL_ALUMINUM }, /* yellow slab   */
    { 0.50f, 2.40f, 0.80f, 0.80f, {230,  57,  70, 255}, MATERIAL_RUBBER   }, /* red square    */
    { 0.35f, 3.20f, 1.40f, 0.50f, { 69, 123, 157, 255}, MATERIAL_STEEL    }, /* blue plank    */
    { 0.65f, 3.90f, 0.60f, 0.60f, {244, 162,  97, 255}, MATERIAL_PLASTIC  }, /* orange square */
    { 0.45f, 4.60f, 0.30f, 0.45f, {155,  93, 229, 255}, MATERIAL_GLASS    }, /* purple block  */
};

#define RECTANGLE_COUNT (int)(sizeof(RECTANGLES) / sizeof(RECTANGLES[0]))

/*
 * Simulation properties of a material, all derived from its physical
 * properties:
 *   density      rho * depth (kg/m^2 of the 2D shape: real masses)
 *   friction     and restitution come from the per-pair contact table;
 *                the self-pair values are only Box2D's fallback.
 */
static PhysicsMaterial physics_material_from(MaterialId id)
{
    const Material *material = material_get(id);

    return (PhysicsMaterial){
        .density = material->density * BODY_DEPTH,
        .friction = (float)contact_kinetic_friction(material, material),
        .restitution = (float)contact_restitution(
            material, material, CONTACT_REFERENCE_SPEED),
        .contactIndex = (int)id
    };
}

/* The contact model's Stribeck law, in the physics' signature. */
static float friction_law(
    float staticFriction,
    float kineticFriction,
    float stribeckVelocity,
    float speed
)
{
    return (float)contact_friction_law(
        staticFriction, kineticFriction, stribeckVelocity, speed);
}

/*
 * Friction and restitution of every material pair, from the contact
 * mechanics model. Friction stays speed dependent (the physics
 * evaluates the law every step); Box2D restitution is a constant per
 * contact, so it is evaluated at a typical impact speed.
 */
static void build_contact_table(PhysicsContactTable *table)
{
    table->count = MATERIAL_COUNT;
    table->frictionLaw = friction_law;

    for (int a = 0; a < MATERIAL_COUNT; ++a)
    {
        for (int b = 0; b < MATERIAL_COUNT; ++b)
        {
            const Material *ma = material_get((MaterialId)a);
            const Material *mb = material_get((MaterialId)b);

            int index = a * MATERIAL_COUNT + b;

            table->staticFriction[index] = (float)contact_static_friction(ma, mb);
            table->kineticFriction[index] = (float)contact_kinetic_friction(ma, mb);
            table->stribeckVelocity[index] = (float)contact_stribeck_velocity(ma, mb);
            table->restitution[index] = (float)contact_restitution(
                ma, mb, CONTACT_REFERENCE_SPEED);
        }
    }
}

/* Distance from the centre to a corner: fits at any rotation. */
static float box_radius(const BoxSize *size)
{
    return 0.5f * sqrtf(size->width * size->width +
                        size->height * size->height);
}

bool scene_init(Scene *scene, Physics *physics)
{
    if (scene == NULL || physics == NULL)
        return false;

    memset(scene, 0, sizeof(*scene));

    scene->physics = physics;

    scene->world = ecs_init();

    if (scene->world == NULL)
        return false;

    ECS_COMPONENT_DEFINE(scene->world, PhysicsBody);
    ECS_COMPONENT_DEFINE(scene->world, BoxSize);
    ECS_COMPONENT_DEFINE(scene->world, BoxColor);
    ECS_COMPONENT_DEFINE(scene->world, BoxMaterial);

    _Static_assert(MATERIAL_COUNT <= PHYSICS_MAX_MATERIALS,
                   "contact table too small for the material list");

    PhysicsContactTable contactTable;

    build_contact_table(&contactTable);
    physics_set_contact_table(physics, &contactTable);

    scene->boundaryMaterial = material_get(BOUNDARY_MATERIAL);

    PhysicsMaterial boundary = physics_material_from(BOUNDARY_MATERIAL);

    physics_set_boundary_material(physics, &boundary);

    /*
     * Cached query over every rectangle. Entities are returned in
     * creation order, which is also the draw order (last = on top).
     */
    scene->rectangles = ecs_query(scene->world, {
        .terms = {
            { .id = ecs_id(PhysicsBody), .inout = EcsIn },
            { .id = ecs_id(BoxSize),     .inout = EcsIn },
            { .id = ecs_id(BoxColor),    .inout = EcsIn },
            { .id = ecs_id(BoxMaterial), .inout = EcsIn }
        },
        .cache_kind = EcsQueryCacheAuto
    });

    if (scene->rectangles == NULL)
        return false;

    float worldWidth = physics_get_world_width(physics);

    for (int i = 0; i < RECTANGLE_COUNT; ++i)
    {
        const RectangleDefinition *definition = &RECTANGLES[i];

        scene_spawn_rectangle(
            scene,
            definition->x * worldWidth,
            definition->y,
            definition->width,
            definition->height,
            definition->color,
            definition->material
        );
    }

    return true;
}

void scene_destroy(Scene *scene)
{
    if (scene == NULL)
        return;

    if (scene->rectangles != NULL)
    {
        ecs_query_fini(scene->rectangles);
        scene->rectangles = NULL;
    }

    /*
     * The Box2D bodies are destroyed together with the physics
     * world, so the entities only need to be released here.
     */
    if (scene->world != NULL)
    {
        ecs_fini(scene->world);
        scene->world = NULL;
    }
}

ecs_entity_t scene_spawn_rectangle(
    Scene *scene,
    float x,
    float y,
    float width,
    float height,
    BoxColor color,
    MaterialId materialId
)
{
    const Material *material = material_get(materialId);

    if (material == NULL)
        return 0;

    PhysicsMaterial physicsMaterial = physics_material_from(materialId);

    PhysicsBox box = physics_create_box(
        scene->physics,
        (b2Vec2){x, y},
        width,
        height,
        &physicsMaterial
    );

    if (B2_IS_NULL(box.body))
        return 0;

    BoxSize size = {width, height};

    /* Keeps a rectangle placed near an edge inside the walls. */
    physics_keep_inside(scene->physics, box.body, box_radius(&size));

    ecs_entity_t entity = ecs_new(scene->world);

    ecs_set(scene->world, entity, PhysicsBody, {box.body, box.shape});
    ecs_set(scene->world, entity, BoxSize, {width, height});
    ecs_set(scene->world, entity, BoxColor, {color.r, color.g, color.b, color.a});
    ecs_set(scene->world, entity, BoxMaterial, {material});

    return entity;
}

bool scene_begin_drag(Scene *scene, float pixelX, float pixelY)
{
    b2BodyId picked = b2_nullBodyId;

    /*
     * Visit every rectangle; the last match is the one drawn on top.
     * (The iteration is not interrupted, so no ecs_iter_fini needed.)
     */
    ecs_iter_t it = ecs_query_iter(scene->world, scene->rectangles);

    while (ecs_query_next(&it))
    {
        const PhysicsBody *bodies = ecs_field(&it, PhysicsBody, 0);

        for (int i = 0; i < it.count; ++i)
        {
            if (physics_shape_contains_pixel(
                    scene->physics, bodies[i].shape, pixelX, pixelY))
            {
                picked = bodies[i].body;
            }
        }
    }

    if (B2_IS_NULL(picked))
        return false;

    physics_begin_drag(scene->physics, picked, pixelX, pixelY);

    return true;
}

void scene_update_drag(Scene *scene, float pixelX, float pixelY)
{
    physics_update_drag(scene->physics, pixelX, pixelY);
}

void scene_end_drag(Scene *scene)
{
    physics_end_drag(scene->physics);
}

/* A shape resolved to a rectangle entity (or not found: a wall). */
typedef struct
{
    bool found;
    uint64_t key;
    b2BodyId body;
    BoxSize size;
    const Material *material;
    float mass;

} ShapeOwner;

/*
 * Resolves up to `count` pairs of shapes to rectangles with one pass
 * over the entities. owners[2 * i] is shapes[2 * i]'s owner, etc.
 */
static void resolve_shapes(
    Scene *scene,
    const b2ShapeId *shapes,
    int count,
    ShapeOwner *owners
)
{
    memset(owners, 0, sizeof(ShapeOwner) * (size_t)(count > 0 ? count : 0));

    ecs_iter_t it = ecs_query_iter(scene->world, scene->rectangles);

    while (ecs_query_next(&it))
    {
        const PhysicsBody *bodies = ecs_field(&it, PhysicsBody, 0);
        const BoxSize *sizes = ecs_field(&it, BoxSize, 1);
        const BoxMaterial *materials = ecs_field(&it, BoxMaterial, 3);

        for (int i = 0; i < it.count; ++i)
        {
            for (int s = 0; s < count; ++s)
            {
                if (!B2_ID_EQUALS(shapes[s], bodies[i].shape))
                    continue;

                owners[s] = (ShapeOwner){
                    .found = true,
                    .key = (uint64_t)it.entities[i],
                    .body = bodies[i].body,
                    .size = sizes[i],
                    .material = materials[i].material,
                    .mass = b2Body_GetMass(bodies[i].body)
                };
            }
        }
    }
}

/*
 * Area that pushes air. The bodies are slabs BODY_DEPTH thick that
 * move and vibrate in the screen plane: the large front face slides
 * sideways and radiates almost nothing; the edges (width or height x
 * depth) push the air. In-plane motion moves one pair of edges along
 * their normal, so on average (width + height) x depth radiates.
 */
static float radiating_area(const BoxSize *size)
{
    return (size->width + size->height) * BODY_DEPTH;
}

const Material *scene_get_boundary_material(const Scene *scene)
{
    return scene->boundaryMaterial;
}

int scene_describe_bodies(Scene *scene, SceneBody *bodies, int maxBodies)
{
    int count = 0;

    ecs_iter_t it = ecs_query_iter(scene->world, scene->rectangles);

    while (ecs_query_next(&it))
    {
        const PhysicsBody *physicsBodies = ecs_field(&it, PhysicsBody, 0);
        const BoxSize *sizes = ecs_field(&it, BoxSize, 1);
        const BoxMaterial *materials = ecs_field(&it, BoxMaterial, 3);

        for (int i = 0; i < it.count; ++i)
        {
            if (count >= maxBodies)
                continue;

            b2Vec2 position = b2Body_GetPosition(physicsBodies[i].body);

            bodies[count++] = (SceneBody){
                .key = (uint64_t)it.entities[i],
                .material = materials[i].material,
                .width = sizes[i].width,
                .height = sizes[i].height,
                .mass = b2Body_GetMass(physicsBodies[i].body),
                .radiatingArea = radiating_area(&sizes[i]),
                .x = (float)position.x,
                .y = (float)position.y
            };
        }
    }

    return count;
}

int scene_describe_impacts(
    Scene *scene,
    const PhysicsHit *hits,
    int hitCount,
    ImpactDescription *impacts,
    int maxImpacts
)
{
    if (hitCount > PHYSICS_MAX_HITS)
        hitCount = PHYSICS_MAX_HITS;

    b2ShapeId shapes[2 * PHYSICS_MAX_HITS];
    ShapeOwner owners[2 * PHYSICS_MAX_HITS];

    for (int h = 0; h < hitCount; ++h)
    {
        shapes[2 * h] = hits[h].shapeA;
        shapes[2 * h + 1] = hits[h].shapeB;
    }

    resolve_shapes(scene, shapes, 2 * hitCount, owners);

    int count = 0;

    for (int h = 0; h < hitCount; ++h)
    {
        for (int side = 0; side < 2; ++side)
        {
            const ShapeOwner *self = &owners[2 * h + side];
            const ShapeOwner *other = &owners[2 * h + 1 - side];

            if (!self->found || count >= maxImpacts)
                continue;

            /*
             * The normal points from A to B: the force on A points
             * along -normal, the force on B along +normal.
             */
            float sign = side == 0 ? -1.0f : 1.0f;

            b2Vec2 force = {sign * hits[h].normal.x, sign * hits[h].normal.y};

            b2Vec2 localPoint = b2Body_GetLocalPoint(self->body, hits[h].point);
            b2Vec2 localForce = b2Body_GetLocalVector(self->body, force);

            impacts[count++] = (ImpactDescription){
                .key = self->key,
                .material = self->material,
                .otherMaterial = other->found
                    ? other->material
                    : scene->boundaryMaterial,
                .width = self->size.width,
                .height = self->size.height,
                .mass = self->mass,
                .radiatingArea = radiating_area(&self->size),
                .otherMass = other->found ? other->mass : 0.0f,
                .hitX = localPoint.x,
                .hitY = localPoint.y,
                .forceX = localForce.x,
                .forceY = localForce.y,
                .speed = hits[h].speed
            };
        }
    }

    return count;
}

static ContactSide contact_side(
    const Scene *scene,
    const ShapeOwner *owner,
    const PhysicsContact *contact
)
{
    if (!owner->found)
    {
        return (ContactSide){
            .key = SOUND_GROUND_KEY,
            .material = scene->boundaryMaterial
        };
    }

    b2Vec2 point = b2Body_GetLocalPoint(owner->body, contact->point);
    b2Vec2 normal = b2Body_GetLocalVector(owner->body, contact->normal);
    b2Vec2 tangent = b2Body_GetLocalVector(owner->body, contact->tangent);

    return (ContactSide){
        .key = owner->key,
        .material = owner->material,
        .width = owner->size.width,
        .height = owner->size.height,
        .mass = owner->mass,
        .radiatingArea = radiating_area(&owner->size),
        .pointX = point.x,
        .pointY = point.y,
        .normalX = normal.x,
        .normalY = normal.y,
        .tangentX = tangent.x,
        .tangentY = tangent.y
    };
}

int scene_describe_contacts(
    Scene *scene,
    const PhysicsContact *contacts,
    int contactCount,
    ContactDescription *descriptions,
    int maxDescriptions
)
{
    if (contactCount > PHYSICS_MAX_CONTACTS)
        contactCount = PHYSICS_MAX_CONTACTS;

    b2ShapeId shapes[2 * PHYSICS_MAX_CONTACTS];
    ShapeOwner owners[2 * PHYSICS_MAX_CONTACTS];

    for (int c = 0; c < contactCount; ++c)
    {
        shapes[2 * c] = contacts[c].shapeA;
        shapes[2 * c + 1] = contacts[c].shapeB;
    }

    resolve_shapes(scene, shapes, 2 * contactCount, owners);

    int count = 0;

    for (int c = 0; c < contactCount && count < maxDescriptions; ++c)
    {
        const ShapeOwner *a = &owners[2 * c];
        const ShapeOwner *b = &owners[2 * c + 1];

        if (!a->found && !b->found)
            continue;

        descriptions[count++] = (ContactDescription){
            .key = contacts[c].key,
            .a = contact_side(scene, a, &contacts[c]),
            .b = contact_side(scene, b, &contacts[c]),
            .normalForce = contacts[c].normalForce,
            .slipSpeed = contacts[c].slipSpeed
        };
    }

    return count;
}

void scene_on_resize(Scene *scene)
{
    ecs_iter_t it = ecs_query_iter(scene->world, scene->rectangles);

    while (ecs_query_next(&it))
    {
        const PhysicsBody *bodies = ecs_field(&it, PhysicsBody, 0);
        const BoxSize *sizes = ecs_field(&it, BoxSize, 1);

        for (int i = 0; i < it.count; ++i)
        {
            physics_keep_inside(
                scene->physics,
                bodies[i].body,
                box_radius(&sizes[i])
            );
        }
    }
}

void scene_draw(Scene *scene, Renderer *renderer)
{
    float pixelsPerMeter = physics_get_pixels_per_meter(scene->physics);

    renderer_begin_frame(renderer);

    ecs_iter_t it = ecs_query_iter(scene->world, scene->rectangles);

    while (ecs_query_next(&it))
    {
        const PhysicsBody *bodies = ecs_field(&it, PhysicsBody, 0);
        const BoxSize *sizes = ecs_field(&it, BoxSize, 1);
        const BoxColor *colors = ecs_field(&it, BoxColor, 2);

        for (int i = 0; i < it.count; ++i)
        {
            b2WorldTransform transform = b2Body_GetTransform(bodies[i].body);

            float pixelX;
            float pixelY;

            physics_world_to_pixel(
                scene->physics,
                (b2Vec2){(float)transform.p.x, (float)transform.p.y},
                &pixelX,
                &pixelY
            );

            float angle = atan2f(transform.q.s, transform.q.c);

            /*
             * Box2D Y points upward, SDL screen Y points downward,
             * so the rotation direction is inverted.
             */
            renderer_draw_rectangle(
                renderer,
                pixelX,
                pixelY,
                sizes[i].width * pixelsPerMeter,
                sizes[i].height * pixelsPerMeter,
                -(double)angle * RADIANS_TO_DEGREES,
                colors[i].r,
                colors[i].g,
                colors[i].b,
                colors[i].a
            );
        }
    }

    renderer_end_frame(renderer);
}
