#include "physics.h"

#include <string.h>
#include <math.h>

#define WALL_THICKNESS 0.1f

#define PHYSICS_TIMESTEP (1.0f / 60.0f)
#define PHYSICS_SUBSTEPS 4

/*
 * Drag spring, per kilogram of the dragged body, so light and heavy
 * rectangles feel equally responsive.
 */
#define DRAG_STIFFNESS_PER_KG 125.0f
#define DRAG_DAMPING_PER_KG 25.0f
#define MAX_DRAG_ACCELERATION 780.0f

/*
 * Box2D calls the mixing callbacks without user context, so the
 * active contact table lives here.
 */
static PhysicsContactTable contactTable;

/*
 * Box2D's userMaterialId (64 bits) carries two things:
 *   low 32 bits:  contactIndex + 1 (0 = no table entry)
 *   high 32 bits: the shape's current sliding speed, mm/s
 * so the mixing callback, which has no other context, can evaluate
 * the speed-dependent friction law.
 */
#define SLIP_UNITS_PER_METER 1000.0f

static uint64_t user_material_id(int contactIndex, float slipSpeed)
{
    if (contactIndex < 0 || contactIndex >= PHYSICS_MAX_MATERIALS)
        return 0;

    float units = fminf(fmaxf(slipSpeed * SLIP_UNITS_PER_METER, 0.0f), 4.0e9f);

    return ((uint64_t)(uint32_t)units << 32) | ((uint64_t)contactIndex + 1u);
}

static int decode_index(uint64_t id)
{
    return (int)(uint32_t)(id & 0xFFFFFFFFu) - 1;
}

static float decode_slip(uint64_t id)
{
    return (float)(uint32_t)(id >> 32) / SLIP_UNITS_PER_METER;
}

static bool contact_table_index(uint64_t idA, uint64_t idB, int *index)
{
    int count = contactTable.count;
    int a = decode_index(idA);
    int b = decode_index(idB);

    if (a < 0 || b < 0 || a >= count || b >= count)
        return false;

    *index = a * count + b;

    return true;
}

static float mix_friction(
    float frictionA, uint64_t idA,
    float frictionB, uint64_t idB
)
{
    int index;

    if (contact_table_index(idA, idB, &index) && contactTable.frictionLaw != NULL)
    {
        /* The faster-sliding side tells how much the contact slips. */
        float speed = fmaxf(decode_slip(idA), decode_slip(idB));

        return contactTable.frictionLaw(
            contactTable.staticFriction[index],
            contactTable.kineticFriction[index],
            contactTable.stribeckVelocity[index],
            speed
        );
    }

    /* Box2D's default rule. */
    return sqrtf(frictionA * frictionB);
}

static float mix_restitution(
    float restitutionA, uint64_t idA,
    float restitutionB, uint64_t idB
)
{
    int index;

    if (contact_table_index(idA, idB, &index))
        return contactTable.restitution[index];

    /* Box2D's default rule. */
    return fmaxf(restitutionA, restitutionB);
}

static void physics_collect_contacts(Physics *physics);

static float clampf(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;

    return value;
}

static void physics_set_viewport(Physics *physics, int width, int height)
{
    if (width < 1) width = 1;
    if (height < 1) height = 1;

    physics->viewportWidth = width;
    physics->viewportHeight = height;
    physics->pixelsPerMeter = (float)height / PHYSICS_WORLD_HEIGHT;
    physics->worldWidth = (float)width / physics->pixelsPerMeter;
}

static b2BodyId create_static_box(
    b2WorldId world,
    const PhysicsMaterial *material,
    float x,
    float y,
    float halfWidth,
    float halfHeight
)
{
    b2BodyDef bodyDef = b2DefaultBodyDef();

    bodyDef.position = (b2Vec2){x, y};

    b2BodyId body = b2CreateBody(world, &bodyDef);

    b2ShapeDef shapeDef = b2DefaultShapeDef();

    shapeDef.material.friction = material->friction;
    shapeDef.material.restitution = material->restitution;
    shapeDef.material.userMaterialId = user_material_id(material->contactIndex, 0.0f);

    b2Polygon polygon = b2MakeBox(halfWidth, halfHeight);

    b2CreatePolygonShape(body, &shapeDef, &polygon);

    return body;
}

static void physics_destroy_boundaries(Physics *physics)
{
    for (int i = 0; i < 4; ++i)
    {
        if (B2_IS_NON_NULL(physics->boundaries[i]))
        {
            b2DestroyBody(physics->boundaries[i]);
            physics->boundaries[i] = b2_nullBodyId;
        }
    }
}

/*
 * Coordinate system:
 *
 * X: left -> right, 0 .. worldWidth
 * Y: bottom -> top, 0 .. PHYSICS_WORLD_HEIGHT
 */
static void physics_create_boundaries(Physics *physics)
{
    const PhysicsMaterial *material = &physics->boundaryMaterial;

    float worldWidth = physics->worldWidth;
    float worldHeight = PHYSICS_WORLD_HEIGHT;

    float halfWorldWidth = worldWidth * 0.5f;
    float halfWorldHeight = worldHeight * 0.5f;

    /* Floor */
    physics->boundaries[0] = create_static_box(
        physics->world,
        material,
        halfWorldWidth,
        -WALL_THICKNESS,
        halfWorldWidth + 2.0f * WALL_THICKNESS,
        WALL_THICKNESS
    );

    /* Ceiling */
    physics->boundaries[1] = create_static_box(
        physics->world,
        material,
        halfWorldWidth,
        worldHeight + WALL_THICKNESS,
        halfWorldWidth + 2.0f * WALL_THICKNESS,
        WALL_THICKNESS
    );

    /* Left wall */
    physics->boundaries[2] = create_static_box(
        physics->world,
        material,
        -WALL_THICKNESS,
        halfWorldHeight,
        WALL_THICKNESS,
        halfWorldHeight
    );

    /* Right wall */
    physics->boundaries[3] = create_static_box(
        physics->world,
        material,
        worldWidth + WALL_THICKNESS,
        halfWorldHeight,
        WALL_THICKNESS,
        halfWorldHeight
    );
}

bool physics_init(Physics *physics, int viewportWidth, int viewportHeight)
{
    if (physics == NULL)
        return false;

    memset(physics, 0, sizeof(*physics));

    physics_set_viewport(physics, viewportWidth, viewportHeight);

    /* Default walls until physics_set_boundary_material() is called. */
    physics->boundaryMaterial = (PhysicsMaterial){
        .density = 0.0f,
        .friction = 0.7f,
        .restitution = 0.2f,
        .contactIndex = -1
    };

    b2WorldDef worldDef = b2DefaultWorldDef();

    worldDef.gravity = (b2Vec2){0.0f, -9.81f};
    worldDef.hitEventThreshold = PHYSICS_HIT_SPEED_THRESHOLD;
    worldDef.frictionCallback = mix_friction;
    worldDef.restitutionCallback = mix_restitution;

    physics->world = b2CreateWorld(&worldDef);

    if (B2_IS_NULL(physics->world))
        return false;

    physics_create_boundaries(physics);

    return true;
}

void physics_destroy(Physics *physics)
{
    if (physics == NULL)
        return;

    if (B2_IS_NON_NULL(physics->world))
    {
        b2DestroyWorld(physics->world);
        physics->world = b2_nullWorldId;
    }
}

void physics_set_contact_table(
    Physics *physics,
    const PhysicsContactTable *table
)
{
    (void)physics;

    if (table == NULL)
    {
        contactTable.count = 0;
        return;
    }

    contactTable = *table;

    if (contactTable.count > PHYSICS_MAX_MATERIALS)
        contactTable.count = PHYSICS_MAX_MATERIALS;
}

void physics_set_boundary_material(
    Physics *physics,
    const PhysicsMaterial *material
)
{
    if (physics == NULL || material == NULL || B2_IS_NULL(physics->world))
        return;

    physics->boundaryMaterial = *material;

    physics_destroy_boundaries(physics);
    physics_create_boundaries(physics);
}

bool physics_resize(Physics *physics, int viewportWidth, int viewportHeight)
{
    if (physics == NULL || B2_IS_NULL(physics->world))
        return false;

    if (viewportWidth == physics->viewportWidth &&
        viewportHeight == physics->viewportHeight)
    {
        return false;
    }

    physics_set_viewport(physics, viewportWidth, viewportHeight);

    physics_destroy_boundaries(physics);
    physics_create_boundaries(physics);

    return true;
}

PhysicsBox physics_create_box(
    Physics *physics,
    b2Vec2 center,
    float width,
    float height,
    const PhysicsMaterial *material
)
{
    PhysicsBox box = {b2_nullBodyId, b2_nullShapeId};

    if (physics == NULL || material == NULL || B2_IS_NULL(physics->world))
        return box;

    b2BodyDef bodyDef = b2DefaultBodyDef();

    bodyDef.type = b2_dynamicBody;
    bodyDef.position = center;

    box.body = b2CreateBody(physics->world, &bodyDef);

    b2ShapeDef shapeDef = b2DefaultShapeDef();

    shapeDef.density = material->density;
    shapeDef.material.friction = material->friction;
    shapeDef.material.restitution = material->restitution;
    shapeDef.material.userMaterialId = user_material_id(material->contactIndex, 0.0f);

    b2Polygon polygon = b2MakeBox(width * 0.5f, height * 0.5f);

    box.shape = b2CreatePolygonShape(box.body, &shapeDef, &polygon);

    if (physics->bodyCount < PHYSICS_MAX_BODIES)
    {
        int slot = physics->bodyCount++;

        physics->bodies[slot] = box.body;
        physics->bodyShapes[slot] = box.shape;
        physics->bodyContactIndex[slot] = material->contactIndex;
    }

    /* Report impacts so the audio module can react to them. */
    b2Body_EnableHitEvents(box.body, true);

    return box;
}

void physics_destroy_box(Physics *physics, PhysicsBox box)
{
    if (physics == NULL || B2_IS_NULL(physics->world))
        return;

    if (physics->dragging && B2_ID_EQUALS(physics->dragBody, box.body))
        physics->dragging = false;

    for (int i = 0; i < physics->bodyCount; ++i)
    {
        if (B2_ID_EQUALS(physics->bodies[i], box.body))
        {
            int last = --physics->bodyCount;

            physics->bodies[i] = physics->bodies[last];
            physics->bodyShapes[i] = physics->bodyShapes[last];
            physics->bodyContactIndex[i] = physics->bodyContactIndex[last];
            break;
        }
    }

    if (b2Body_IsValid(box.body))
        b2DestroyBody(box.body);
}

void physics_keep_inside(Physics *physics, b2BodyId body, float radius)
{
    if (physics == NULL || !b2Body_IsValid(body))
        return;

    b2WorldTransform transform = b2Body_GetTransform(body);

    float maxX = fmaxf(radius, physics->worldWidth - radius);
    float maxY = fmaxf(radius, PHYSICS_WORLD_HEIGHT - radius);

    b2Vec2 position = {(float)transform.p.x, (float)transform.p.y};

    b2Vec2 clamped = {
        clampf(position.x, radius, maxX),
        clampf(position.y, radius, maxY)
    };

    if (clamped.x != position.x || clamped.y != position.y)
    {
        b2Body_SetTransform(body, clamped, transform.q);
        b2Body_SetLinearVelocity(body, (b2Vec2){0.0f, 0.0f});
    }

    /* A sleeping body would not notice that a wall moved. */
    b2Body_SetAwake(body, true);
}

float physics_get_world_width(const Physics *physics)
{
    return physics->worldWidth;
}

float physics_get_pixels_per_meter(const Physics *physics)
{
    return physics->pixelsPerMeter;
}

void physics_pixel_to_world(
    const Physics *physics,
    float pixelX,
    float pixelY,
    b2Vec2 *worldPosition
)
{
    worldPosition->x = pixelX / physics->pixelsPerMeter;
    worldPosition->y = PHYSICS_WORLD_HEIGHT - pixelY / physics->pixelsPerMeter;
}

void physics_world_to_pixel(
    const Physics *physics,
    b2Vec2 worldPosition,
    float *pixelX,
    float *pixelY
)
{
    *pixelX = worldPosition.x * physics->pixelsPerMeter;
    *pixelY = (float)physics->viewportHeight -
              worldPosition.y * physics->pixelsPerMeter;
}

bool physics_shape_contains_pixel(
    const Physics *physics,
    b2ShapeId shape,
    float pixelX,
    float pixelY
)
{
    b2Vec2 worldPosition;

    physics_pixel_to_world(physics, pixelX, pixelY, &worldPosition);

    return b2Shape_TestPoint(shape, worldPosition);
}

void physics_begin_drag(
    Physics *physics,
    b2BodyId body,
    float pixelX,
    float pixelY
)
{
    if (physics == NULL || !b2Body_IsValid(body))
        return;

    b2Vec2 worldPosition;

    physics_pixel_to_world(physics, pixelX, pixelY, &worldPosition);

    physics->dragging = true;
    physics->dragBody = body;

    /* Store the exact point grabbed in local body coordinates. */
    physics->dragLocalAnchor = b2Body_GetLocalPoint(body, worldPosition);
    physics->dragTarget = worldPosition;

    b2Body_SetAwake(body, true);
}

void physics_update_drag(Physics *physics, float pixelX, float pixelY)
{
    if (physics == NULL || !physics->dragging)
        return;

    physics_pixel_to_world(physics, pixelX, pixelY, &physics->dragTarget);
}

void physics_end_drag(Physics *physics)
{
    if (physics == NULL)
        return;

    physics->dragging = false;
    physics->dragBody = b2_nullBodyId;
}

/*
 * Spring-damper "mouse constraint": pulls the grabbed point towards
 * the cursor. Box2D 3.x has no mouse joint, and teleporting the body
 * would break the simulation.
 */
static void physics_apply_drag_force(Physics *physics)
{
    if (!physics->dragging)
        return;

    b2BodyId body = physics->dragBody;

    if (!b2Body_IsValid(body))
    {
        physics->dragging = false;
        return;
    }

    float mass = b2Body_GetMass(body);

    b2Vec2 anchor = b2Body_GetWorldPoint(body, physics->dragLocalAnchor);
    b2Vec2 anchorVelocity = b2Body_GetWorldPointVelocity(body, anchor);

    b2Vec2 displacement = {
        physics->dragTarget.x - anchor.x,
        physics->dragTarget.y - anchor.y
    };

    float stiffness = DRAG_STIFFNESS_PER_KG * mass;
    float damping = DRAG_DAMPING_PER_KG * mass;
    float maxForce = MAX_DRAG_ACCELERATION * mass;

    b2Vec2 force = {
        stiffness * displacement.x - damping * anchorVelocity.x,
        stiffness * displacement.y - damping * anchorVelocity.y
    };

    float forceLength = sqrtf(force.x * force.x + force.y * force.y);

    if (forceLength > maxForce)
    {
        float scale = maxForce / forceLength;

        force.x *= scale;
        force.y *= scale;
    }

    b2Body_ApplyForce(body, force, anchor, true);
}

void physics_step(Physics *physics, float deltaTime)
{
    if (physics == NULL)
        return;

    /* The application drives a fixed timestep. */
    (void)deltaTime;

    physics_apply_drag_force(physics);

    b2World_Step(physics->world, PHYSICS_TIMESTEP, PHYSICS_SUBSTEPS);

    /*
     * Copy this step's hit events (only dynamic bodies report hits,
     * so every hit involves at least one box).
     */
    b2ContactEvents events = b2World_GetContactEvents(physics->world);

    physics->hitCount = 0;

    for (int i = 0; i < events.hitCount; ++i)
    {
        if (physics->hitCount >= PHYSICS_MAX_HITS)
            break;

        const b2ContactHitEvent *event = &events.hitEvents[i];

        physics->hits[physics->hitCount++] = (PhysicsHit){
            .shapeA = event->shapeIdA,
            .shapeB = event->shapeIdB,
            .point = {(float)event->point.x, (float)event->point.y},
            .normal = event->normal,
            .speed = event->approachSpeed
        };
    }

    physics_collect_contacts(physics);
}

static uint64_t contact_key(b2ContactId id)
{
    return ((uint64_t)(uint32_t)id.index1 << 32) | (uint64_t)id.generation;
}

/*
 * Gathers the persistent contacts and each box's sliding speed, then
 * stores the speeds in the shapes for the friction law of the next
 * step.
 */
static void physics_collect_contacts(Physics *physics)
{
    b2ContactData data[16];

    physics->contactCount = 0;

    for (int i = 0; i < physics->bodyCount; ++i)
    {
        b2BodyId body = physics->bodies[i];

        int count = b2Body_GetContactData(body, data, 16);

        float fastestSlip = 0.0f;

        for (int c = 0; c < count; ++c)
        {
            const b2Manifold *manifold = &data[c].manifold;

            if (manifold->pointCount == 0)
                continue;

            b2BodyId bodyA = b2Shape_GetBody(data[c].shapeIdA);
            b2BodyId bodyB = b2Shape_GetBody(data[c].shapeIdB);

            /* Manifold centre and load. */
            b2Pos centerA = b2Body_GetWorldCenter(bodyA);
            b2Vec2 point = {0.0f, 0.0f};
            float impulse = 0.0f;

            for (int p = 0; p < manifold->pointCount; ++p)
            {
                point.x += (float)centerA.x + manifold->points[p].anchorA.x;
                point.y += (float)centerA.y + manifold->points[p].anchorA.y;
                impulse += manifold->points[p].normalImpulse;
            }

            point.x /= (float)manifold->pointCount;
            point.y /= (float)manifold->pointCount;

            b2Vec2 normal = manifold->normal;
            b2Vec2 tangent = {-normal.y, normal.x};

            b2Vec2 velocityA = b2Body_GetWorldPointVelocity(bodyA, point);
            b2Vec2 velocityB = b2Body_GetWorldPointVelocity(bodyB, point);

            float slip =
                (velocityA.x - velocityB.x) * tangent.x +
                (velocityA.y - velocityB.y) * tangent.y;

            fastestSlip = fmaxf(fastestSlip, fabsf(slip));

            /*
             * Report each contact once: from body A, or from this
             * body when A is not a dynamic box (a wall).
             */
            bool reportHere =
                B2_ID_EQUALS(bodyA, body) ||
                b2Body_GetType(bodyA) != b2_dynamicBody;

            if (!reportHere || physics->contactCount >= PHYSICS_MAX_CONTACTS)
                continue;

            physics->contacts[physics->contactCount++] = (PhysicsContact){
                .key = contact_key(data[c].contactId),
                .shapeA = data[c].shapeIdA,
                .shapeB = data[c].shapeIdB,
                .point = point,
                .normal = normal,
                .tangent = tangent,
                .normalForce = impulse / PHYSICS_TIMESTEP,
                .slipSpeed = slip
            };
        }

        b2Shape_SetUserMaterial(
            physics->bodyShapes[i],
            user_material_id(physics->bodyContactIndex[i], fastestSlip)
        );
    }
}

int physics_get_contacts(
    const Physics *physics,
    const PhysicsContact **contacts
)
{
    *contacts = physics->contacts;

    return physics->contactCount;
}

int physics_get_hits(const Physics *physics, const PhysicsHit **hits)
{
    *hits = physics->hits;

    return physics->hitCount;
}
