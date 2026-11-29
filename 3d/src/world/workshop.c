#include "world/workshop.h"

#include "physics/shape.h"

static const char *NAMES[WORKSHOP_OBJECT_COUNT] = {
    "silicone gel pad 300 x 300 x 40 mm",
    "steel rod 30 x 500 mm",
    "aluminium I-beam 80 x 46 x 600 mm",
    "copper bus bar 40 x 10 x 300 mm",
    "oak plank 400 x 100 x 20 mm",
    "rubber puck 76 x 25 mm",
    "PTFE sheet 200 x 200 x 3 mm",
    "12 V 7 Ah lead-acid battery 151 x 65 x 94 mm",
    "EPS foam block 100 mm",
};

const char *workshop_object_name(WorkshopObject object)
{
    return object >= 0 && object < WORKSHOP_OBJECT_COUNT ? NAMES[object] : "?";
}

/* Linear RGB colours. */
#define GEL      vec3(0.30f, 0.55f, 0.75f)
#define STEEL    vec3(0.45f, 0.47f, 0.50f)
#define ALUMINUM vec3(0.72f, 0.73f, 0.75f)
#define COPPER   vec3(0.75f, 0.35f, 0.15f)
#define OAK      vec3(0.55f, 0.36f, 0.17f)
#define RUBBER   vec3(0.04f, 0.04f, 0.04f)
#define PTFE     vec3(0.85f, 0.85f, 0.82f)
#define CASE     vec3(0.10f, 0.10f, 0.11f)
#define FOAM     vec3(0.92f, 0.92f, 0.90f)

static Quat around(float x, float y, float z, float degrees)
{
    return quat_axis_angle(vec3(x, y, z), degrees * 3.14159265f / 180.0f);
}

void workshop_object_shape(WorkshopObject object, Shape *s, Vec3 *color)
{
    switch (object)
    {
        case WORKSHOP_GEL_PAD:
            shape_init(s, vec3(0.03f, 0.02f, 0.03f));
            shape_box(s, vec3(0, 0, 0), vec3(0.30f, 0.04f, 0.30f), quat_identity(), PHYSICS_MATERIAL_SILICONE_GEL);
            *color = GEL;
            break;

        case WORKSHOP_STEEL_ROD:   /* along x */
            shape_init(s, vec3(0.025f, 0.005f, 0.005f));
            shape_cylinder(s, vec3(0, 0, 0), 0.015f, 0.5f, around(0, 0, 1, 90.0f), PHYSICS_MATERIAL_STEEL);
            *color = STEEL;
            break;

        case WORKSHOP_I_BEAM:      /* along z, web vertical */
            shape_init(s, vec3(46.0f / 7000.0f, 0.08f / 13.0f, 0.03f));
            shape_i_beam(s, vec3(0, 0, 0), 0.08f, 0.046f, 0.006f, 0.006f, 0.6f, quat_identity(), PHYSICS_MATERIAL_ALUMINUM);
            *color = ALUMINUM;
            break;

        case WORKSHOP_COPPER_BAR:
            shape_init(s, vec3(0.005f, 0.005f, 0.025f));
            shape_box(s, vec3(0, 0, 0), vec3(0.04f, 0.01f, 0.30f), quat_identity(), PHYSICS_MATERIAL_COPPER);
            *color = COPPER;
            break;

        case WORKSHOP_OAK_PLANK:
            shape_init(s, vec3(0.02f, 0.01f, 0.02f));
            shape_box(s, vec3(0, 0, 0), vec3(0.40f, 0.02f, 0.10f), quat_identity(), PHYSICS_MATERIAL_WOOD);
            *color = OAK;
            break;

        case WORKSHOP_RUBBER_PUCK:
            shape_init(s, vec3(0.008f, 0.00625f, 0.008f));
            shape_cylinder(s, vec3(0, 0, 0), 0.038f, 0.025f, quat_identity(), PHYSICS_MATERIAL_RUBBER);
            *color = RUBBER;
            break;

        case WORKSHOP_PTFE_SHEET:
            shape_init(s, vec3(0.02f, 0.003f, 0.02f));
            shape_box(s, vec3(0, 0, 0), vec3(0.20f, 0.003f, 0.20f), quat_identity(), PHYSICS_MATERIAL_PTFE);
            *color = PTFE;
            break;

        case WORKSHOP_BATTERY:
            /* Polypropylene case (one cell thick) around the effective cell material, lead terminals on top. */
            shape_init(s, vec3(0.151f / 15.0f, 0.01f, 0.065f / 7.0f));
            shape_box(s, vec3(0, 0, 0), vec3(0.151f, 0.094f, 0.065f), quat_identity(), PHYSICS_MATERIAL_POLYPROPYLENE);
            shape_box(s, vec3(0, 0, 0), vec3(0.151f - 2 * 0.151f / 15.0f, 0.074f, 0.065f - 2 * 0.065f / 7.0f),
                      quat_identity(), PHYSICS_MATERIAL_LEAD_ACID_CELL);
            shape_box(s, vec3(-0.055f, 0.057f, 0.0f), vec3(0.02f, 0.02f, 0.0186f), quat_identity(), PHYSICS_MATERIAL_LEAD);
            shape_box(s, vec3(0.055f, 0.057f, 0.0f), vec3(0.02f, 0.02f, 0.0186f), quat_identity(), PHYSICS_MATERIAL_LEAD);
            *color = CASE;
            break;

        default:   /* WORKSHOP_FOAM_BLOCK */
            shape_init(s, vec3(0.025f, 0.025f, 0.025f));
            shape_box(s, vec3(0, 0, 0), vec3(0.10f, 0.10f, 0.10f), quat_identity(), PHYSICS_MATERIAL_EPS_FOAM);
            *color = FOAM;
            break;
    }
}

int workshop_add_object(PhysicsWorld *world, WorkshopObject object, Vec3 position, Quat orientation)
{
    Shape s;
    Vec3 color;

    workshop_object_shape(object, &s, &color);

    return physics_world_add_shape(world, &s, position, orientation, color, PHYSICS_DYNAMICS_AUTO);
}

bool workshop_populate(PhysicsWorld *world, int body[WORKSHOP_OBJECT_COUNT])
{
    /* Starting poses: things fall onto each other (rod onto the gel pad, bar across the beam...). */
    static const struct { Vec3 position; float axis[3]; float degrees; } POSES[WORKSHOP_OBJECT_COUNT] = {
        [WORKSHOP_GEL_PAD]      = {{0.6f, 0.026f, 0.2f},   {0, 1, 0}, 0.0f},
        [WORKSHOP_STEEL_ROD]    = {{0.6f, 0.45f, 0.2f},    {0, 1, 0}, 0.0f},
        [WORKSHOP_I_BEAM]       = {{-0.6f, 0.045f, -0.3f}, {0, 1, 0}, 20.0f},
        [WORKSHOP_COPPER_BAR]   = {{-0.6f, 0.35f, -0.3f},  {0, 1, 0}, 80.0f},
        [WORKSHOP_OAK_PLANK]    = {{-0.15f, 0.25f, 0.55f}, {0, 0, 1}, 12.0f},
        [WORKSHOP_RUBBER_PUCK]  = {{0.1f, 0.6f, -0.5f},    {1, 0, 0}, 25.0f},
        [WORKSHOP_PTFE_SHEET]   = {{0.1f, 0.01f, -0.5f},   {0, 1, 0}, 0.0f},
        [WORKSHOP_BATTERY]      = {{1.2f, 0.06f, -0.4f},   {0, 1, 0}, -30.0f},
        [WORKSHOP_FOAM_BLOCK]   = {{0.0f, 0.06f, 0.55f},   {0, 1, 0}, 0.0f},
    };

    bool ok = true;

    for (int i = 0; i < WORKSHOP_OBJECT_COUNT; ++i)
    {
        Vec3 axis = vec3(POSES[i].axis[0], POSES[i].axis[1], POSES[i].axis[2]);

        body[i] = workshop_add_object(world, (WorkshopObject)i, POSES[i].position, around(axis.x, axis.y, axis.z, POSES[i].degrees));
        ok = ok && body[i] >= 0;
    }

    return ok;
}
