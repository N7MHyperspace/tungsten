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

bool workshop_populate(PhysicsWorld *world, int body[WORKSHOP_OBJECT_COUNT])
{
    Shape s;

    /* Gel pad on the floor: the soft body of the scene (FEM). */
    shape_init(&s, vec3(0.03f, 0.02f, 0.03f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.30f, 0.04f, 0.30f), quat_identity(), PHYSICS_MATERIAL_SILICONE_GEL);
    body[WORKSHOP_GEL_PAD] = physics_world_add_shape(world, &s, vec3(0.6f, 0.026f, 0.2f), quat_identity(), GEL,
                                                     PHYSICS_DYNAMICS_AUTO);

    /* Steel rod falling onto the gel pad, lying along x. */
    shape_init(&s, vec3(0.005f, 0.025f, 0.005f));
    shape_cylinder(&s, vec3(0, 0, 0), 0.015f, 0.5f, quat_identity(), PHYSICS_MATERIAL_STEEL);
    body[WORKSHOP_STEEL_ROD] = physics_world_add_shape(world, &s, vec3(0.6f, 0.45f, 0.2f), around(0, 0, 1, 90.0f),
                                                       STEEL, PHYSICS_DYNAMICS_AUTO);

    /* Aluminium I-beam lying on the floor, web vertical. */
    shape_init(&s, vec3(46.0f / 7000.0f, 0.08f / 13.0f, 0.03f));
    shape_i_beam(&s, vec3(0, 0, 0), 0.08f, 0.046f, 0.006f, 0.006f, 0.6f, quat_identity(), PHYSICS_MATERIAL_ALUMINUM);
    body[WORKSHOP_I_BEAM] = physics_world_add_shape(world, &s, vec3(-0.6f, 0.045f, -0.3f), around(0, 1, 0, 20.0f),
                                                    ALUMINUM, PHYSICS_DYNAMICS_AUTO);

    /* Copper bus bar dropped across the I-beam. */
    shape_init(&s, vec3(0.005f, 0.005f, 0.025f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.04f, 0.01f, 0.30f), quat_identity(), PHYSICS_MATERIAL_COPPER);
    body[WORKSHOP_COPPER_BAR] = physics_world_add_shape(world, &s, vec3(-0.6f, 0.35f, -0.3f), around(0, 1, 0, 80.0f),
                                                        COPPER, PHYSICS_DYNAMICS_AUTO);

    /* Oak plank leaning on the foam block. */
    shape_init(&s, vec3(0.02f, 0.01f, 0.02f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.40f, 0.02f, 0.10f), quat_identity(), PHYSICS_MATERIAL_WOOD);
    body[WORKSHOP_OAK_PLANK] = physics_world_add_shape(world, &s, vec3(-0.15f, 0.25f, 0.55f), around(0, 0, 1, 12.0f),
                                                       OAK, PHYSICS_DYNAMICS_AUTO);

    /* Rubber puck (ice-hockey size) dropped flat. */
    shape_init(&s, vec3(0.008f, 0.00625f, 0.008f));
    shape_cylinder(&s, vec3(0, 0, 0), 0.038f, 0.025f, quat_identity(), PHYSICS_MATERIAL_RUBBER);
    body[WORKSHOP_RUBBER_PUCK] = physics_world_add_shape(world, &s, vec3(0.1f, 0.6f, -0.5f), around(1, 0, 0, 25.0f),
                                                         RUBBER, PHYSICS_DYNAMICS_AUTO);

    /* PTFE sheet lying on the floor. */
    shape_init(&s, vec3(0.02f, 0.003f, 0.02f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.20f, 0.003f, 0.20f), quat_identity(), PHYSICS_MATERIAL_PTFE);
    body[WORKSHOP_PTFE_SHEET] = physics_world_add_shape(world, &s, vec3(0.1f, 0.01f, -0.5f), quat_identity(), PTFE,
                                                        PHYSICS_DYNAMICS_AUTO);

    /*
     * Battery: polypropylene case (one cell thick) around the effective
     * cell material, two lead terminal bumps on top.
     */
    shape_init(&s, vec3(0.151f / 15.0f, 0.01f, 0.065f / 7.0f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.151f, 0.094f, 0.065f), quat_identity(), PHYSICS_MATERIAL_POLYPROPYLENE);
    shape_box(&s, vec3(0, 0, 0), vec3(0.151f - 2 * 0.151f / 15.0f, 0.074f, 0.065f - 2 * 0.065f / 7.0f),
              quat_identity(), PHYSICS_MATERIAL_LEAD_ACID_CELL);
    shape_box(&s, vec3(-0.055f, 0.057f, 0.0f), vec3(0.02f, 0.02f, 0.0186f), quat_identity(), PHYSICS_MATERIAL_LEAD);
    shape_box(&s, vec3(0.055f, 0.057f, 0.0f), vec3(0.02f, 0.02f, 0.0186f), quat_identity(), PHYSICS_MATERIAL_LEAD);
    body[WORKSHOP_BATTERY] = physics_world_add_shape(world, &s, vec3(1.2f, 0.06f, -0.4f), around(0, 1, 0, -30.0f), CASE,
                                                     PHYSICS_DYNAMICS_AUTO);

    /* EPS foam block (30 g) under the plank's end. */
    shape_init(&s, vec3(0.025f, 0.025f, 0.025f));
    shape_box(&s, vec3(0, 0, 0), vec3(0.10f, 0.10f, 0.10f), quat_identity(), PHYSICS_MATERIAL_EPS_FOAM);
    body[WORKSHOP_FOAM_BLOCK] = physics_world_add_shape(world, &s, vec3(0.0f, 0.06f, 0.55f), quat_identity(), FOAM,
                                                        PHYSICS_DYNAMICS_AUTO);

    for (int i = 0; i < WORKSHOP_OBJECT_COUNT; ++i)
        if (body[i] < 0)
            return false;

    return true;
}
