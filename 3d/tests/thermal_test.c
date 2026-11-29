/*
 * Thermal model tests: conduction, the total energy balance, friction
 * heating, thermal expansion, temperature-dependent stiffness and the
 * heat gun. Uses the XPBD solver (the default).
 */

#include <stdio.h>
#include <string.h>

#include "physics/thermal.h"
#include "physics/world.h"

static int failures = 0;

#define CHECK(condition, ...)                                               \
    do {                                                                    \
        printf("%s ", (condition) ? "ok:  " : "FAIL:");                     \
        printf(__VA_ARGS__);                                                \
        printf("\n");                                                       \
        if (!(condition)) failures++;                                       \
    } while (0)

static const float DT = 1.0f / 60.0f;

static double body_heat(const PhysicsWorld *w, int b)
{
    double heat = 0.0;
    const PhysicsBody *body = &w->bodies[b];

    for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
        heat += (double)w->heatCapacity[i] * (w->temperature[i] - w->thermal.ambient);

    return heat;
}

static float body_extent_y(const PhysicsWorld *w, int b)
{
    float lo = 1e9f, hi = -1e9f;
    const PhysicsBody *body = &w->bodies[b];

    for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
    {
        lo = fminf(lo, w->position[i].y);
        hi = fmaxf(hi, w->position[i].y);
    }

    return hi - lo;
}

/* Geometric volume of a body's mesh, m^3. */
static double body_volume(const PhysicsWorld *w, int b)
{
    double volume = 0.0;
    const PhysicsBody *body = &w->bodies[b];

    for (int t = body->firstTet; t < body->firstTet + body->tetCount; ++t)
    {
        const int *v = w->tets[t];
        Vec3 a = w->position[v[0]];

        volume += vec3_dot(vec3_sub(w->position[v[1]], a),
                           vec3_cross(vec3_sub(w->position[v[2]], a), vec3_sub(w->position[v[3]], a))) / 6.0;
    }

    return volume;
}

/* 1. Hot end of an aluminum bar, no exchange with the room. */
static void test_conduction(void)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-50, -50, -50), vec3(50, 50, 50));
    w.gravity = vec3(0, 0, 0);
    w.thermal.convection = 0.0f;
    w.thermal.radiation = false;

    int b = physics_world_add_box(&w, vec3(0, 0, 0), vec3(0.4f, 0.1f, 0.1f), quat_identity(),
                                  0.05f, PHYSICS_MATERIAL_ALUMINUM, vec3(1, 1, 1));

    for (int i = 0; i < w.nodeCount; ++i)
        if (w.position[i].x < -0.15f)
            w.temperature[i] = 393.15f;

    double heat0 = body_heat(&w, b);
    float lo0, hi0;

    physics_world_temperature_range(&w, &lo0, &hi0);

    for (int s = 0; s < 60 * 30; ++s)
        physics_world_step(&w, DT);

    double heat1 = body_heat(&w, b);
    float lo1, hi1;

    physics_world_temperature_range(&w, &lo1, &hi1);

    CHECK(fabs(heat1 - heat0) < 0.01 * heat0,
          "conduction: heat in an isolated aluminum bar conserved (%.1f kJ -> %.1f kJ)",
          heat0 / 1000.0, heat1 / 1000.0);
    CHECK(hi1 - lo1 < 0.5f * (hi0 - lo0),
          "conduction: hot end spreads in 30 s: temperature range %.0f K -> %.1f K "
          "(diffusion length sqrt(a t) = 4.5 cm for a = 6.9e-5 m^2/s)", hi0 - lo0, hi1 - lo1);

    physics_world_destroy(&w);
}

/* 2. Total energy: a rubber cube dropped, bouncing and settling. */
static void test_energy_balance(PhysicsSolverKind kind)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-3, 0, -3), vec3(3, 4, 3));
    physics_world_set_solver(&w, kind);

    physics_world_add_box(&w, vec3(0, 1.2f, 0), vec3(0.4f, 0.4f, 0.4f),
                          quat_axis_angle(vec3(1, 0, 1), 0.4f), 0.1f, PHYSICS_MATERIAL_RUBBER, vec3(1, 1, 1));

    PhysicsEnergy e0;
    physics_world_energy(&w, &e0);

    double worst = 0.0;

    for (int s = 0; s < 240; ++s)
    {
        physics_world_step(&w, DT);

        PhysicsEnergy e;
        physics_world_energy(&w, &e);

        worst = fmax(worst, fabs(e.balance - e0.balance));
    }

    PhysicsEnergy e1;
    physics_world_energy(&w, &e1);

    double drop = e0.total - e1.total;

    /* Heat cannot exceed what physically disappeared (plus a small debt margin). */
    double heat = e1.heat + w.thermal.heatToWalls;

    CHECK(heat <= drop * 1.05 + 1.0,
          "[%s] heat produced %.0f J <= mechanical energy lost %.0f J (pending %.1f J)",
          physics_solver_name(kind), heat, drop, w.thermal.pending);

    CHECK(worst < 0.02 * drop,
          "[%s] energy conserved with heat: mechanical energy fell %.0f J, heat %.0f J in the bodies "
          "and air + %.0f J into the walls; balance error at most %.2f J (%.2f%%)",
          physics_solver_name(kind), drop, e1.heat, w.thermal.heatToWalls, worst, 100.0 * worst / drop);

    physics_world_destroy(&w);
}

/* 3. Steel block dragged along the concrete floor. */
static void test_friction_heating(void)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-6, 0, -6), vec3(6, 4, 6));

    int b = physics_world_add_box(&w, vec3(-2, 0.105f, 0), vec3(0.3f, 0.2f, 0.3f), quat_identity(),
                                  0.1f, PHYSICS_MATERIAL_STEEL, vec3(1, 1, 1));

    for (int s = 0; s < 30; ++s)
        physics_world_step(&w, DT);

    /* Constant horizontal pull through every node: slides at about 1 m/s. */
    float mass = w.bodies[b].mass;
    double power = 0.0;
    int samples = 0;
    float speed = 0.0f;

    for (int s = 0; s < 120; ++s)
    {
        for (int i = 0; i < w.nodeCount; ++i)
            w.velocity[i].x = 1.0f;

        physics_world_step(&w, DT);

        if (s > 30)
        {
            power += w.thermal.frictionPower;
            speed += w.velocity[0].x;
            samples++;
        }
    }

    power /= samples;
    speed /= (float)samples;

    float expected = 0.50f * mass * 9.81f * speed;   /* mu_k (steel on concrete: concrete governs) */

    CHECK(power > 0.6f * expected && power < 1.4f * expected,
          "friction heating: %.0f kg steel sliding at %.2f m/s on concrete makes %.0f W of heat "
          "(mu_k m g v = %.0f W)", mass, speed, power, expected);
    CHECK(body_heat(&w, b) > 0.0, "friction heating: the block warmed up by %.0f J (the floor took its share)",
          body_heat(&w, b));

    physics_world_destroy(&w);
}

/* 4. Uniform +100 K on an aluminum cube. */
static void test_expansion(void)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-50, -50, -50), vec3(50, 50, 50));
    w.gravity = vec3(0, 0, 0);
    w.thermal.convection = 0.0f;
    w.thermal.radiation = false;

    int b = physics_world_add_box(&w, vec3(0, 0, 0), vec3(0.3f, 0.3f, 0.3f), quat_identity(),
                                  0.1f, PHYSICS_MATERIAL_ALUMINUM, vec3(1, 1, 1));

    double v0 = body_volume(&w, b);

    for (int i = 0; i < w.nodeCount; ++i)
        w.temperature[i] += 100.0;

    /* The sudden expansion rings: average the volume over the last second. */
    double volume = 0.0;

    for (int s = 0; s < 180; ++s)
    {
        physics_world_step(&w, DT);

        if (s >= 120)
            volume += body_volume(&w, b) / 60.0;
    }

    double grown = volume / v0 - 1.0;
    double expected = pow(1.0 + 23e-6 * 100.0, 3.0) - 1.0;

    CHECK(fabs(grown - expected) < 0.1 * expected,
          "expansion: aluminum +100 K grows %.3f%% in volume (3 alpha dT = %.3f%%)",
          100.0 * grown, 100.0 * expected);

    physics_world_destroy(&w);
}

/* 5. Sag under the body's own weight, cold vs hot. */
static float settled_height(PhysicsMaterialId material, float heat)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-3, 0, -3), vec3(3, 4, 3));
    w.thermal.convection = 0.0f;
    w.thermal.radiation = false;

    int b = physics_world_add_box(&w, vec3(0, 0.255f, 0), vec3(0.5f, 0.5f, 0.5f), quat_identity(),
                                  0.1f, material, vec3(1, 1, 1));

    for (int i = 0; i < w.nodeCount; ++i)
        w.temperature[i] += (double)heat;

    for (int s = 0; s < 180; ++s)
        physics_world_step(&w, DT);

    float height = body_extent_y(&w, b);

    physics_world_destroy(&w);

    return height;
}

static void test_temperature_stiffness(void)
{
    float plasticCold = settled_height(PHYSICS_MATERIAL_PLASTIC, 0.0f);
    float plasticHot = settled_height(PHYSICS_MATERIAL_PLASTIC, 120.0f);   /* 413 K, above Tg 378 K */

    /* Thermal expansion (alpha 9e-5) alone would make it taller. */
    float plasticExpanded = plasticCold * (1.0f + 90e-6f * 120.0f);

    /* Rubbery ABS (~2 MPa): a 0.5 m cube sags ~0.3 mm under its own weight. */
    CHECK(plasticHot < plasticExpanded - 0.00015f,
          "softening: 0.5 m ABS cube under its own weight: %.4f m tall at 20 C; at 140 C (above the "
          "glass transition) %.4f m, %.2f mm below its expanded size %.4f m",
          plasticCold, plasticHot, 1000.0f * (plasticExpanded - plasticHot), plasticExpanded);

    float rubberCold = settled_height(PHYSICS_MATERIAL_RUBBER, 0.0f);
    float rubberHot = settled_height(PHYSICS_MATERIAL_RUBBER, 80.0f);

    /* Rubber also expands (alpha 2e-4), so compare against the expansion. */
    float expanded = rubberCold * (1.0f + 200e-6f * 80.0f);

    CHECK(rubberHot > expanded - 0.0005f,
          "entropic elasticity: rubber cube %.4f m at 20 C, %.4f m at 100 C (stiffer when hot, "
          "plus thermal expansion to %.4f m)", rubberCold, rubberHot, expanded);
}

/* 6. Heat gun on a rubber cube. */
static void test_heat_gun(void)
{
    PhysicsWorld w;

    physics_world_init(&w, vec3(-3, 0, -3), vec3(3, 4, 3));

    int b = physics_world_add_box(&w, vec3(0, 0.205f, 0), vec3(0.4f, 0.4f, 0.4f), quat_identity(),
                                  0.1f, PHYSICS_MATERIAL_RUBBER, vec3(1, 1, 1));

    PhysicsRayHit hit;

    physics_world_raycast(&w, vec3(0.03f, 3, 0.02f), vec3(0, -1, 0), &hit);
    physics_world_heat(&w, &hit, 10000.0f);

    PhysicsEnergy e0;
    physics_world_energy(&w, &e0);

    for (int s = 0; s < 120; ++s)
        physics_world_step(&w, DT);

    physics_world_heat_off(&w);

    PhysicsEnergy e1;
    physics_world_energy(&w, &e1);

    float lo, hi;

    physics_world_temperature_range(&w, &lo, &hi);

    /* Each surface node stands for ~0.3 kg of rubber: 20 kJ warms it ~10 K. */
    CHECK(fabs(w.thermal.heatInput - 20000.0) < 1.0 && hi > 300.0f &&
          fabs(e1.balance - e0.balance) < 0.02 * 20000.0,
          "heat gun: 10 kW for 2 s = %.0f kJ in; hottest point %.0f C; body holds %.1f kJ, "
          "walls and air the rest; balance error %.0f J",
          w.thermal.heatInput / 1000.0, hi - 273.15f, body_heat(&w, b) / 1000.0,
          fabs(e1.balance - e0.balance));

    physics_world_destroy(&w);
}

int main(void)
{
    test_conduction();

    for (int k = 0; k < PHYSICS_SOLVER_COUNT; ++k)
        test_energy_balance((PhysicsSolverKind)k);

    test_friction_heating();
    test_expansion();
    test_temperature_stiffness();
    test_heat_gun();

    printf("%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");

    return failures ? 1 : 0;
}
