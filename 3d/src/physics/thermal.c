#include "physics/thermal.h"

#include <stdlib.h>
#include <string.h>

#include "physics/contact_model.h"
#include "physics/neohookean.h"
#include "physics/solver.h"

#define STEFAN_BOLTZMANN 5.670374e-8f   /* W/(m^2 K^4) */

/* Contact radius of curvature (edges, asperities), m: as for contacts. */
#define CONTACT_RADIUS 0.005f

/* Limits on the temperature factor of the modulus. */
#define MIN_MODULUS_FACTOR 1.0e-4f
#define MAX_MODULUS_FACTOR 3.0f

static float tet_temperature(const PhysicsWorld *world, int t)
{
    const int *v = world->tets[t];

    return (float)(0.25 * (world->temperature[v[0]] + world->temperature[v[1]] +
                           world->temperature[v[2]] + world->temperature[v[3]]));
}

void physics_thermal_add_body(PhysicsWorld *world, int body)
{
    const PhysicsBody *b = &world->bodies[body];

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        world->temperature[i] = world->thermal.ambient;
        world->heatCapacity[i] = 0.0f;
    }

    /* Lumped heat capacity: a quarter of each element's m c_p (its own material). */
    for (int t = b->firstTet; t < b->firstTet + b->tetCount; ++t)
    {
        const PhysicsMaterial *material = physics_material_get((PhysicsMaterialId)world->tetMaterial[t]);
        float quarter = 0.25f * material->density * world->restVolumeReference[t] * material->specificHeat;

        for (int k = 0; k < 4; ++k)
            world->heatCapacity[world->tets[t][k]] += quarter;
    }
}

/* Young's modulus factor at temperature T (relative to ambient). */
float physics_thermal_modulus_factor(const PhysicsMaterial *m, float temperature, float ambient)
{
    float factor = 1.0f + m->modulusTemperatureCoefficient * (temperature - ambient);

    if (m->softeningTemperature > 0.0f)
    {
        /*
         * Glass transition: a smooth step down to the rubbery plateau,
         * about 0.1% of the glassy modulus (ABS: ~2 GPa to ~2 MPa).
         */
        float x = (temperature - m->softeningTemperature) / m->softeningWidth;
        float step = 1.0f / (1.0f + expf(-x));

        factor *= 1.0f - 0.999f * step;
    }

    return fminf(fmaxf(factor, MIN_MODULUS_FACTOR), MAX_MODULUS_FACTOR);
}

static float elastic_energy(const PhysicsWorld *world)
{
    float energy = 0.0f;

    for (int t = 0; t < world->tetCount; ++t)
    {
        /* Rigid bodies: their elastic energy is modal (float noise at true E is not strain). */
        if (world->bodies[world->tetBody[t]].dynamics == PHYSICS_DYNAMICS_RIGID)
            continue;
        Mat3 F = physics_world_deformation(world, world->position, t);

        energy += world->restVolume[t] * neohookean_energy(F, world->tetMu[t], world->tetLambda[t]);
    }

    return energy;
}

float physics_thermal_update_materials(PhysicsWorld *world)
{
    float before = elastic_energy(world);

    bool xpbd = world->solverKind == PHYSICS_SOLVER_XPBD;
    bool limited = true;
    float ambient = world->thermal.ambient;

    float substep = world->settings.nominalStep /
                    (float)(world->settings.xpbdSubsteps > 0 ? world->settings.xpbdSubsteps : 1);

    for (int b = 0; b < world->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];

        /*
         * Rigid bodies keep their true stiffness: no solver integrates
         * their elements; the elastic energy the books read from them is
         * the real one (tiny, from the modal deflection).
         */
        bool rigid = body->dynamics == PHYSICS_DYNAMICS_RIGID;

        float baseBeta = rigid ? 0.0f : physics_body_damping(world, b);

        /* Element size, for XPBD's resolvable stiffness. */
        double volume = 0.0;

        for (int t = body->firstTet; t < body->firstTet + body->tetCount; ++t)
            volume += world->restVolumeReference[t];

        float size = cbrtf(6.0f * (float)(volume / (body->tetCount > 0 ? body->tetCount : 1)));
        float reach = world->settings.xpbdResolution * size / substep;

        for (int t = body->firstTet; t < body->firstTet + body->tetCount; ++t)
        {
            PhysicsMaterialId id = (PhysicsMaterialId)world->tetMaterial[t];
            const PhysicsMaterial *material = physics_material_get(id);

            float limitedModulus = rigid ? material->youngModulus : physics_world_young_modulus(world, id, !xpbd);

            /* XPBD: resolvable stiffness, E <= rho (resolution L / h)^2. */
            if (xpbd && !rigid)
                limitedModulus = fminf(limitedModulus, material->density * reach * reach);

            float poisson = material->poissonRatio;

            if (limited && !rigid && world->settings.poissonLimit > 0.0f)
                poisson = fminf(poisson, world->settings.poissonLimit);

            float temperature = world->thermal.enabled ? tet_temperature(world, t) : ambient;

            /*
             * Rigid bodies' elements are independent of the solver: only
             * a temperature change (> 1 mK) needs an update.
             */
            if (rigid && fabsf(temperature - world->tetTemperatureUsed[t]) < 1.0e-3f)
                continue;

            world->tetTemperatureUsed[t] = temperature;

            float delta = temperature - ambient;

            /* Thermal expansion: the rest shape scales by (1 + alpha dT). */
            float scale = 1.0f + material->thermalExpansion * delta;

            world->restInverse[t] = mat3_scale(world->restInverseReference[t], 1.0f / scale);
            world->restVolume[t] = world->restVolumeReference[t] * scale * scale * scale;

            /* Temperature-dependent modulus and damping. */
            float e = limitedModulus * physics_thermal_modulus_factor(material, temperature, ambient);

            world->tetMu[t] = e / (2.0f * (1.0f + poisson));
            world->tetLambda[t] = e * poisson / ((1.0f + poisson) * (1.0f - 2.0f * poisson));

            float dampingFactor = fmaxf(1.0f + material->dampingTemperatureCoefficient * delta, 0.1f);

            world->tetBeta[t] = baseBeta * dampingFactor;
        }
    }

    return elastic_energy(world) - before;
}

/* ---------------------------------------------------------------- */
/* Heat sources                                                       */
/* ---------------------------------------------------------------- */

static void deposit(PhysicsWorld *world, int node, double energy, double *walls)
{
    if (node < 0)
    {
        *walls += energy;
        return;
    }

    world->temperature[node] += energy / world->heatCapacity[node];
}

/* Deposits on a contact's anchor side (triangle nodes or the wall). */
static void deposit_anchor(PhysicsWorld *world, const PhysicsContact *c, double energy, double *walls)
{
    if (c->kind == PHYSICS_CONTACT_PLANE)
    {
        *walls += energy;
        return;
    }

    const int *t = world->triangles[c->triangle];

    for (int k = 0; k < 3; ++k)
        deposit(world, t[k], energy * c->bary[k], walls);
}

static const PhysicsMaterial *anchor_material(const PhysicsWorld *world, const PhysicsContact *c)
{
    PhysicsMaterialId id = c->kind == PHYSICS_CONTACT_PLANE
        ? world->boundaryMaterial
        : (PhysicsMaterialId)world->triangleMaterial[c->triangle];

    return physics_material_get(id);
}

static float effusivity(const PhysicsMaterial *m)
{
    return sqrtf(m->thermalConductivity * m->density * m->specificHeat);
}

/* Friction work rate the solver actually did at a contact, W. */
static float friction_power(const PhysicsContact *c)
{
    return c->active ? c->frictionPower : 0.0f;
}

/* Damping power of an element at the current velocities, W. */
static float damping_power(const PhysicsWorld *world, int t)
{
    float beta = world->tetBeta[t];

    if (beta <= 0.0f)
        return 0.0f;

    const int *v = world->tets[t];

    Vec3 b[4];

    physics_tet_shape_gradients(world, t, b);

    Mat3 rate = mat3_zero();

    for (int k = 0; k < 4; ++k)
        rate = mat3_add(rate, mat3_outer(world->velocity[v[k]], b[k]));

    Mat3 F = physics_world_deformation(world, world->position, t);
    Mat3 deformation = neohookean_deformation_rate(F, rate);
    Mat3 stress = neohookean_stress_differential(F, deformation, world->tetMu[t], world->tetLambda[t]);

    return fmaxf(beta * world->restVolume[t] * mat3_ddot(stress, deformation), 0.0f);
}

/* Impact losses at a contact go mostly into the more compliant side. */
static void deposit_impact(PhysicsWorld *world, const PhysicsContact *c, double energy, double *walls)
{
    const PhysicsMaterial *self = physics_material_get((PhysicsMaterialId)world->nodeMaterial[c->node]);
    double share = contact_energy_share(self, anchor_material(world, c));

    deposit(world, c->node, energy * share, walls);
    deposit_anchor(world, c, energy * (1.0 - share), walls);
}

/* Friction heat at a contact, shared by effusivity (Blok's partition). */
static void deposit_friction(PhysicsWorld *world, const PhysicsContact *c, double energy, double *walls)
{
    const PhysicsMaterial *self = physics_material_get((PhysicsMaterialId)world->nodeMaterial[c->node]);
    float es = effusivity(self);
    float ea = effusivity(anchor_material(world, c));
    double share = es / (es + ea);

    deposit(world, c->node, energy * share, walls);
    deposit_anchor(world, c, energy * (1.0 - share), walls);
}

static void add_heat_sources(PhysicsWorld *world, float dt, double dissipated, double *walls)
{
    PhysicsThermal *th = &world->thermal;

    /*
     * How much heat: exactly the mechanical energy the solver
     * dissipated, through a ledger. Solver energy fluctuations (and the
     * energy some contact schemes create) leave a debt (pending < 0)
     * that later dissipation repays, so heat never exceeds what was
     * actually lost and the books are always exact.
     */
    if (dissipated < 0.0)
        th->numericalError += -dissipated;

    th->pending += dissipated;

    th->frictionPower = 0.0f;
    th->dampingPower = 0.0f;
    th->residualPower = 0.0f;

    if (th->pending <= 0.0)
        return;

    double remainder = th->pending;

    th->pending = 0.0;

    /*
     * Where it goes: in proportion to the local estimates of each
     * mechanism (used as weights only, their absolute values depend on
     * the solver): friction work at sliding contacts, material damping
     * power in each element, impact energy m v^2 at contacts hit.
     */
    float *elementDamping = malloc(sizeof(float) * (size_t)(world->tetCount + 1));

    if (elementDamping == NULL)
        return;

    double frictionWeight = 0.0;
    double dampingWeight = 0.0;
    double impactWeight = 0.0;

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        if (!c->active)
            continue;

        frictionWeight += friction_power(c) * dt;
        impactWeight += world->mass[c->node] * c->approachSpeed * c->approachSpeed;
    }

    for (int t = 0; t < world->tetCount; ++t)
    {
        elementDamping[t] = damping_power(world, t) * dt;
        dampingWeight += elementDamping[t];
    }

    double total = frictionWeight + dampingWeight + impactWeight;

    if (total > 1.0e-12)
    {
        double scale = remainder / total;

        for (int i = 0; i < world->contactCount; ++i)
        {
            const PhysicsContact *c = &world->contacts[i];

            if (!c->active)
                continue;

            double friction = friction_power(c) * dt * scale;
            double impact = world->mass[c->node] * c->approachSpeed * c->approachSpeed * scale;

            if (friction > 0.0)
                deposit_friction(world, c, friction, walls);

            if (impact > 0.0)
                deposit_impact(world, c, impact, walls);
        }

        for (int t = 0; t < world->tetCount; ++t)
        {
            double energy = elementDamping[t] * scale;

            for (int k = 0; k < 4; ++k)
                deposit(world, world->tets[t][k], 0.25 * energy, walls);
        }

        th->frictionPower = (float)(frictionWeight * scale / dt);
        th->dampingPower = (float)(dampingWeight * scale / dt);
        th->residualPower = (float)(impactWeight * scale / dt);
    }
    else
    {
        /* Nothing to point at: evenly by heat capacity. */
        double capacity = 0.0;

        for (int i = 0; i < world->nodeCount; ++i)
            capacity += world->heatCapacity[i];

        for (int i = 0; i < world->nodeCount; ++i)
            deposit(world, i, remainder * world->heatCapacity[i] / capacity, walls);

        th->residualPower = (float)(remainder / dt);
    }

    free(elementDamping);
}

/* ---------------------------------------------------------------- */
/* Heat transfer                                                      */
/* ---------------------------------------------------------------- */

/*
 * Conduction inside bodies, q_i = -k V sum_j (b_i . b_j) T_j per element,
 * integrated explicitly in as many substeps as stability needs
 * (dt_sub * G_i / C_i <= 1 for every node, G_i its total conductance).
 * Small, highly conductive elements (5 mm copper) need tens of
 * substeps. Each substep conserves the stored heat exactly.
 */
static void conduct_elements(PhysicsWorld *world, float dt)
{
    int n = world->nodeCount;
    int m = world->tetCount;

    Vec3 (*gradients)[4] = malloc(sizeof(Vec3[4]) * (size_t)(m > 0 ? m : 1));
    float *kv = malloc(sizeof(float) * (size_t)(m > 0 ? m : 1));
    double *diagonal = calloc((size_t)(n > 0 ? n : 1), sizeof(double));
    double *flow = malloc(sizeof(double) * (size_t)(n > 0 ? n : 1));

    if (gradients == NULL || kv == NULL || diagonal == NULL || flow == NULL)
    {
        free(gradients); free(kv); free(diagonal); free(flow);
        return;
    }

    for (int t = 0; t < m; ++t)
    {
        const PhysicsMaterial *material = physics_material_get((PhysicsMaterialId)world->tetMaterial[t]);

        physics_tet_shape_gradients(world, t, gradients[t]);
        kv[t] = material->thermalConductivity * world->restVolume[t];

        for (int i = 0; i < 4; ++i)
            diagonal[world->tets[t][i]] += (double)kv[t] * vec3_dot(gradients[t][i], gradients[t][i]);
    }

    /* Each body takes the substeps its own elements need (bodies only touch through contacts). */
    int most = 1;

    for (int b = 0; b < world->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];
        double ratio = 0.0;

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
            if (world->heatCapacity[i] > 0.0f)
                ratio = fmax(ratio, (double)dt * diagonal[i] / world->heatCapacity[i]);

        int substeps = (int)ceil(ratio);

        if (substeps < 1)
            substeps = 1;

        if (substeps > 256)
            substeps = 256;

        if (substeps > most)
            most = substeps;

        double h = (double)dt / substeps;

        for (int s = 0; s < substeps; ++s)
        {
            for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
                flow[i] = 0.0;

            for (int t = body->firstTet; t < body->firstTet + body->tetCount; ++t)
            {
                const int *v = world->tets[t];

                for (int i = 0; i < 4; ++i)
                {
                    double q = 0.0;

                    for (int j = 0; j < 4; ++j)
                        q -= (double)(kv[t] * vec3_dot(gradients[t][i], gradients[t][j])) * world->temperature[v[j]];

                    flow[v[i]] += q;
                }
            }

            for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
                if (world->heatCapacity[i] > 0.0f)
                    world->temperature[i] += h * flow[i] / world->heatCapacity[i];
        }
    }

    world->thermal.conductionSubsteps = most;

    free(gradients); free(kv); free(diagonal); free(flow);
}

static void conduct(PhysicsWorld *world, float dt, double *flow, double *walls)
{
    PhysicsThermal *th = &world->thermal;

    int n = world->nodeCount;

    memset(flow, 0, sizeof(double) * (size_t)n);

    /* Inside bodies: conduct_elements() (substepped for stability). */

    /* Through contacts: constriction conductance G = 2 a k_harmonic. */
    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *c = &world->contacts[i];

        if (!c->active || c->normalForce <= 0.0f)
            continue;

        const PhysicsMaterial *self = physics_material_get((PhysicsMaterialId)world->nodeMaterial[c->node]);
        const PhysicsMaterial *other = anchor_material(world, c);

        double modulus = contact_effective_modulus(self, other);
        float radius = (float)cbrt(3.0 * c->normalForce * CONTACT_RADIUS / (4.0 * modulus));

        float k = 2.0f * self->thermalConductivity * other->thermalConductivity /
                  (self->thermalConductivity + other->thermalConductivity);

        float conductance = 2.0f * radius * k;

        double otherTemperature = th->wallTemperature;

        if (c->kind == PHYSICS_CONTACT_TRIANGLE)
        {
            const int *t = world->triangles[c->triangle];

            otherTemperature = c->bary[0] * world->temperature[t[0]] +
                               c->bary[1] * world->temperature[t[1]] +
                               c->bary[2] * world->temperature[t[2]];
        }

        double q = conductance * (world->temperature[c->node] - otherTemperature);

        flow[c->node] -= q;

        if (c->kind == PHYSICS_CONTACT_TRIANGLE)
        {
            const int *t = world->triangles[c->triangle];

            for (int k3 = 0; k3 < 3; ++k3)
                flow[t[k3]] += q * c->bary[k3];
        }
        else
        {
            *walls += q * dt;
        }
    }

    /* Surfaces: convection to the air, radiation to the walls. */
    double toAir = 0.0;

    for (int f = 0; f < world->triangleCount; ++f)
    {
        const int *t = world->triangles[f];
        const PhysicsMaterial *m = physics_material_get((PhysicsMaterialId)world->triangleMaterial[f]);

        Vec3 a = world->position[t[0]];
        float area = 0.5f * vec3_length(vec3_cross(vec3_sub(world->position[t[1]], a),
                                                   vec3_sub(world->position[t[2]], a)));

        for (int k = 0; k < 3; ++k)
        {
            double temperature = world->temperature[t[k]];
            double share = area / 3.0;

            double convection = th->convection * share * (temperature - th->airTemperature);

            double wall = th->wallTemperature;
            double radiation = !th->radiation ? 0.0 :
                m->emissivity * STEFAN_BOLTZMANN * share *
                (temperature * temperature * temperature * temperature - wall * wall * wall * wall);

            flow[t[k]] -= convection + radiation;

            toAir += convection * dt;
            *walls += radiation * dt;
        }
    }

    /* Air: gains from the bodies, loses to the walls. */
    Vec3 size = vec3_sub(world->boundsMax, world->boundsMin);
    float wallArea = 2.0f * (size.x * size.y + size.y * size.z + size.x * size.z);

    double airToWalls = th->wallConvection * wallArea * (th->airTemperature - th->wallTemperature) * dt;

    th->airTemperature += (toAir - airToWalls) / th->airHeatCapacity;
    *walls += airToWalls;

    for (int i = 0; i < n; ++i)
        world->temperature[i] += flow[i] * dt / world->heatCapacity[i];
}

void physics_thermal_step(PhysicsWorld *world, float dt, double dissipated)
{
    if (!world->thermal.enabled || world->nodeCount == 0)
        return;

    PhysicsThermal *th = &world->thermal;

    double walls = 0.0;

    add_heat_sources(world, dt, dissipated, &walls);

    /* Heat gun. */
    if (world->heater.active && world->heater.triangle < world->triangleCount)
    {
        const int *t = world->triangles[world->heater.triangle];
        double energy = world->heater.power * dt;

        for (int k = 0; k < 3; ++k)
            deposit(world, t[k], energy * world->heater.bary[k], &walls);

        th->heatInput += energy;
    }

    double *flow = malloc(sizeof(double) * (size_t)world->nodeCount);

    if (flow != NULL)
    {
        conduct_elements(world, dt);
        conduct(world, dt, flow, &walls);
        free(flow);
    }

    th->heatToWalls += walls;
}

double physics_thermal_stored_heat(const PhysicsWorld *world)
{
    const PhysicsThermal *th = &world->thermal;

    double heat = (double)th->airHeatCapacity * (th->airTemperature - th->ambient);


    for (int i = 0; i < world->nodeCount; ++i)
        heat += (double)world->heatCapacity[i] * (world->temperature[i] - th->ambient);

    return heat;
}

float physics_thermal_body_temperature(const PhysicsWorld *world, int body)
{
    const PhysicsBody *b = &world->bodies[body];
    double sum = 0.0;

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        sum += world->temperature[i];

    return (float)(sum / (b->nodeCount > 0 ? b->nodeCount : 1));
}
