#include "physics/incremental.h"

void incremental_materials(const PhysicsWorld *world, IncrementalMaterials *materials)
{
    for (int b = 0; b < world->bodyCount; ++b)
    {
        physics_world_body_lame(world, b, true, &materials->mu[b], &materials->lambda[b]);
        materials->beta[b] = physics_body_damping(world, b);
    }
}

float incremental_contact_stiffness(const PhysicsWorld *world, const PhysicsContact *contact, float h)
{
    /*
     * The larger of two scales:
     *   - inertial, m / h^2: a resting node sinks only about g h^2;
     *   - material, E* L (Hertz-like contact stiffness of two solids
     *     touching over the node's size L), with the stiffness-limited
     *     moduli the solver uses: the contact is as stiff as the
     *     materials, so it can stop them.
     */
    const PhysicsMaterial *self = physics_material_get(world->bodies[world->nodeBody[contact->node]].material);

    PhysicsMaterialId otherId = contact->kind == PHYSICS_CONTACT_TRIANGLE
        ? world->bodies[world->triangleBody[contact->triangle]].material
        : world->boundaryMaterial;

    const PhysicsMaterial *other = physics_material_get(otherId);

    float selfModulus = physics_world_young_modulus(world, world->bodies[world->nodeBody[contact->node]].material, true);
    float otherModulus = physics_world_young_modulus(world, otherId, true);

    float compliance = (1.0f - self->poissonRatio * self->poissonRatio) / selfModulus +
                       (1.0f - other->poissonRatio * other->poissonRatio) / otherModulus;

    float size = cbrtf(world->mass[contact->node] / self->density);

    float inertial = world->settings.contactStiffness * world->mass[contact->node] / (h * h);
    float material = size / compliance;

    return fmaxf(inertial, material);
}

float incremental_contact_damping(const PhysicsWorld *world, const PhysicsContact *contact, float stiffness)
{
    /*
     * A spring-damper of mass m bounces with restitution e when its
     * damping ratio is zeta = -ln e / sqrt(pi^2 + ln^2 e).
     */
    /*
     * Resting contact: impacts slower than about 2 g dt (the speed
     * gravity adds in a step) are treated as fully inelastic, as in
     * XPBD. Real surfaces absorb such tiny bounces (adhesion,
     * micro-slip); without this, resting stacks keep chattering.
     */
    float restingSpeed = 2.0f * vec3_length(world->gravity) / 60.0f;

    if (contact->approachSpeed < restingSpeed)
        return 2.0f * sqrtf(stiffness * world->mass[contact->node]);

    float e = fmaxf(contact->restitution, 1.0e-3f);
    float logE = logf(e);
    float zeta = -logE / sqrtf(TG_PI * TG_PI + logE * logE);

    return 2.0f * zeta * sqrtf(stiffness * world->mass[contact->node]);
}
