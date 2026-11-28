#include "physics/contact_model.h"

#include <math.h>

#define PI 3.14159265358979323846

/*
 * Contact time reference: about 0.1 ms for steel on steel at 1 m/s.
 */
#define CONTACT_TIME_REFERENCE    1.0e-4
#define CONTACT_MODULUS_REFERENCE 1.09e11
#define CONTACT_SPEED_REFERENCE   1.0

/* Hardness of a metal-like solid is about 3x its yield strength. */
#define HARDNESS_PER_YIELD 3.0

/* Elastic compliance (1 - nu^2) / E of one material, 1/Pa. */
static double compliance(const PhysicsMaterial *material)
{
    double nu = material->poissonRatio;

    return (1.0 - nu * nu) / material->youngModulus;
}

double contact_effective_modulus(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    return 1.0 / (compliance(a) + compliance(b));
}

double contact_duration(const PhysicsMaterial *a, const PhysicsMaterial *b, double speed)
{
    double modulus = contact_effective_modulus(a, b);

    return CONTACT_TIME_REFERENCE *
           pow(CONTACT_MODULUS_REFERENCE / modulus, 0.4) *
           pow(CONTACT_SPEED_REFERENCE / fmax(speed, 0.05), 0.2);
}

double contact_energy_share(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    double ca = compliance(a);
    double cb = compliance(b);

    return ca / (ca + cb);
}

/*
 * Yield strength that limits the contact: the weaker of the two
 * surfaces yields first. Elastomers (yield 0) never yield, and they
 * are so compliant that the contact pressure stays low on the other
 * body too, which the modulus term below accounts for.
 */
static double pair_yield_strength(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    double ya = a->yieldStrength;
    double yb = b->yieldStrength;

    if (ya <= 0.0) return yb;
    if (yb <= 0.0) return ya;

    return fmin(ya, yb);
}

/*
 * Thornton (1997), elastic-perfectly-plastic impact of spheres.
 *
 * Yield velocity:  v_y = 1.56 * sqrt(Y^5 / (E*^4 * rho*))
 * For v <= v_y the impact is elastic (e = 1); above it
 *
 *   e = sqrt(6*sqrt(3)/5) * sqrt(1 - (r^2)/6)
 *       * ( r / (r + 2*sqrt(6/5 - r^2/5)) )^(1/4),     r = v_y / v
 */
static double plastic_restitution(
    const PhysicsMaterial *a,
    const PhysicsMaterial *b,
    double speed
)
{
    double yieldStrength = pair_yield_strength(a, b);

    if (yieldStrength <= 0.0)
        return 1.0;

    double modulus = contact_effective_modulus(a, b);

    /* Effective density of the pair (harmonic mean, like a reduced mass). */
    double density =
        2.0 * a->density * b->density / (a->density + b->density);

    double yieldVelocity =
        1.56 * sqrt(pow(yieldStrength, 5.0) /
                    (pow(modulus, 4.0) * density));

    if (speed <= yieldVelocity)
        return 1.0;

    double r = yieldVelocity / speed;

    return sqrt(6.0 * sqrt(3.0) / 5.0) *
           sqrt(1.0 - r * r / 6.0) *
           pow(r / (r + 2.0 * sqrt(6.0 / 5.0 - r * r / 5.0)), 0.25);
}

/*
 * Energy lost to internal damping during the contact.
 *
 * The contact is half an oscillation of the contact spring; a loss
 * factor eta dissipates about pi * eta of the energy over it, so
 * e = sqrt(1 - pi * eta*) ~ exp(-pi * eta* / 2).
 *
 * The softer body stores most of the elastic energy, so the pair's
 * loss factor is weighted by compliance.
 */
static double viscoelastic_restitution(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    double share = contact_energy_share(a, b);

    double lossFactor = a->lossFactor * share + b->lossFactor * (1.0 - share);

    return exp(-PI * lossFactor / 2.0);
}

double contact_restitution(const PhysicsMaterial *a, const PhysicsMaterial *b, double speed)
{
    return plastic_restitution(a, b, speed) * viscoelastic_restitution(a, b);
}

/* Hardness used to decide which surface is softer, Pa. */
static double hardness(const PhysicsMaterial *material)
{
    /* Elastomers are softer than any solid: hardness from E instead. */
    if (material->yieldStrength <= 0.0)
        return material->youngModulus * 0.1;

    return material->yieldStrength * HARDNESS_PER_YIELD;
}

static const PhysicsMaterial *softer(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    return hardness(a) <= hardness(b) ? a : b;
}

double contact_static_friction(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    return softer(a, b)->staticFriction;
}

double contact_kinetic_friction(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    return softer(a, b)->kineticFriction;
}

double contact_stribeck_velocity(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    return softer(a, b)->stribeckVelocity;
}

double contact_friction_law(
    double staticFriction,
    double kineticFriction,
    double stribeckVelocity,
    double speed
)
{
    double ratio = speed / fmax(stribeckVelocity, 1.0e-6);

    return kineticFriction +
           (staticFriction - kineticFriction) * exp(-ratio * ratio);
}

/*
 * RMS slope of a surface with mean roughness Ra and asperity spacing
 * lambda, taken as a sinusoidal profile: amplitude a = Ra * pi / 2,
 * rms slope = (2 pi / lambda) * a / sqrt(2) = pi^2 Ra / (sqrt(2) lambda).
 */
static double surface_slope(const PhysicsMaterial *material)
{
    return PI * PI * material->roughness /
           (sqrt(2.0) * material->asperitySpacing);
}

double contact_roughness_slope(const PhysicsMaterial *a, const PhysicsMaterial *b)
{
    double slopeA = surface_slope(a);
    double slopeB = surface_slope(b);

    return sqrt(slopeA * slopeA + slopeB * slopeB);
}

double contact_texture_frequency(
    const PhysicsMaterial *a,
    const PhysicsMaterial *b,
    double speed
)
{
    double spacing = fmin(a->asperitySpacing, b->asperitySpacing);

    return fabs(speed) / spacing;
}
