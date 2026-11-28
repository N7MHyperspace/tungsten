#ifndef MATERIAL_H
#define MATERIAL_H

/*
 * Physical material properties.
 *
 * These are the only inputs: every mechanical property used by the
 * simulation (mass, restitution, static/kinetic friction) and every
 * acoustic one (mode frequencies, damping, contact time, friction
 * noise) is derived from them by the `contact`, `vibration`,
 * `impact_sound` and `friction_sound` models.
 *
 * Values are typical engineering figures at room temperature.
 */

typedef enum
{
    MATERIAL_STEEL,
    MATERIAL_ALUMINUM,
    MATERIAL_GLASS,
    MATERIAL_WOOD,
    MATERIAL_PLASTIC,
    MATERIAL_RUBBER,
    MATERIAL_CONCRETE,

    MATERIAL_COUNT

} MaterialId;

typedef struct
{
    const char *name;

    /* Elasticity and inertia */
    float youngModulus;     /* E, Pa                                    */
    float density;          /* rho, kg/m^3                              */
    float poissonRatio;     /* nu, dimensionless                        */

    /*
     * Contact yield strength, Pa: the pressure at which the surface
     * starts to deform plastically. 0 means an elastomer that does
     * not yield (it only deforms elastically).
     */
    float yieldStrength;

    /* Internal damping: loss factor eta (energy lost per cycle / 2 pi) */
    float lossFactor;

    /*
     * Dry friction of this material sliding on a hard counterface
     * (measured: surface chemistry cannot be derived from bulk
     * properties). Friction falls from the static to the kinetic
     * value as the sliding speed exceeds the Stribeck velocity.
     */
    float staticFriction;
    float kineticFriction;
    float stribeckVelocity; /* m/s                                      */

    /* Surface texture */
    float roughness;        /* Ra, arithmetic mean roughness, m         */
    float asperitySpacing;  /* typical distance between asperities, m   */

    /*
     * Sound absorption coefficient of the surface (fraction of the
     * incident sound energy not reflected; measured, mid frequencies).
     */
    float acousticAbsorption;

} Material;

/* Returns the material, or NULL for an invalid id. */
const Material *material_get(MaterialId id);

#endif
