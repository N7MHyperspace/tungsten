#ifndef TUNGSTEN_PHYSICS_MATERIAL_H
#define TUNGSTEN_PHYSICS_MATERIAL_H

/*
 * Physical material properties (same data as the 2D version).
 *
 * These are the only inputs: the solid mechanics (Lame parameters,
 * mass, damping), the contact mechanics (restitution, static and
 * kinetic friction) and later the thermal and acoustic models are all
 * derived from them.
 *
 * Values are typical engineering figures at room temperature
 * (PHYSICS_MATERIAL_PLASTIC is ABS).
 */

typedef enum
{
    PHYSICS_MATERIAL_STEEL,
    PHYSICS_MATERIAL_ALUMINUM,
    PHYSICS_MATERIAL_GLASS,
    PHYSICS_MATERIAL_WOOD,
    PHYSICS_MATERIAL_PLASTIC,
    PHYSICS_MATERIAL_RUBBER,
    PHYSICS_MATERIAL_CONCRETE,
    PHYSICS_MATERIAL_COPPER,
    PHYSICS_MATERIAL_LEAD,
    PHYSICS_MATERIAL_POLYPROPYLENE,
    PHYSICS_MATERIAL_PTFE,
    PHYSICS_MATERIAL_EPS_FOAM,
    PHYSICS_MATERIAL_SILICONE_GEL,
    PHYSICS_MATERIAL_LEAD_ACID_CELL,

    PHYSICS_MATERIAL_COUNT

} PhysicsMaterialId;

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

    /* Thermal properties */
    float thermalConductivity;  /* k, W/(m K)                            */
    float specificHeat;         /* c_p, J/(kg K)                         */
    float thermalExpansion;     /* linear coefficient alpha, 1/K         */
    float emissivity;           /* thermal radiation, 0..1               */

    /*
     * Temperature dependence, relative change per kelvin around room
     * temperature: E(T) = E0 (1 + s_E (T - T0)), eta(T) likewise.
     * Rubber stiffens when heated (entropic elasticity, s_E ~ +1/T0).
     */
    float modulusTemperatureCoefficient;   /* s_E, 1/K               */
    float dampingTemperatureCoefficient;   /* s_eta, 1/K             */

    /*
     * Softening (glass transition), 0 = none: above it the modulus
     * falls by about two orders of magnitude over a few `width` K.
     */
    float softeningTemperature;            /* K                      */
    float softeningWidth;                  /* K                      */

    /*
     * Electrical properties (used from phase 7). Metals: resistivity
     * rises with temperature, rho(T) = rho0 (1 + a (T - T0)); their
     * permittivity and dielectric strength are not meaningful (0).
     * Insulators: volume resistivity (sets how fast deposited charge
     * leaks away, tau = epsilon / sigma), relative permittivity and the
     * field at which they break down.
     */
    float resistivity;                      /* Ohm m                  */
    float resistivityTemperatureCoefficient;/* a, 1/K                 */
    float relativePermittivity;             /* epsilon_r              */
    float dielectricStrength;               /* V/m, 0 = conductor     */

} PhysicsMaterial;

/* Lame parameters mu (shear modulus) and lambda from E and nu, Pa. */
void physics_material_lame(const PhysicsMaterial *material, float *mu, float *lambda);

/* Returns the material, or NULL for an invalid id. */
const PhysicsMaterial *physics_material_get(PhysicsMaterialId id);

#endif
