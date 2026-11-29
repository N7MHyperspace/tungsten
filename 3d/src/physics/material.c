#include "physics/material.h"

#include <stddef.h>

/*
 * The material bank. Typical handbook values at 20 C; sources below.
 * Designated initializers keep every number next to its name.
 */
static const PhysicsMaterial MATERIALS[PHYSICS_MATERIAL_COUNT] = {
    [PHYSICS_MATERIAL_STEEL] = {
        .name = "steel", .youngModulus = 200e9f, .density = 7850.0f, .poissonRatio = 0.29f,
        .yieldStrength = 350e6f, .lossFactor = 0.0004f,
        .staticFriction = 0.74f, .kineticFriction = 0.57f, .stribeckVelocity = 0.010f,
        .roughness = 0.8e-6f, .asperitySpacing = 50e-6f, .acousticAbsorption = 0.01f,
        .thermalConductivity = 50.0f, .specificHeat = 490.0f, .thermalExpansion = 12e-6f, .emissivity = 0.30f,
        .modulusTemperatureCoefficient = -2.6e-4f,
        .resistivity = 1.6e-7f, .resistivityTemperatureCoefficient = 3.0e-3f
    },
    [PHYSICS_MATERIAL_ALUMINUM] = {
        .name = "aluminum", .youngModulus = 69e9f, .density = 2700.0f, .poissonRatio = 0.33f,
        .yieldStrength = 275e6f, .lossFactor = 0.0003f,
        .staticFriction = 0.61f, .kineticFriction = 0.47f, .stribeckVelocity = 0.010f,
        .roughness = 0.8e-6f, .asperitySpacing = 50e-6f, .acousticAbsorption = 0.01f,
        .thermalConductivity = 167.0f, .specificHeat = 896.0f, .thermalExpansion = 23e-6f, .emissivity = 0.10f,
        .modulusTemperatureCoefficient = -5.0e-4f,
        .resistivity = 4.0e-8f, .resistivityTemperatureCoefficient = 3.6e-3f
    },
    [PHYSICS_MATERIAL_GLASS] = {
        .name = "glass", .youngModulus = 70e9f, .density = 2500.0f, .poissonRatio = 0.22f,
        .yieldStrength = 1.8e9f, .lossFactor = 0.0020f,
        .staticFriction = 0.90f, .kineticFriction = 0.40f, .stribeckVelocity = 0.005f,
        .roughness = 0.02e-6f, .asperitySpacing = 5e-6f, .acousticAbsorption = 0.03f,
        .thermalConductivity = 1.0f, .specificHeat = 840.0f, .thermalExpansion = 9e-6f, .emissivity = 0.92f,
        .modulusTemperatureCoefficient = -1.0e-4f, .softeningTemperature = 820.0f, .softeningWidth = 20.0f,
        .resistivity = 1e10f, .relativePermittivity = 7.0f, .dielectricStrength = 10e6f
    },
    [PHYSICS_MATERIAL_WOOD] = {
        .name = "wood", .youngModulus = 11e9f, .density = 700.0f, .poissonRatio = 0.30f,
        .yieldStrength = 40e6f, .lossFactor = 0.0150f,
        .staticFriction = 0.50f, .kineticFriction = 0.35f, .stribeckVelocity = 0.020f,
        .roughness = 6.0e-6f, .asperitySpacing = 300e-6f, .acousticAbsorption = 0.10f,
        .thermalConductivity = 0.17f, .specificHeat = 1700.0f, .thermalExpansion = 5e-6f, .emissivity = 0.90f,
        .modulusTemperatureCoefficient = -3.0e-3f, .dampingTemperatureCoefficient = 2.0e-3f,
        .resistivity = 1e10f, .relativePermittivity = 3.0f, .dielectricStrength = 4e6f
    },
    [PHYSICS_MATERIAL_PLASTIC] = {
        .name = "ABS", .youngModulus = 2.3e9f, .density = 1050.0f, .poissonRatio = 0.35f,
        .yieldStrength = 40e6f, .lossFactor = 0.0300f,
        .staticFriction = 0.50f, .kineticFriction = 0.35f, .stribeckVelocity = 0.020f,
        .roughness = 0.5e-6f, .asperitySpacing = 50e-6f, .acousticAbsorption = 0.03f,
        .thermalConductivity = 0.17f, .specificHeat = 1400.0f, .thermalExpansion = 90e-6f, .emissivity = 0.90f,
        .modulusTemperatureCoefficient = -4.0e-3f, .dampingTemperatureCoefficient = 5.0e-3f,
        .softeningTemperature = 378.0f, .softeningWidth = 4.0f,
        .resistivity = 1e14f, .relativePermittivity = 2.9f, .dielectricStrength = 20e6f
    },
    [PHYSICS_MATERIAL_RUBBER] = {
        .name = "rubber", .youngModulus = 0.01e9f, .density = 1100.0f, .poissonRatio = 0.49f,
        .yieldStrength = 0.0f, .lossFactor = 0.1500f,
        .staticFriction = 1.00f, .kineticFriction = 0.80f, .stribeckVelocity = 0.100f,
        .roughness = 1.5e-6f, .asperitySpacing = 200e-6f, .acousticAbsorption = 0.05f,
        .thermalConductivity = 0.15f, .specificHeat = 2000.0f, .thermalExpansion = 200e-6f, .emissivity = 0.90f,
        .modulusTemperatureCoefficient = 3.4e-3f, .dampingTemperatureCoefficient = -5.0e-3f,
        .resistivity = 1e13f, .relativePermittivity = 2.7f, .dielectricStrength = 20e6f
    },
    [PHYSICS_MATERIAL_CONCRETE] = {
        .name = "concrete", .youngModulus = 30e9f, .density = 2400.0f, .poissonRatio = 0.20f,
        .yieldStrength = 100e6f, .lossFactor = 0.0200f,
        .staticFriction = 0.62f, .kineticFriction = 0.50f, .stribeckVelocity = 0.020f,
        .roughness = 15.0e-6f, .asperitySpacing = 1000e-6f, .acousticAbsorption = 0.02f,
        .thermalConductivity = 1.7f, .specificHeat = 880.0f, .thermalExpansion = 10e-6f, .emissivity = 0.90f,
        .resistivity = 1e4f, .relativePermittivity = 6.0f, .dielectricStrength = 2e6f
    },
    [PHYSICS_MATERIAL_COPPER] = {
        .name = "copper", .youngModulus = 117e9f, .density = 8960.0f, .poissonRatio = 0.34f,
        .yieldStrength = 250e6f, .lossFactor = 0.0020f,
        .staticFriction = 0.53f, .kineticFriction = 0.36f, .stribeckVelocity = 0.010f,
        .roughness = 0.8e-6f, .asperitySpacing = 50e-6f, .acousticAbsorption = 0.01f,
        .thermalConductivity = 390.0f, .specificHeat = 385.0f, .thermalExpansion = 17e-6f, .emissivity = 0.10f,
        .modulusTemperatureCoefficient = -3.5e-4f,
        .resistivity = 1.72e-8f, .resistivityTemperatureCoefficient = 3.9e-3f
    },
    [PHYSICS_MATERIAL_LEAD] = {
        .name = "lead", .youngModulus = 16e9f, .density = 11340.0f, .poissonRatio = 0.44f,
        .yieldStrength = 12e6f, .lossFactor = 0.0300f,
        .staticFriction = 0.90f, .kineticFriction = 0.60f, .stribeckVelocity = 0.010f,
        .roughness = 1.6e-6f, .asperitySpacing = 100e-6f, .acousticAbsorption = 0.01f,
        .thermalConductivity = 35.0f, .specificHeat = 129.0f, .thermalExpansion = 29e-6f, .emissivity = 0.28f,
        .modulusTemperatureCoefficient = -1.0e-3f, .softeningTemperature = 590.0f, .softeningWidth = 5.0f,
        .resistivity = 2.08e-7f, .resistivityTemperatureCoefficient = 3.9e-3f
    },
    [PHYSICS_MATERIAL_POLYPROPYLENE] = {
        .name = "polypropylene", .youngModulus = 1.5e9f, .density = 905.0f, .poissonRatio = 0.42f,
        .yieldStrength = 30e6f, .lossFactor = 0.0500f,
        .staticFriction = 0.30f, .kineticFriction = 0.25f, .stribeckVelocity = 0.020f,
        .roughness = 0.5e-6f, .asperitySpacing = 50e-6f, .acousticAbsorption = 0.03f,
        .thermalConductivity = 0.22f, .specificHeat = 1920.0f, .thermalExpansion = 100e-6f, .emissivity = 0.95f,
        .modulusTemperatureCoefficient = -6.0e-3f, .dampingTemperatureCoefficient = 5.0e-3f,
        .softeningTemperature = 420.0f, .softeningWidth = 8.0f,
        .resistivity = 1e14f, .relativePermittivity = 2.2f, .dielectricStrength = 25e6f
    },
    [PHYSICS_MATERIAL_PTFE] = {
        .name = "PTFE", .youngModulus = 0.5e9f, .density = 2200.0f, .poissonRatio = 0.46f,
        .yieldStrength = 12e6f, .lossFactor = 0.0800f,
        .staticFriction = 0.08f, .kineticFriction = 0.05f, .stribeckVelocity = 0.020f,
        .roughness = 0.5e-6f, .asperitySpacing = 50e-6f, .acousticAbsorption = 0.03f,
        .thermalConductivity = 0.25f, .specificHeat = 1000.0f, .thermalExpansion = 120e-6f, .emissivity = 0.92f,
        .modulusTemperatureCoefficient = -5.0e-3f,
        .resistivity = 1e16f, .relativePermittivity = 2.1f, .dielectricStrength = 60e6f
    },
    [PHYSICS_MATERIAL_EPS_FOAM] = {
        .name = "EPS foam", .youngModulus = 7e6f, .density = 30.0f, .poissonRatio = 0.10f,
        .yieldStrength = 0.2e6f, .lossFactor = 0.0500f,
        .staticFriction = 0.60f, .kineticFriction = 0.50f, .stribeckVelocity = 0.020f,
        .roughness = 50e-6f, .asperitySpacing = 3e-3f, .acousticAbsorption = 0.30f,
        .thermalConductivity = 0.035f, .specificHeat = 1300.0f, .thermalExpansion = 70e-6f, .emissivity = 0.90f,
        .modulusTemperatureCoefficient = -3.0e-3f, .softeningTemperature = 368.0f, .softeningWidth = 5.0f,
        .resistivity = 1e14f, .relativePermittivity = 1.03f, .dielectricStrength = 3e6f
    },
    [PHYSICS_MATERIAL_SILICONE_GEL] = {
        .name = "silicone gel", .youngModulus = 5e4f, .density = 1070.0f, .poissonRatio = 0.49f,
        .yieldStrength = 0.0f, .lossFactor = 0.3000f,
        .staticFriction = 1.50f, .kineticFriction = 1.20f, .stribeckVelocity = 0.050f,
        .roughness = 0.5e-6f, .asperitySpacing = 50e-6f, .acousticAbsorption = 0.10f,
        .thermalConductivity = 0.20f, .specificHeat = 1500.0f, .thermalExpansion = 300e-6f, .emissivity = 0.90f,
        .modulusTemperatureCoefficient = 3.4e-3f, .dampingTemperatureCoefficient = -5.0e-3f,
        .resistivity = 1e13f, .relativePermittivity = 2.9f, .dielectricStrength = 18e6f
    },
    [PHYSICS_MATERIAL_LEAD_ACID_CELL] = {
        .name = "lead-acid cell", .youngModulus = 5e9f, .density = 4040.0f, .poissonRatio = 0.30f,
        .yieldStrength = 20e6f, .lossFactor = 0.0500f,
        .staticFriction = 0.40f, .kineticFriction = 0.30f, .stribeckVelocity = 0.020f,
        .roughness = 1.0e-6f, .asperitySpacing = 100e-6f, .acousticAbsorption = 0.05f,
        .thermalConductivity = 1.5f, .specificHeat = 700.0f, .thermalExpansion = 30e-6f, .emissivity = 0.90f,
        .resistivity = 1e-3f, .resistivityTemperatureCoefficient = -2.0e-2f
    },
};

/*
 * Sources of the figures (typical values):
 *   steel     structural steel S355 (yield 355 MPa), machined surface;
 *             resistivity of carbon steel; loss factor of a plain bar
 *             (2-6e-4; assembled structures reach 1e-3)
 *   aluminum  6061-T6 (yield 275 MPa), machined surface; loss factor of
 *             a plain bar (1-3e-4)
 *   glass     soda-lime; brittle, no plastic flow: contact yield taken
 *             as hardness / 3 (about 5.5 GPa / 3); polished surface,
 *             strong stiction when clean; resistivity falls steeply with
 *             temperature (ionic), not modelled
 *   wood      oak, compressive strength along the grain; sawn surface;
 *             electrical values at ~12% moisture (very moisture dependent)
 *   ABS       moulded surface
 *   rubber    natural rubber, elastomer (no yield); viscoelastic, so
 *             friction decays over a wide speed range
 *   concrete  normal-strength concrete: 30 MPa uniaxial strength,
 *             about 100 MPa under a confined (contact) load; trowelled
 *             surface; indoor resistivity (moisture dependent)
 *   copper    C110, half hard; friction against steel
 *   lead      battery-terminal lead alloy; softens towards its melting
 *             point (600 K)
 *   PP        polypropylene homopolymer (battery cases)
 *   PTFE      virgin PTFE: very low friction, very high resistivity
 *   EPS foam  expanded polystyrene, 30 kg/m^3: compressive modulus and
 *             strength at 10% strain; bead texture (~3 mm)
 *   cell      EFFECTIVE interior of a sealed lead-acid battery (lead
 *             grids, paste, absorbed acid, separators) as one material:
 *             density chosen so a 12 V 7 Ah battery (151 x 65 x 94 mm,
 *             PP case) weighs its real ~2.2 kg; stiffness and thermal
 *             values estimated; resistivity of the acid (falls when warm)
 *   gel       soft silicone gel (cushions, anti-vibration pads):
 *             E ~ 50 kPa, highly damped and tacky
 *   thermal   k, c_p, alpha, emissivity: handbook values; s_E from
 *             modulus-temperature curves; glass transition of ABS at
 *             105 C, polystyrene ~95 C; glass softening region ~550 C
 *   electric  volume resistivity, relative permittivity at low
 *             frequency, dielectric strength of thick samples
 */

const PhysicsMaterial *physics_material_get(PhysicsMaterialId id)
{
    if ((int)id < 0 || id >= PHYSICS_MATERIAL_COUNT)
        return NULL;

    return &MATERIALS[id];
}

void physics_material_lame(const PhysicsMaterial *material, float *mu, float *lambda)
{
    float e = material->youngModulus;
    float nu = material->poissonRatio;

    *mu = e / (2.0f * (1.0f + nu));
    *lambda = e * nu / ((1.0f + nu) * (1.0f - 2.0f * nu));
}
