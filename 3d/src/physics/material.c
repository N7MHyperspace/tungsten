#include "physics/material.h"

#include <stddef.h>

static const PhysicsMaterial MATERIALS[PHYSICS_MATERIAL_COUNT] = {
    /*                     name          E (Pa)   rho     nu     yield (Pa)  eta      mu_s   mu_k   v_s (m/s)  Ra (m)    spacing (m)  absorption */
    [PHYSICS_MATERIAL_STEEL]    = {"steel",      200e9f, 7850.0f, 0.29f,  350e6f,  0.0010f,  0.74f, 0.57f, 0.010f,   0.8e-6f,   50e-6f, 0.01f},
    [PHYSICS_MATERIAL_ALUMINUM] = {"aluminum",    69e9f, 2700.0f, 0.33f,  275e6f,  0.0010f,  0.61f, 0.47f, 0.010f,   0.8e-6f,   50e-6f, 0.01f},
    [PHYSICS_MATERIAL_GLASS]    = {"glass",       70e9f, 2500.0f, 0.22f,  1.8e9f,  0.0020f,  0.90f, 0.40f, 0.005f,  0.02e-6f,    5e-6f, 0.03f},
    [PHYSICS_MATERIAL_WOOD]     = {"wood",        11e9f,  700.0f, 0.30f,   40e6f,  0.0150f,  0.50f, 0.35f, 0.020f,   6.0e-6f,  300e-6f, 0.10f},
    [PHYSICS_MATERIAL_PLASTIC]  = {"plastic",    2.3e9f, 1050.0f, 0.35f,   40e6f,  0.0300f,  0.50f, 0.35f, 0.020f,   0.5e-6f,   50e-6f, 0.03f},
    [PHYSICS_MATERIAL_RUBBER]   = {"rubber",    0.01e9f, 1100.0f, 0.49f,    0.0f,  0.1500f,  1.00f, 0.80f, 0.100f,   1.5e-6f,  200e-6f, 0.05f},
    [PHYSICS_MATERIAL_CONCRETE] = {"concrete",    30e9f, 2400.0f, 0.20f,  100e6f,  0.0200f,  0.62f, 0.50f, 0.020f,  15.0e-6f, 1000e-6f, 0.02f},
};

/*
 * Sources of the figures (typical values):
 *   steel     structural steel S355 (yield 355 MPa), machined surface
 *   aluminum  6061-T6 (yield 275 MPa), machined surface
 *   glass     soda-lime; brittle, no plastic flow: contact yield taken
 *             as hardness / 3 (about 5.5 GPa / 3); polished surface,
 *             strong stiction when clean
 *   wood      oak, compressive strength along the grain; sawn surface
 *   plastic   ABS, moulded surface
 *   rubber    natural rubber, elastomer (no yield); viscoelastic, so
 *             friction decays over a wide speed range
 *   concrete  normal-strength concrete: 30 MPa uniaxial strength,
 *             about 100 MPa under a confined (contact) load; trowelled
 *             surface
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
