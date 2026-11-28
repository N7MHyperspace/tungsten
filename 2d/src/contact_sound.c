#include "contact_sound.h"

#include <math.h>
#include <string.h>

#include "contact.h"
#include "impact_sound.h"
#include "vibration.h"

#define PI 3.14159265358979323846

/*
 * Radius of curvature of the touching features (edges, corners and
 * the asperities on them). It sets the Hertz contact size.
 */
#define CONTACT_RADIUS 0.005            /* m */

#define AIR_DENSITY 1.2                 /* kg/m3 */
#define SPEED_OF_SOUND_AIR 343.0        /* m/s   */

/* Band of the diffuse friction noise, Hz. */
#define DIFFUSE_MIN_FREQUENCY 500.0
#define DIFFUSE_MAX_FREQUENCY 5000.0

/*
 * Statistical energy analysis of the body's dense high-frequency
 * modes, which the modal model does not resolve.
 *
 * A fluctuating force F at a point of a plate injects the power
 * F^2 Re(Y), with the point mobility of a plate of thickness h
 *   Y = 1 / (8 sqrt(D rho h)),  D = E h^3 / (12 (1 - nu^2)).
 * In steady state damping removes it: E_vib = P / (omega eta), so the
 * mean square velocity is <v^2> = F^2 Y / (omega eta M). The edges
 * radiate W = rho c sigma S <v^2>, giving at distance r
 *   p r = rho c sqrt(sigma S Y / (4 pi omega eta M)) * F.
 *
 * This statistical description only holds where resonances overlap:
 * modal overlap M = f eta n(f), with the plate's modal density
 * n(f) = (A / 2) sqrt(rho h / D). Lightly damped bodies (metals,
 * glass, wood: M << 1) stay tonal and are left to the modal model;
 * heavily damped ones (rubber: M >> 1 above ~70 Hz) are broadband.
 * The power is weighted by M / (1 + M).
 *
 * Returns that factor (Pa*m per N) at the band centre `frequency`.
 */
static double diffuse_gain(const ContactSide *side, double frequency)
{
    if (side->key == SOUND_GROUND_KEY || side->mass <= 0.0f)
        return 0.0;

    const Material *material = side->material;

    double area = (double)side->width * side->height;
    double thickness = side->mass / (material->density * area);

    double nu = material->poissonRatio;
    double rigidity = material->youngModulus * thickness * thickness * thickness /
                      (12.0 * (1.0 - nu * nu));

    double mobility = 1.0 / (8.0 * sqrt(rigidity * material->density * thickness));

    double omega = 2.0 * PI * frequency;
    double radius = sqrt(side->radiatingArea / PI);
    double ka = omega / SPEED_OF_SOUND_AIR * radius;
    double efficiency = ka * ka / (1.0 + ka * ka);

    double modalDensity =
        0.5 * area * sqrt(material->density * thickness / rigidity);
    double overlap = frequency * material->lossFactor * modalDensity;

    return AIR_DENSITY * SPEED_OF_SOUND_AIR *
           sqrt(efficiency * side->radiatingArea * mobility /
                (4.0 * PI * omega * material->lossFactor * side->mass) *
                overlap / (1.0 + overlap));
}

static void side_couplings(
    const ContactSide *side,
    float maxFrequency,
    float *normalCoupling,
    float *tangentCoupling
)
{
    memset(normalCoupling, 0, sizeof(float) * SOUND_MAX_MODES);
    memset(tangentCoupling, 0, sizeof(float) * SOUND_MAX_MODES);

    if (side->key == SOUND_GROUND_KEY)
        return;

    VibrationDrive drive = {
        .material = side->material,
        .width = side->width,
        .height = side->height,
        .mass = side->mass,
        .radiatingArea = side->radiatingArea,
        .pointX = side->pointX,
        .pointY = side->pointY,
        .directionX = side->normalX,
        .directionY = side->normalY
    };

    VibrationModes modes;

    vibration_modes_build(&drive, maxFrequency, &modes);

    for (int i = 0; i < modes.count && i < SOUND_MAX_MODES; ++i)
        normalCoupling[i] = modes.modes[i].coupling;

    drive.directionX = side->tangentX;
    drive.directionY = side->tangentY;

    vibration_modes_build(&drive, maxFrequency, &modes);

    for (int i = 0; i < modes.count && i < SOUND_MAX_MODES; ++i)
        tangentCoupling[i] = modes.modes[i].coupling;
}

bool contact_sound_build(
    const ContactDescription *contact,
    float sampleRate,
    SoundContact *sound
)
{
    if (contact == NULL || sound == NULL ||
        contact->a.material == NULL || contact->b.material == NULL)
    {
        return false;
    }

    memset(sound, 0, sizeof(*sound));

    const Material *ma = contact->a.material;
    const Material *mb = contact->b.material;

    float maxFrequency = sound_max_frequency(sampleRate);

    sound->key = contact->key;
    sound->bodyA = contact->a.key;
    sound->bodyB = contact->b.key;

    side_couplings(&contact->a, maxFrequency,
                   sound->normalCouplingA, sound->tangentCouplingA);
    side_couplings(&contact->b, maxFrequency,
                   sound->normalCouplingB, sound->tangentCouplingB);

    double load = fmax(contact->normalForce, 0.0);
    double modulus = contact_effective_modulus(ma, mb);

    /*
     * Hertz: contact radius a = (3 N R / (4 E*))^(1/3), normal
     * stiffness k = 2 E* a. Heavier loads and softer materials give a
     * larger contact.
     */
    double radius = cbrt(3.0 * load * CONTACT_RADIUS / (4.0 * modulus));
    double stiffness = 2.0 * modulus * radius;

    /*
     * Damping of the contact spring from the materials' loss factors
     * (compliance-weighted, the softer body dominates): a hysteretic
     * loss eta corresponds to c = eta * k / omega; evaluated at the
     * contact's own frequency with the lighter body's mass.
     */
    double share = contact_energy_share(ma, mb);
    double lossFactor = ma->lossFactor * share + mb->lossFactor * (1.0 - share);

    double massA = contact->a.key != SOUND_GROUND_KEY ? contact->a.mass : 0.0;
    double massB = contact->b.key != SOUND_GROUND_KEY ? contact->b.mass : 0.0;
    double lighter = massA > 0.0 && massB > 0.0 ? fmin(massA, massB)
                   : fmax(massA, massB);

    double damping = lighter > 0.0
        ? lossFactor * sqrt(stiffness * lighter)
        : 0.0;

    /*
     * A massive immovable partner behaves like a semi-infinite solid:
     * vibration entering through the contact area pi a^2 never comes
     * back. Its mechanical impedance is rho c * area.
     */
    const Material *ground =
        contact->a.key == SOUND_GROUND_KEY ? ma :
        contact->b.key == SOUND_GROUND_KEY ? mb : NULL;

    if (ground != NULL)
    {
        double waveSpeed = sqrt(ground->youngModulus / ground->density);

        sound->groundDamping =
            (float)(ground->density * waveSpeed * PI * radius * radius);
    }

    sound->stiffness = (float)stiffness;
    sound->damping = (float)damping;

    sound->staticFriction = (float)contact_static_friction(ma, mb);
    sound->kineticFriction = (float)contact_kinetic_friction(ma, mb);
    sound->stribeckVelocity = (float)contact_stribeck_velocity(ma, mb);
    sound->roughnessSlope = (float)contact_roughness_slope(ma, mb);
    sound->textureFrequency =
        (float)contact_texture_frequency(ma, mb, contact->slipSpeed);

    /* Centre of the audible part of the texture band. */
    double band = fmin(fmax(0.5 * sound->textureFrequency, DIFFUSE_MIN_FREQUENCY),
                       DIFFUSE_MAX_FREQUENCY);

    sound->diffuseGainA = (float)diffuse_gain(&contact->a, band);
    sound->diffuseGainB = (float)diffuse_gain(&contact->b, band);

    sound->normalForce = (float)load;
    sound->slipSpeed = contact->slipSpeed;

    return true;
}
