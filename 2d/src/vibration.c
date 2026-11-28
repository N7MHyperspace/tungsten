#include "vibration.h"

#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846

/*
 * Free-free beam eigenvalues (beta_n * L), first six bending modes.
 * f_n = (beta_n L)^2 / (2 pi L^2) * h * sqrt(E / (12 rho))
 */
static const double BEAM_BETA_L[] = {
    4.730040745, 7.853204624, 10.995607838,
    14.137165491, 17.278759657, 20.420352245
};

#define BEAM_MODE_COUNT (int)(sizeof(BEAM_BETA_L) / sizeof(BEAM_BETA_L[0]))

/* Free-free rod: f_n = n * c / (2 L), c = sqrt(E / rho). */
#define ROD_MODE_COUNT 4

/* Air and radiation damping, added to the internal damping. */
#define AIR_DAMPING 2.0                 /* 1/s */

#define SPEED_OF_SOUND_AIR 343.0        /* m/s   */
#define AIR_DENSITY 1.2                 /* kg/m3 */
#define MIN_AUDIBLE_FREQUENCY 20.0      /* Hz  */

static double clampd(double value, double minimum, double maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;

    return value;
}

/*
 * Free-free beam mode shape at normalized position u in [0, 1],
 * scaled so that |shape| = 1 at the free ends (mean square 1/4).
 */
static double beam_mode_shape(int mode, double u)
{
    double betaL = BEAM_BETA_L[mode];

    double sigma = (cosh(betaL) - cos(betaL)) /
                   (sinh(betaL) - sin(betaL));

    double x = betaL * clampd(u, 0.0, 1.0);

    return 0.5 * (cosh(x) + cos(x) - sigma * (sinh(x) + sin(x)));
}

/* Free-free rod mode shape: cos(n pi u), mean square 1/2. */
static double rod_mode_shape(int n, double u)
{
    return cos(n * PI * clampd(u, 0.0, 1.0));
}

/*
 * Radiation efficiency of a compact body of equivalent radius a:
 * (ka)^2 / (1 + (ka)^2). Small bodies radiate low frequencies poorly.
 */
static double radiation_efficiency(double frequency, double radius)
{
    double ka = 2.0 * PI * frequency / SPEED_OF_SOUND_AIR * radius;

    return ka * ka / (1.0 + ka * ka);
}

/*
 * Radiated sound. A surface S vibrating with rms velocity v and
 * radiation efficiency sigma radiates the power W = rho c sigma S v^2;
 * spread over a sphere, the far-field pressure is
 *   p_rms(r) = rho c sqrt(sigma S / (4 pi)) v_rms / r.
 * `radiation` is p * r per unit modal velocity (v_rms = shape_rms * u).
 *
 * Reciprocity gives the reverse path: a sound wave of pressure p on
 * the face drives the mode with the generalized force
 *   p * S * shape_rms * min(1, k a)
 * (a free body is only pushed by pressure differences across it, so
 * wavelengths much larger than the body barely move it).
 */
static void add_mode(
    VibrationModes *modes,
    const VibrationDrive *drive,
    double frequency,
    double modalMass,
    double coupling,
    double rmsShape
)
{
    if (modes->count >= VIBRATION_MAX_MODES)
        return;

    const Material *material = drive->material;

    double area = drive->radiatingArea;
    double radius = sqrt(area / PI);
    double efficiency = radiation_efficiency(frequency, radius);
    double ka = 2.0 * PI * frequency / SPEED_OF_SOUND_AIR * radius;

    VibrationMode *mode = &modes->modes[modes->count++];

    mode->frequency = (float)frequency;
    mode->decay = (float)(PI * frequency * material->lossFactor + AIR_DAMPING);
    mode->modalMass = (float)modalMass;
    mode->coupling = (float)coupling;
    mode->radiation = (float)(AIR_DENSITY * SPEED_OF_SOUND_AIR *
                              sqrt(efficiency * area / (4.0 * PI)) * rmsShape);
    mode->airCoupling = (float)(rmsShape * fmin(1.0, ka));
}

/*
 * Modes of one axis: bending across it and stretching along it.
 *
 * length:        size along the axis, m
 * thickness:     the other size, m
 * u:             drive position along the axis, 0..1
 * across, along: force components across / along the axis
 */
static void add_axis_modes(
    VibrationModes *modes,
    const VibrationDrive *drive,
    double length,
    double thickness,
    double u,
    double across,
    double along,
    double maxFrequency
)
{
    const Material *material = drive->material;

    double mass = drive->mass;

    /* Bending: modal mass M/4 with this shape normalization. */
    double bendingSpeed =
        sqrt(material->youngModulus / (12.0 * material->density));

    for (int n = 0; n < BEAM_MODE_COUNT; ++n)
    {
        double betaL = BEAM_BETA_L[n];

        double frequency =
            betaL * betaL / (2.0 * PI * length * length) *
            thickness * bendingSpeed;

        if (frequency > maxFrequency)
            break;

        if (frequency < MIN_AUDIBLE_FREQUENCY)
            continue;

        add_mode(modes, drive, frequency, mass / 4.0,
                 beam_mode_shape(n, u) * across, 0.5);
    }

    /* Longitudinal: modal mass M/2. */
    double rodSpeed = sqrt(material->youngModulus / material->density);

    for (int n = 1; n <= ROD_MODE_COUNT; ++n)
    {
        double frequency = n * rodSpeed / (2.0 * length);

        if (frequency > maxFrequency)
            break;

        if (frequency < MIN_AUDIBLE_FREQUENCY)
            continue;

        add_mode(modes, drive, frequency, mass / 2.0,
                 rod_mode_shape(n, u) * along, 0.7071);
    }
}

void vibration_modes_build(
    const VibrationDrive *drive,
    float maxFrequency,
    VibrationModes *modes
)
{
    memset(modes, 0, sizeof(*modes));

    if (drive == NULL || drive->material == NULL ||
        drive->width <= 0.0f || drive->height <= 0.0f ||
        drive->mass <= 0.0f || drive->radiatingArea <= 0.0f)
    {
        return;
    }

    double length = hypot(drive->directionX, drive->directionY);
    double dx = length > 0.0 ? drive->directionX / length : 0.0;
    double dy = length > 0.0 ? drive->directionY / length : 0.0;

    /* Axis x: bent by force along y, stretched by force along x. */
    add_axis_modes(modes, drive,
                   drive->width, drive->height,
                   drive->pointX / drive->width + 0.5,
                   dy, dx, maxFrequency);

    /* Axis y: bent by force along x, stretched by force along y. */
    add_axis_modes(modes, drive,
                   drive->height, drive->width,
                   drive->pointY / drive->height + 0.5,
                   dx, dy, maxFrequency);
}

void vibration_sound_body(
    const VibrationDrive *drive,
    float maxFrequency,
    SoundBody *body
)
{
    VibrationModes modes;

    vibration_modes_build(drive, maxFrequency, &modes);

    int count = modes.count < SOUND_MAX_MODES ? modes.count : SOUND_MAX_MODES;

    for (int i = 0; i < count; ++i)
    {
        body->frequency[i] = modes.modes[i].frequency;
        body->decay[i] = modes.modes[i].decay;
        body->modalMass[i] = modes.modes[i].modalMass;
        body->radiation[i] = modes.modes[i].radiation;
        body->airCoupling[i] = modes.modes[i].airCoupling;
    }

    body->modeCount = count;
    body->radiatingArea = drive->radiatingArea;
}
