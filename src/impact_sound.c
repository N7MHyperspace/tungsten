#include "impact_sound.h"

#include <math.h>
#include <string.h>

#include "contact.h"
#include "vibration.h"

#define PI 3.14159265358979323846

/*
 * Fraction of the impact's kinetic energy (centre-of-mass frame)
 * converted into structural vibration. Measured values for solid
 * bodies are typically a few percent.
 */
#define VIBRATION_ENERGY_FRACTION 0.03

#define AIR_DENSITY 1.2                 /* kg/m3 */
#define SPEED_OF_SOUND_AIR 343.0        /* m/s   */

#define MAX_AUDIBLE_FREQUENCY 18000.0   /* Hz */

float sound_max_frequency(float sampleRate)
{
    /* Keep modes well below Nyquist so the integrator stays accurate. */
    return (float)fmin(MAX_AUDIBLE_FREQUENCY, 0.35 * sampleRate);
}

/*
 * Magnitude spectrum of a half-sine force pulse of duration tau,
 * normalized to 1 at 0 Hz. Short (stiff) contacts excite high modes,
 * long (soft) contacts only low ones.
 */
static double contact_spectrum(double frequency, double tau)
{
    double x = 2.0 * frequency * tau;
    double denominator = 1.0 - x * x;

    if (fabs(denominator) < 1.0e-6)
        return PI / 4.0;

    return fabs(cos(PI * frequency * tau) / denominator);
}

bool impact_sound_build(
    const ImpactDescription *impact,
    float sampleRate,
    SoundImpact *sound
)
{
    if (impact == NULL || sound == NULL ||
        impact->material == NULL || impact->otherMaterial == NULL ||
        impact->mass <= 0.0f || sampleRate <= 0.0f)
    {
        return false;
    }

    memset(sound, 0, sizeof(*sound));

    sound->key = impact->key;

    const Material *self = impact->material;
    const Material *other = impact->otherMaterial;

    double speed = impact->speed;
    double mass = impact->mass;

    /* Effective (reduced) mass: an immovable partner counts as infinite. */
    double reducedMass = impact->otherMass > 0.0f
        ? mass * impact->otherMass / (mass + impact->otherMass)
        : mass;

    double tau = contact_duration(self, other, speed);
    double restitution = contact_restitution(self, other, speed);

    /* Vibration energy received by this body. */
    double energy =
        VIBRATION_ENERGY_FRACTION * 0.5 * reducedMass * speed * speed *
        contact_energy_share(self, other);

    VibrationDrive drive = {
        .material = self,
        .width = impact->width,
        .height = impact->height,
        .mass = impact->mass,
        .radiatingArea = impact->radiatingArea,
        .pointX = impact->hitX,
        .pointY = impact->hitY,
        .directionX = impact->forceX,
        .directionY = impact->forceY
    };

    VibrationModes modes;

    vibration_modes_build(&drive, sound_max_frequency(sampleRate), &modes);

    /*
     * An impulse J excites mode n with velocity J * c_n * G_n / m_n,
     * i.e. energy proportional to (c_n G_n)^2 / m_n. Distribute the
     * energy budget with those weights.
     */
    double weights[VIBRATION_MAX_MODES];
    double totalWeight = 0.0;

    for (int i = 0; i < modes.count; ++i)
    {
        const VibrationMode *mode = &modes.modes[i];

        double drive = mode->coupling * contact_spectrum(mode->frequency, tau);

        weights[i] = drive * drive / mode->modalMass;
        totalWeight += weights[i];
    }

    bool audible = false;

    for (int i = 0; i < modes.count && i < SOUND_MAX_MODES; ++i)
    {
        if (totalWeight <= 0.0)
            break;

        const VibrationMode *mode = &modes.modes[i];

        double modeEnergy = energy * weights[i] / totalWeight;
        double velocity = sqrt(2.0 * modeEnergy / mode->modalMass);

        /* The kick follows the force: its sign is the coupling's sign. */
        sound->velocityKick[i] =
            (float)(mode->coupling >= 0.0f ? velocity : -velocity);

        if (velocity > 1.0e-7)
            audible = true;
    }

    /*
     * Rigid-body acceleration noise. The body's velocity changes by
     * dv = (1 + e) * m* * v / m within tau. A face of area S moving
     * that abruptly radiates at most a plane wave rho c dv, spread
     * like the vibration (same sqrt(sigma S / 4 pi) law) and limited
     * by the radiation efficiency at the pulse's frequency 1/(2 tau).
     */
    double velocityChange = (1.0 + restitution) * reducedMass * speed / mass;

    double radius = sqrt(impact->radiatingArea / PI);
    double ka = 2.0 * PI * (0.5 / tau) / SPEED_OF_SOUND_AIR * radius;
    double efficiency = ka * ka / (1.0 + ka * ka);

    sound->pulseDuration = (float)tau;
    sound->pulseStrength = (float)(
        AIR_DENSITY * SPEED_OF_SOUND_AIR * velocityChange *
        sqrt(efficiency * impact->radiatingArea / (4.0 * PI)));

    return audible || sound->pulseStrength > 0.0f;
}
