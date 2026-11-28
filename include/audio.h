#ifndef AUDIO_H
#define AUDIO_H

#include <SDL.h>
#include <stdbool.h>

#include "acoustics.h"

/*
 * SDL audio output of the scene's acoustic simulation.
 *
 * The audio callback renders the acoustics engine (pressure at the
 * listener's ears, in pascals) and converts it to samples like a
 * recorder: a fixed sensitivity, a compressor (the scene spans about
 * 45 dB SPL for gentle sliding to 140 dB for a steel slam, far more
 * than a loudspeaker can play), then a peak limiter so nothing clips.
 * Stereo, 48 kHz.
 *
 * The main thread changes the simulation only between audio_lock()
 * and audio_unlock().
 */

typedef struct
{
    SDL_AudioDeviceID device;

    float sampleRate;

    /* Large (delay lines): keep Audio in static storage. */
    Acoustics acoustics;

    float compressorLevel;              /* mean square, smoothed       */
    float compressorAttack;
    float compressorRelease;

    float limiterEnvelope;
    float limiterRelease;

} Audio;

bool audio_init(Audio *audio);
void audio_destroy(Audio *audio);

float audio_get_sample_rate(const Audio *audio);

/*
 * Browsers keep audio suspended until a user gesture.
 * Call this after a click; it is a no-op on native platforms.
 */
void audio_resume(Audio *audio);

/* Exclusive access to the simulation; NULL when audio is unavailable. */
Acoustics *audio_lock(Audio *audio);
void audio_unlock(Audio *audio);

#endif
