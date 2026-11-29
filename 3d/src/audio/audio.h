#ifndef TUNGSTEN_AUDIO_H
#define TUNGSTEN_AUDIO_H

#include <stdbool.h>

#include <SDL.h>

#include "sound/acoustics.h"

/*
 * Audio output device (stereo, 48 kHz).
 *
 * In the browser, audio only starts after a user gesture and the
 * AudioContext resumes asynchronously; audio_is_running() reports when
 * sound can actually be heard, so the simulation can wait for it.
 *
 * The callback renders the acoustics engine (sound/acoustics.h), then
 * maps pressure at the ears onto the human hearing range (see
 * audio_master). The simulation feeds the engine under audio_lock().
 */

typedef struct
{
    SDL_AudioDeviceID device;
    float sampleRate;
    bool paused;

    Acoustics acoustics;

    /* Hearing range: the pressure mapped to full scale, Pa (adapts upwards to loud sounds). */
    float range;
    float rangeAttack;                  /* per-sample factors          */
    float rangeRelease;

    /* Hearing threshold gate: short-term rms level, Pa^2. */
    float level[2];
    float levelCoefficient;

} Audio;

bool audio_init(Audio *audio);
void audio_destroy(Audio *audio);

/* True once sound is audible (browser: AudioContext "running"). */
bool audio_is_running(const Audio *audio);

/* Asks the browser to resume audio (must follow a user gesture). */
void audio_request_resume(Audio *audio);

/* Pauses output (tab hidden) or resumes it. */
void audio_set_paused(Audio *audio, bool paused);

/* Exclusive access to the engine (the callback runs on another thread). */
Acoustics *audio_lock(Audio *audio);
void audio_unlock(Audio *audio);

/*
 * Pressure at the ears (Pa) -> output samples, in place.
 *
 *   - Linear inside the hearing range: full scale is AUDIO_FULL_SCALE_PA
 *     (100 dB SPL) at maximum system volume, so levels keep their real
 *     ratios (no compression).
 *   - Below the threshold of hearing (20 uPa, 0 dB SPL) nothing is heard.
 *   - Louder than the range: the whole range shifts up within
 *     milliseconds (like the ear's acoustic reflex) and comes back over
 *     seconds (like the recovery of a temporary threshold shift); the
 *     threshold shifts with it, so quiet sounds right after a bang are
 *     not heard either.
 *
 * Exposed for tests.
 */
void audio_master(Audio *audio, float *stereo, int frames);

#endif
