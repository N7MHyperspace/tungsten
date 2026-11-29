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
 * converts pressure at the ears to samples with a compressor and a
 * peak limiter. The simulation feeds the engine under audio_lock().
 */

typedef struct
{
    SDL_AudioDeviceID device;
    float sampleRate;
    bool paused;

    Acoustics acoustics;

    float compressorLevel;              /* mean square, smoothed       */
    float compressorAttack;
    float compressorRelease;
    float limiterEnvelope;
    float limiterRelease;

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
 * Pressure at the ears (Pa) -> output samples, in place: the
 * listener's sensitivity, compressor and limiter. Exposed for tests.
 */
void audio_master(Audio *audio, float *stereo, int frames);

#endif
