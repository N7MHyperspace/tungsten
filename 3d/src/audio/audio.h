#ifndef TUNGSTEN_AUDIO_H
#define TUNGSTEN_AUDIO_H

#include <stdbool.h>

#include <SDL.h>

/*
 * Audio output device (stereo, 48 kHz).
 *
 * In the browser, audio only starts after a user gesture and the
 * AudioContext resumes asynchronously; audio_is_running() reports when
 * sound can actually be heard, so the simulation can wait for it.
 *
 * The sound engine itself (physics-coupled acoustics) plugs into the
 * callback in a later phase; until then the device plays silence.
 */

typedef struct
{
    SDL_AudioDeviceID device;
    float sampleRate;
    bool paused;

} Audio;

bool audio_init(Audio *audio);
void audio_destroy(Audio *audio);

/* True once sound is audible (browser: AudioContext "running"). */
bool audio_is_running(const Audio *audio);

/* Asks the browser to resume audio (must follow a user gesture). */
void audio_request_resume(Audio *audio);

/* Pauses output (tab hidden) or resumes it. */
void audio_set_paused(Audio *audio, bool paused);

#endif
