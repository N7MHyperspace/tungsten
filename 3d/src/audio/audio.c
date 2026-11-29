#include "audio/audio.h"

#include <math.h>
#include <string.h>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

#define AUDIO_SAMPLE_RATE 48000
#define AUDIO_CHANNELS 2
#define AUDIO_BUFFER_FRAMES 512

/* Pressure at full scale with the system volume at maximum: 100 dB SPL. */
#define AUDIO_FULL_SCALE_PA 2.0f

/* Threshold of hearing, 0 dB SPL (at 1 kHz). */
#define HEARING_THRESHOLD_PA 20.0e-6f

/* Full scale is reached at this fraction of the range (headroom). */
#define RANGE_HEADROOM 0.9f

#define RANGE_ATTACK_TIME 0.002f        /* s: the range follows a bang this fast  */
#define RANGE_RELEASE_TIME 3.0f         /* s: and recovers this slowly           */
#define LEVEL_TIME 0.01f                /* s: rms window of the threshold gate   */

void audio_master(Audio *audio, float *output, int frames)
{
    for (int i = 0; i < frames; ++i)
    {
        float left = output[2 * i];
        float right = output[2 * i + 1];

        /* Range: rises towards a louder peak fast, relaxes back to full scale slowly. */
        float peak = fmaxf(fabsf(left), fabsf(right)) / RANGE_HEADROOM;

        if (peak > audio->range)
            audio->range += (peak - audio->range) * audio->rangeAttack;
        else
            audio->range = fmaxf(AUDIO_FULL_SCALE_PA, audio->range * audio->rangeRelease);

        /* A peak faster than the attack never exceeds full scale. */
        float range = fmaxf(audio->range, peak * RANGE_HEADROOM);

        /* Threshold gate (shifted with the range): silence below hearing. */
        float threshold = HEARING_THRESHOLD_PA * (range / AUDIO_FULL_SCALE_PA);
        float sample[2] = {left, right};

        for (int c = 0; c < 2; ++c)
        {
            audio->level[c] += (sample[c] * sample[c] - audio->level[c]) * audio->levelCoefficient;

            float rms = sqrtf(audio->level[c]);
            float audible = fminf(fmaxf((rms - threshold) / threshold, 0.0f), 1.0f);

            output[2 * i + c] = fminf(fmaxf(sample[c] * audible / range, -1.0f), 1.0f);
        }
    }
}

static void audio_callback(void *userdata, Uint8 *stream, int length)
{
    Audio *audio = userdata;
    float *output = (float *)stream;
    int frames = length / (int)(sizeof(float) * AUDIO_CHANNELS);

    acoustics_render(&audio->acoustics, output, frames);
    audio_master(audio, output, frames);
}

static void audio_setup_engine(Audio *audio)
{
    acoustics_init(&audio->acoustics, audio->sampleRate);

    audio->range = AUDIO_FULL_SCALE_PA;
    audio->rangeAttack = 1.0f - expf(-1.0f / (RANGE_ATTACK_TIME * audio->sampleRate));
    audio->rangeRelease = expf(-1.0f / (RANGE_RELEASE_TIME * audio->sampleRate));
    audio->levelCoefficient = 1.0f - expf(-1.0f / (LEVEL_TIME * audio->sampleRate));
}

Acoustics *audio_lock(Audio *audio)
{
    if (audio->device != 0)
        SDL_LockAudioDevice(audio->device);

    return &audio->acoustics;
}

void audio_unlock(Audio *audio)
{
    if (audio->device != 0)
        SDL_UnlockAudioDevice(audio->device);
}

bool audio_init(Audio *audio)
{
    memset(audio, 0, sizeof(*audio));

    audio->sampleRate = AUDIO_SAMPLE_RATE;
    audio_setup_engine(audio);

    if (SDL_InitSubSystem(SDL_INIT_AUDIO) != 0)
        return false;

    SDL_AudioSpec desired;
    SDL_AudioSpec obtained;

    SDL_zero(desired);
    SDL_zero(obtained);

    desired.freq = AUDIO_SAMPLE_RATE;
    desired.format = AUDIO_F32SYS;
    desired.channels = AUDIO_CHANNELS;
    desired.samples = AUDIO_BUFFER_FRAMES;
    desired.callback = audio_callback;
    desired.userdata = audio;

    audio->device = SDL_OpenAudioDevice(NULL, 0, &desired, &obtained, 0);

    if (audio->device == 0)
    {
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
        return false;
    }

    audio->sampleRate = (float)obtained.freq;
    audio_setup_engine(audio);

    SDL_PauseAudioDevice(audio->device, 0);

    return true;
}

void audio_destroy(Audio *audio)
{
    if (audio->device != 0)
    {
        SDL_CloseAudioDevice(audio->device);
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }

    memset(audio, 0, sizeof(*audio));
}

bool audio_is_running(const Audio *audio)
{
    if (audio->device == 0)
        return false;

#ifdef __EMSCRIPTEN__
    return emscripten_run_script_int(
        "(Module['SDL2'] && Module['SDL2'].audioContext &&"
        " Module['SDL2'].audioContext.state === 'running') ? 1 : 0") != 0;
#else
    return true;
#endif
}

void audio_request_resume(Audio *audio)
{
    if (audio->device == 0)
        return;

#ifdef __EMSCRIPTEN__
    emscripten_run_script(
        "if (Module['SDL2'] && Module['SDL2'].audioContext &&"
        "    Module['SDL2'].audioContext.state === 'suspended') {"
        "    Module['SDL2'].audioContext.resume();"
        "}");
#endif
}

void audio_set_paused(Audio *audio, bool paused)
{
    if (audio->device == 0 || audio->paused == paused)
        return;

    audio->paused = paused;

    SDL_PauseAudioDevice(audio->device, paused ? 1 : 0);
}
