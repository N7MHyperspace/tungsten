#include "audio/audio.h"

#include <math.h>
#include <string.h>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

#define AUDIO_SAMPLE_RATE 48000
#define AUDIO_CHANNELS 2
#define AUDIO_BUFFER_FRAMES 512

/* Output sample per pascal at the ear: 1 Pa (94 dB SPL) at -12 dBFS. */
#define LISTENER_SENSITIVITY 0.25f

/* Compressor (stereo-linked RMS): sliding stays audible, slams do not overwhelm. */
#define COMPRESSOR_THRESHOLD 0.03f      /* -30 dBFS */
#define COMPRESSOR_RATIO 4.0f
#define COMPRESSOR_ATTACK_TIME 0.005f   /* s */
#define COMPRESSOR_RELEASE_TIME 0.3f    /* s */

/* Peak limiter: instant attack, slow release, then a soft clip. */
#define LIMITER_THRESHOLD 0.8f
#define LIMITER_RELEASE_TIME 0.2f       /* s */

void audio_master(Audio *audio, float *output, int frames)
{
    for (int i = 0; i < frames; ++i)
    {
        float left = output[2 * i] * LISTENER_SENSITIVITY;
        float right = output[2 * i + 1] * LISTENER_SENSITIVITY;

        float power = 0.5f * (left * left + right * right);
        float coefficient = power > audio->compressorLevel ? audio->compressorAttack
                                                           : audio->compressorRelease;

        audio->compressorLevel += (power - audio->compressorLevel) * coefficient;

        float level = sqrtf(audio->compressorLevel);

        if (level > COMPRESSOR_THRESHOLD)
        {
            float compressed = COMPRESSOR_THRESHOLD * powf(level / COMPRESSOR_THRESHOLD, 1.0f / COMPRESSOR_RATIO);
            float makeup = compressed / level;

            left *= makeup;
            right *= makeup;
        }

        float peak = fmaxf(fabsf(left), fabsf(right));

        audio->limiterEnvelope = fmaxf(peak, audio->limiterEnvelope * audio->limiterRelease);

        float gain = audio->limiterEnvelope > LIMITER_THRESHOLD ? LIMITER_THRESHOLD / audio->limiterEnvelope : 1.0f;

        output[2 * i] = tanhf(left * gain);
        output[2 * i + 1] = tanhf(right * gain);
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

    audio->limiterRelease = expf(-1.0f / (LIMITER_RELEASE_TIME * audio->sampleRate));
    audio->compressorAttack = 1.0f - expf(-1.0f / (COMPRESSOR_ATTACK_TIME * audio->sampleRate));
    audio->compressorRelease = 1.0f - expf(-1.0f / (COMPRESSOR_RELEASE_TIME * audio->sampleRate));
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
