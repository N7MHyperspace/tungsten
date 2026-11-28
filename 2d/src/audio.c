#include "audio.h"

#include <string.h>
#include <math.h>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

#define AUDIO_SAMPLE_RATE 48000
#define AUDIO_CHANNELS 2
#define AUDIO_BUFFER_FRAMES 512

/*
 * Listener sensitivity: output sample value per pascal at the ear.
 * 0.25 plays a 94 dB SPL sound (1 Pa) at -12 dBFS.
 */
#define LISTENER_SENSITIVITY 0.25f

/*
 * Compressor (stereo-linked, RMS): above the threshold the level
 * grows RATIO times slower, so gentle sliding stays audible while
 * slams do not overwhelm everything.
 */
#define COMPRESSOR_THRESHOLD 0.03f      /* -30 dBFS */
#define COMPRESSOR_RATIO 4.0f
#define COMPRESSOR_ATTACK_TIME 0.005f   /* s */
#define COMPRESSOR_RELEASE_TIME 0.3f    /* s */

/* Peak limiter: instant attack, slow release, then a soft clip. */
#define LIMITER_THRESHOLD 0.8f
#define LIMITER_RELEASE_TIME 0.2f       /* s */

static void audio_callback(void *userdata, Uint8 *stream, int length)
{
    Audio *audio = userdata;

    float *output = (float *)stream;

    int frames = length / (int)(sizeof(float) * AUDIO_CHANNELS);

    acoustics_render(&audio->acoustics, output, frames);

    for (int i = 0; i < frames; ++i)
    {
        float left = output[2 * i] * LISTENER_SENSITIVITY;
        float right = output[2 * i + 1] * LISTENER_SENSITIVITY;

        /* Compressor: gain from the smoothed RMS level. */
        float power = 0.5f * (left * left + right * right);
        float coefficient = power > audio->compressorLevel
            ? audio->compressorAttack
            : audio->compressorRelease;

        audio->compressorLevel += (power - audio->compressorLevel) * coefficient;

        float level = sqrtf(audio->compressorLevel);

        if (level > COMPRESSOR_THRESHOLD)
        {
            float compressed = COMPRESSOR_THRESHOLD *
                powf(level / COMPRESSOR_THRESHOLD, 1.0f / COMPRESSOR_RATIO);

            float makeup = compressed / level;

            left *= makeup;
            right *= makeup;
        }

        float peak = fmaxf(fabsf(left), fabsf(right));

        audio->limiterEnvelope = fmaxf(peak, audio->limiterEnvelope * audio->limiterRelease);

        float gain = audio->limiterEnvelope > LIMITER_THRESHOLD
            ? LIMITER_THRESHOLD / audio->limiterEnvelope
            : 1.0f;

        output[2 * i] = tanhf(left * gain);
        output[2 * i + 1] = tanhf(right * gain);
    }
}

bool audio_init(Audio *audio)
{
    if (audio == NULL)
        return false;

    memset(audio, 0, sizeof(*audio));

    audio->sampleRate = AUDIO_SAMPLE_RATE;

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

    /* allowed_changes = 0: SDL converts to the hardware format for us. */
    audio->device = SDL_OpenAudioDevice(NULL, 0, &desired, &obtained, 0);

    if (audio->device == 0)
    {
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
        return false;
    }

    audio->sampleRate = (float)obtained.freq;

    acoustics_init(&audio->acoustics, audio->sampleRate);

    audio->limiterRelease =
        expf(-1.0f / (LIMITER_RELEASE_TIME * audio->sampleRate));
    audio->compressorAttack =
        1.0f - expf(-1.0f / (COMPRESSOR_ATTACK_TIME * audio->sampleRate));
    audio->compressorRelease =
        1.0f - expf(-1.0f / (COMPRESSOR_RELEASE_TIME * audio->sampleRate));

    SDL_PauseAudioDevice(audio->device, 0);

    return true;
}

float audio_get_sample_rate(const Audio *audio)
{
    return audio->sampleRate;
}

void audio_resume(Audio *audio)
{
    if (audio == NULL || audio->device == 0)
        return;

#ifdef __EMSCRIPTEN__
    /* EM_ASM needs GNU extensions; this works in strict C17. */
    emscripten_run_script(
        "var sdl2 = Module['SDL2'];"
        "if (sdl2 && sdl2.audioContext &&"
        "    sdl2.audioContext.state === 'suspended') {"
        "    sdl2.audioContext.resume();"
        "}"
    );
#endif
}

Acoustics *audio_lock(Audio *audio)
{
    if (audio == NULL || audio->device == 0)
        return NULL;

    SDL_LockAudioDevice(audio->device);

    return &audio->acoustics;
}

void audio_unlock(Audio *audio)
{
    if (audio == NULL || audio->device == 0)
        return;

    SDL_UnlockAudioDevice(audio->device);
}

void audio_destroy(Audio *audio)
{
    if (audio == NULL)
        return;

    if (audio->device != 0)
    {
        SDL_CloseAudioDevice(audio->device);
        audio->device = 0;

        SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }
}
