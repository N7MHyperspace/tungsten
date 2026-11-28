#include "audio/audio.h"

#include <string.h>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

#define AUDIO_SAMPLE_RATE 48000
#define AUDIO_CHANNELS 2
#define AUDIO_BUFFER_FRAMES 512

static void audio_callback(void *userdata, Uint8 *stream, int length)
{
    (void)userdata;

    /* Silence until the acoustics engine is connected. */
    memset(stream, 0, (size_t)length);
}

bool audio_init(Audio *audio)
{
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

    audio->device = SDL_OpenAudioDevice(NULL, 0, &desired, &obtained, 0);

    if (audio->device == 0)
    {
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
        return false;
    }

    audio->sampleRate = (float)obtained.freq;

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
