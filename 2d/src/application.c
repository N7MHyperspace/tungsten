#include <SDL.h>
#include <stdbool.h>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#include <emscripten/html5.h>
#endif

#include "application.h"
#include "physics.h"
#include "scene.h"
#include "renderer.h"
#include "audio.h"
#include "contact_sound.h"
#include "impact_sound.h"
#include "vibration.h"
#include "input.h"

#define FIXED_TIMESTEP (1.0 / 60.0)
#define MAX_FRAME_TIME 0.1
/* Most impacts turned into sounds per physics step. */
#define MAX_IMPACTS_PER_STEP 32

/*
 * The listener stands centred in front of the scene, far enough to
 * see all of it (about 53 degrees vertically for the 5 m height).
 */
#define LISTENER_DISTANCE 5.0f          /* m */

#define DEFAULT_WIDTH 400
#define DEFAULT_HEIGHT 600

#ifdef __EMSCRIPTEN__
#define CANVAS_SELECTOR "#canvas"
#endif

typedef struct
{
    Physics physics;
    Scene scene;
    Renderer renderer;
    Audio audio;
    Input input;

    bool initialized;
    bool audioAvailable;

    Uint64 previousCounter;
    double accumulator;

} Application;

static Application application;

/*
 * Size the application should have: the space the page gives the
 * canvas in the browser, a fixed default window natively.
 */
static void application_get_target_size(int *width, int *height)
{
    *width = DEFAULT_WIDTH;
    *height = DEFAULT_HEIGHT;

#ifdef __EMSCRIPTEN__
    double cssWidth = 0.0;
    double cssHeight = 0.0;

    if (emscripten_get_element_css_size(
            CANVAS_SELECTOR, &cssWidth, &cssHeight) == EMSCRIPTEN_RESULT_SUCCESS &&
        cssWidth >= 1.0 && cssHeight >= 1.0)
    {
        *width = (int)cssWidth;
        *height = (int)cssHeight;
    }
#endif
}

#ifdef __EMSCRIPTEN__

/* The browser window changed size: resize the canvas to match. */
static EM_BOOL application_on_browser_resize(
    int eventType,
    const EmscriptenUiEvent *uiEvent,
    void *userData
)
{
    (void)eventType;
    (void)uiEvent;

    Application *app = userData;

    int width;
    int height;

    application_get_target_size(&width, &height);
    renderer_set_size(&app->renderer, width, height);

    return EM_FALSE;
}

#endif

/*
 * Input -> scene wiring. The input module only reports pointer
 * events; the application decides that they drag rectangles.
 */
static void application_on_pointer_down(void *context, float x, float y)
{
    Application *app = context;

    scene_begin_drag(&app->scene, x, y);
}

static void application_on_pointer_move(void *context, float x, float y)
{
    Application *app = context;

    scene_update_drag(&app->scene, x, y);
}

static void application_on_pointer_up(void *context, float x, float y)
{
    (void)x;
    (void)y;

    Application *app = context;

    scene_end_drag(&app->scene);
}

/*
 * The sound pipeline, once per physics step:
 *
 *   scene bodies   -> vibration model -> acoustic bodies (move/create)
 *   physics hits   -> impact model    -> modal velocity kicks
 *   contacts       -> contact model   -> coupling springs + friction
 *
 * Everything is computed here, then handed to the acoustics engine
 * in one short locked section.
 */
static void application_update_sound(Application *app)
{
    if (!app->audioAvailable)
        return;

    float sampleRate = audio_get_sample_rate(&app->audio);
    float maxFrequency = sound_max_frequency(sampleRate);

    /* Bodies */
    SceneBody sceneBodies[ACOUSTICS_MAX_BODIES];
    static SoundBody soundBodies[ACOUSTICS_MAX_BODIES];

    int bodyCount = scene_describe_bodies(
        &app->scene, sceneBodies, ACOUSTICS_MAX_BODIES);

    for (int i = 0; i < bodyCount; ++i)
    {
        const SceneBody *body = &sceneBodies[i];

        VibrationDrive drive = {
            .material = body->material,
            .width = body->width,
            .height = body->height,
            .mass = body->mass,
            .radiatingArea = body->radiatingArea
        };

        vibration_sound_body(&drive, maxFrequency, &soundBodies[i]);

        soundBodies[i].key = body->key;
        soundBodies[i].x = body->x;
        soundBodies[i].y = body->y;
    }

    /* Impacts */
    const PhysicsHit *hits;
    int hitCount = physics_get_hits(&app->physics, &hits);

    ImpactDescription impacts[MAX_IMPACTS_PER_STEP];
    static SoundImpact soundImpacts[MAX_IMPACTS_PER_STEP];
    int impactCount = 0;

    if (hitCount > 0)
    {
        int described = scene_describe_impacts(
            &app->scene, hits, hitCount, impacts, MAX_IMPACTS_PER_STEP);

        for (int i = 0; i < described; ++i)
        {
            if (impact_sound_build(&impacts[i], sampleRate,
                                   &soundImpacts[impactCount]))
            {
                impactCount++;
            }
        }
    }

    /* Persistent contacts */
    const PhysicsContact *contacts;
    int contactCount = physics_get_contacts(&app->physics, &contacts);

    static ContactDescription contactDescriptions[ACOUSTICS_MAX_CONTACTS];
    static SoundContact soundContacts[ACOUSTICS_MAX_CONTACTS];
    int soundContactCount = 0;

    int described = scene_describe_contacts(
        &app->scene, contacts, contactCount,
        contactDescriptions, ACOUSTICS_MAX_CONTACTS);

    for (int i = 0; i < described; ++i)
    {
        if (contact_sound_build(&contactDescriptions[i], sampleRate,
                                &soundContacts[soundContactCount]))
        {
            soundContactCount++;
        }
    }

    /* Room and listener follow the window. */
    float roomWidth = physics_get_world_width(&app->physics);
    const Material *walls = scene_get_boundary_material(&app->scene);

    Acoustics *acoustics = audio_lock(&app->audio);

    if (acoustics == NULL)
        return;

    acoustics_set_room(acoustics, roomWidth, PHYSICS_WORLD_HEIGHT,
                       walls->acousticAbsorption);

    acoustics_set_listener(acoustics, roomWidth * 0.5f,
                           PHYSICS_WORLD_HEIGHT * 0.5f, LISTENER_DISTANCE);

    acoustics_begin_step(acoustics);

    for (int i = 0; i < bodyCount; ++i)
        acoustics_update_body(acoustics, &soundBodies[i]);

    for (int i = 0; i < soundContactCount; ++i)
        acoustics_update_contact(acoustics, &soundContacts[i]);

    for (int i = 0; i < impactCount; ++i)
        acoustics_impact(acoustics, &soundImpacts[i]);

    acoustics_end_step(acoustics);

    audio_unlock(&app->audio);
}

/* Keeps the physics world matched to the current window size. */
static void application_sync_size(Application *app)
{
    int width;
    int height;

    renderer_get_size(&app->renderer, &width, &height);

    if (physics_resize(&app->physics, width, height))
        scene_on_resize(&app->scene);
}

static bool application_init(Application *app)
{
    if (SDL_Init(SDL_INIT_VIDEO) != 0)
        return false;

    /* Set immediately so a partial initialization is cleaned up. */
    app->initialized = true;

    int width;
    int height;

    application_get_target_size(&width, &height);

    if (!physics_init(&app->physics, width, height))
        return false;

    if (!scene_init(&app->scene, &app->physics))
        return false;

    if (!renderer_init(&app->renderer, width, height))
        return false;

#ifdef __EMSCRIPTEN__
    emscripten_set_resize_callback(
        EMSCRIPTEN_EVENT_TARGET_WINDOW,
        app,
        EM_FALSE,
        application_on_browser_resize
    );
#endif

    /* Audio is optional: the simulation still runs without it. */
    app->audioAvailable = audio_init(&app->audio);

    if (!app->audioAvailable)
        SDL_Log("Audio unavailable: %s", SDL_GetError());

    input_init(&app->input, (InputHandler){
        .context = app,
        .pointer_down = application_on_pointer_down,
        .pointer_move = application_on_pointer_move,
        .pointer_up = application_on_pointer_up
    });

    app->previousCounter = SDL_GetPerformanceCounter();
    app->accumulator = 0.0;

    return true;
}

static void application_update(Application *app)
{
    Uint64 currentCounter = SDL_GetPerformanceCounter();
    double frequency = (double)SDL_GetPerformanceFrequency();

    double deltaTime =
        (double)(currentCounter - app->previousCounter) / frequency;

    app->previousCounter = currentCounter;

    /*
     * Avoid an enormous simulation catch-up after
     * the browser tab has been suspended.
     */
    if (deltaTime > MAX_FRAME_TIME)
        deltaTime = MAX_FRAME_TIME;

    app->accumulator += deltaTime;

    input_process(&app->input);

    application_sync_size(app);

    if (app->input.pointerPressed && app->audioAvailable)
        audio_resume(&app->audio);

    while (app->accumulator >= FIXED_TIMESTEP)
    {
        physics_step(&app->physics, (float)FIXED_TIMESTEP);

        application_update_sound(app);

        app->accumulator -= FIXED_TIMESTEP;
    }

    scene_draw(&app->scene, &app->renderer);
}

static void application_shutdown(Application *app)
{
    if (!app->initialized)
        return;

    if (app->audioAvailable)
        audio_destroy(&app->audio);

    renderer_destroy(&app->renderer);
    scene_destroy(&app->scene);
    physics_destroy(&app->physics);

    SDL_Quit();

    app->initialized = false;
}

#ifdef __EMSCRIPTEN__

static void application_frame(void)
{
    if (!application.input.running)
    {
        application_shutdown(&application);
        emscripten_cancel_main_loop();
        return;
    }

    application_update(&application);
}

#endif

int application_run(void)
{
#ifdef __EMSCRIPTEN__

    /*
     * Emscripten owns the browser event loop: never use a blocking
     * while loop in WebAssembly.
     *
     * The loop is registered BEFORE initialization because creating the
     * SDL renderer sets the loop's timing (requestAnimationFrame for
     * vsync), which requires an existing main loop. With
     * simulate_infinite_loop = 0 this call returns immediately; the
     * first frame runs only after main() has finished initializing.
     */
    emscripten_set_main_loop(application_frame, 0, 0);

    if (!application_init(&application))
    {
        SDL_Log("Application initialization failed: %s", SDL_GetError());
        emscripten_cancel_main_loop();
        application_shutdown(&application);
        return 1;
    }

    /* main() returns; the runtime stays alive for the main loop. */
    return 0;

#else

    if (!application_init(&application))
    {
        SDL_Log("Application initialization failed: %s", SDL_GetError());
        application_shutdown(&application);
        return 1;
    }

    while (application.input.running)
        application_update(&application);

    application_shutdown(&application);

    return 0;

#endif
}
