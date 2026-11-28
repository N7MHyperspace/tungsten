#include "app/app.h"

#include <SDL.h>
#include <stdbool.h>
#include <string.h>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#include <emscripten/html5.h>
#endif

#include "audio/audio.h"
#include "core/math3d.h"
#include "input/input.h"
#include "platform/gl.h"
#include "render/mesh.h"
#include "render/renderer.h"
#include "view/camera.h"
#include "world/room.h"

#define DEFAULT_WIDTH 1280
#define DEFAULT_HEIGHT 720

/* Simulation: fixed step; never catch up more than this per frame. */
#define FIXED_TIMESTEP (1.0 / 120.0)
#define MAX_FRAME_TIME 0.1

/* Browser: start without sound if audio does not run within this time. */
#define AUDIO_START_TIMEOUT 3.0

#ifdef __EMSCRIPTEN__
#define CANVAS_SELECTOR "#canvas"
#endif

typedef enum
{
    APP_STARTING,
    APP_RUNNING,
    APP_PAUSED

} AppState;

typedef struct
{
    AppState state;
    bool initialized;
    bool quit;

    SDL_Window *window;
    SDL_GLContext context;

    Renderer renderer;
    Audio audio;
    bool audioAvailable;
    Input input;
    Camera camera;
    Room room;

    Mesh roomMesh;
    Mesh propsMesh;

    Uint64 previousCounter;
    double accumulator;
    double simulationTime;

    /* Browser start gate. */
    bool startRequested;
    double startRequestTime;

} App;

static App app;

/* ---------------------------------------------------------------- */
/* Page status (browser overlay)                                      */
/* ---------------------------------------------------------------- */

static void page_status(const char *status)
{
#ifdef __EMSCRIPTEN__
    char script[128];

    SDL_snprintf(script, sizeof(script),
                 "if (window.tungsten) window.tungsten.setStatus('%s');", status);
    emscripten_run_script(script);
#else
    (void)status;
#endif
}

static double seconds_now(void)
{
    return (double)SDL_GetPerformanceCounter() / (double)SDL_GetPerformanceFrequency();
}

/* ---------------------------------------------------------------- */
/* Window size                                                        */
/* ---------------------------------------------------------------- */

static void target_size(int *width, int *height)
{
    *width = DEFAULT_WIDTH;
    *height = DEFAULT_HEIGHT;

#ifdef __EMSCRIPTEN__
    double cssWidth = 0.0;
    double cssHeight = 0.0;

    if (emscripten_get_element_css_size(CANVAS_SELECTOR, &cssWidth, &cssHeight) ==
            EMSCRIPTEN_RESULT_SUCCESS &&
        cssWidth >= 1.0 && cssHeight >= 1.0)
    {
        *width = (int)cssWidth;
        *height = (int)cssHeight;
    }
#endif
}

static void sync_size(void)
{
#ifdef __EMSCRIPTEN__
    int width;
    int height;

    target_size(&width, &height);

    int current[2];

    SDL_GetWindowSize(app.window, &current[0], &current[1]);

    if (current[0] != width || current[1] != height)
        SDL_SetWindowSize(app.window, width, height);
#endif

    int drawableWidth;
    int drawableHeight;

    SDL_GL_GetDrawableSize(app.window, &drawableWidth, &drawableHeight);

    if (drawableWidth != app.renderer.width || drawableHeight != app.renderer.height)
        renderer_resize(&app.renderer, drawableWidth, drawableHeight);
}

/* ---------------------------------------------------------------- */
/* Lifecycle                                                          */
/* ---------------------------------------------------------------- */

static void enter_running(void)
{
    app.state = APP_RUNNING;

    /* Start the clock now: time spent waiting is not simulated. */
    app.previousCounter = SDL_GetPerformanceCounter();
    app.accumulator = 0.0;

    if (app.audioAvailable)
        audio_set_paused(&app.audio, false);

    page_status("running");
}

static void pause_app(void)
{
    if (app.state != APP_RUNNING)
        return;

    app.state = APP_PAUSED;

    input_release(&app.input);

    if (app.audioAvailable)
        audio_set_paused(&app.audio, true);

    page_status("paused");
}

static void resume_app(void)
{
    if (app.state != APP_PAUSED)
        return;

    enter_running();
}

#ifdef __EMSCRIPTEN__

static EM_BOOL on_visibility_change(
    int eventType,
    const EmscriptenVisibilityChangeEvent *event,
    void *userData
)
{
    (void)eventType;
    (void)userData;

    if (event->hidden)
        pause_app();
    else
        resume_app();

    return EM_FALSE;
}

static EM_BOOL on_browser_resize(int eventType, const EmscriptenUiEvent *event, void *userData)
{
    (void)eventType;
    (void)event;
    (void)userData;

    sync_size();

    return EM_FALSE;
}

/* The page sets Module.tungstenStartRequested when the user clicks. */
static bool start_clicked(void)
{
    return emscripten_run_script_int("Module.tungstenStartRequested ? 1 : 0") != 0;
}

#endif

/* Waits for the click and for audio to run, then starts. */
static void update_starting(void)
{
#ifdef __EMSCRIPTEN__
    if (!app.startRequested)
    {
        if (!start_clicked())
            return;

        app.startRequested = true;
        app.startRequestTime = seconds_now();

        if (app.audioAvailable)
            audio_request_resume(&app.audio);

        page_status("starting");
    }

    bool audioReady = !app.audioAvailable || audio_is_running(&app.audio);
    bool timedOut = seconds_now() - app.startRequestTime > AUDIO_START_TIMEOUT;

    if (!audioReady && !timedOut)
        return;

    if (!audioReady)
        SDL_Log("Audio did not start; running without sound.");
#endif

    enter_running();
}

/* ---------------------------------------------------------------- */
/* Scene (placeholders until the physics library arrives)             */
/* ---------------------------------------------------------------- */

typedef struct
{
    Vec3 center;
    Vec3 size;
    Vec3 color;

} PropDefinition;

static const PropDefinition PROPS[] = {
    {{-2.0f, 0.60f, -2.5f}, {0.50f, 1.20f, 0.50f}, {0.03f, 0.35f, 0.27f}}, /* wood     */
    {{ 1.5f, 0.175f,-2.0f}, {1.00f, 0.35f, 0.60f}, {0.82f, 0.55f, 0.15f}}, /* aluminum */
    {{ 0.0f, 0.40f, -3.5f}, {0.80f, 0.80f, 0.80f}, {0.79f, 0.04f, 0.06f}}, /* rubber   */
    {{-0.5f, 0.25f, -1.0f}, {1.40f, 0.50f, 0.50f}, {0.06f, 0.20f, 0.34f}}, /* steel    */
    {{ 2.5f, 0.30f, -3.5f}, {0.60f, 0.60f, 0.60f}, {0.91f, 0.36f, 0.12f}}, /* plastic  */
    {{ 0.8f, 0.225f,-0.5f}, {0.30f, 0.45f, 0.30f}, {0.33f, 0.11f, 0.78f}}, /* glass    */
};

static bool build_scene(void)
{
    room_init_default(&app.room);

    MeshBuilder builder;

    mesh_builder_init(&builder);

    room_build_mesh(&app.room, &builder);
    mesh_upload(&app.roomMesh, &builder);

    mesh_builder_clear(&builder);

    for (size_t i = 0; i < sizeof(PROPS) / sizeof(PROPS[0]); ++i)
    {
        mesh_builder_add_box(&builder, PROPS[i].center,
                             vec3_scale(PROPS[i].size, 0.5f), PROPS[i].color);
    }

    mesh_upload(&app.propsMesh, &builder);

    mesh_builder_free(&builder);

    /* Standing near the back wall, eyes at 1.7 m, looking at the props. */
    camera_init(&app.camera, vec3(0.0f, 1.7f, 4.0f), 0.0f, tg_radians(-12.0f));

    return true;
}

/* ---------------------------------------------------------------- */
/* Initialization                                                     */
/* ---------------------------------------------------------------- */

static bool create_window(void)
{
#ifdef __EMSCRIPTEN__
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#else
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
#endif

    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);

    int width;
    int height;

    target_size(&width, &height);

    Uint32 flags = SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN;

#ifndef __EMSCRIPTEN__
    flags |= SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI;
#endif

    app.window = SDL_CreateWindow("tungsten",
                                  SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                  width, height, flags);

    if (app.window == NULL)
        return false;

    app.context = SDL_GL_CreateContext(app.window);

    if (app.context == NULL)
        return false;

    if (!gl_load())
        return false;

    /* Vsync: native paces the loop; in the browser it selects rAF timing. */
    SDL_GL_SetSwapInterval(1);

    return true;
}

static void on_pointer_down(void *context, float x, float y)
{
    (void)context; (void)x; (void)y;
    /* Drag springs: phase 2 (physics library). */
}

static void on_pointer_move(void *context, float x, float y)
{
    (void)context; (void)x; (void)y;
}

static void on_pointer_up(void *context, float x, float y)
{
    (void)context; (void)x; (void)y;
}

static bool app_init(void)
{
    if (SDL_Init(SDL_INIT_VIDEO) != 0)
        return false;

    app.initialized = true;

    if (!create_window())
        return false;

    if (!renderer_init(&app.renderer))
        return false;

    sync_size();

    if (!build_scene())
        return false;

    app.audioAvailable = audio_init(&app.audio);

    if (!app.audioAvailable)
        SDL_Log("Audio unavailable: %s", SDL_GetError());

    input_init(&app.input, app.window, (PointerHandler){
        .context = &app,
        .pointer_down = on_pointer_down,
        .pointer_move = on_pointer_move,
        .pointer_up = on_pointer_up
    });

#ifdef __EMSCRIPTEN__
    emscripten_set_visibilitychange_callback(NULL, EM_FALSE, on_visibility_change);
    emscripten_set_resize_callback(EMSCRIPTEN_EVENT_TARGET_WINDOW, NULL, EM_FALSE,
                                   on_browser_resize);

    app.state = APP_STARTING;
    page_status("ready");
#else
    enter_running();
#endif

    return true;
}

static void app_shutdown(void)
{
    if (!app.initialized)
        return;

    if (app.audioAvailable)
        audio_destroy(&app.audio);

    mesh_destroy(&app.propsMesh);
    mesh_destroy(&app.roomMesh);
    renderer_destroy(&app.renderer);

    if (app.context != NULL)
        SDL_GL_DeleteContext(app.context);

    if (app.window != NULL)
        SDL_DestroyWindow(app.window);

    SDL_Quit();

    app.initialized = false;
}

/* ---------------------------------------------------------------- */
/* Frame                                                              */
/* ---------------------------------------------------------------- */

static void simulate(double deltaTime)
{
    (void)deltaTime;
    /* Physics library: phase 2. */
}

static void update_running(void)
{
    Uint64 counter = SDL_GetPerformanceCounter();

    double deltaTime =
        (double)(counter - app.previousCounter) / (double)SDL_GetPerformanceFrequency();

    app.previousCounter = counter;

    if (deltaTime > MAX_FRAME_TIME)
        deltaTime = MAX_FRAME_TIME;

    /* Camera: real time, smooth at any frame rate. */
    if (app.input.looking)
    {
        camera_look(&app.camera, app.input.lookX, app.input.lookY);
        camera_move(&app.camera, app.input.move, (float)deltaTime,
                    app.room.min, app.room.max);
    }

    /* Simulation: fixed steps. */
    app.accumulator += deltaTime;

    while (app.accumulator >= FIXED_TIMESTEP)
    {
        simulate(FIXED_TIMESTEP);

        app.simulationTime += FIXED_TIMESTEP;
        app.accumulator -= FIXED_TIMESTEP;
    }
}

static void render_frame(void)
{
    float aspect = (float)app.renderer.width / (float)app.renderer.height;

    renderer_begin_frame(&app.renderer,
                         camera_view_projection(&app.camera, aspect),
                         app.camera.position,
                         room_light_position(&app.room));

    renderer_draw(&app.renderer, &app.roomMesh);
    renderer_draw(&app.renderer, &app.propsMesh);

    SDL_GL_SwapWindow(app.window);
}

static void app_frame(void)
{
    input_process(&app.input);

    if (app.input.quit)
    {
        app.quit = true;
        return;
    }

    /* Native window minimized / restored. */
    if (app.input.windowHidden)
        pause_app();
    else if (app.input.windowShown)
        resume_app();

    sync_size();

    switch (app.state)
    {
        case APP_STARTING:
            update_starting();
            break;

        case APP_RUNNING:
            update_running();
            break;

        case APP_PAUSED:
            break;
    }

    render_frame();
}

#ifdef __EMSCRIPTEN__

static void browser_frame(void)
{
    if (app.quit)
    {
        app_shutdown();
        emscripten_cancel_main_loop();
        return;
    }

    app_frame();
}

#endif

int app_run(void)
{
#ifdef __EMSCRIPTEN__
    /*
     * Register the loop before initialization: creating the GL context
     * with vsync sets the loop's timing, which needs an existing loop.
     * The first frame runs after initialization has finished.
     */
    emscripten_set_main_loop(browser_frame, 0, 0);

    if (!app_init())
    {
        SDL_Log("Initialization failed: %s", SDL_GetError());
        page_status("error");
        emscripten_cancel_main_loop();
        app_shutdown();
        return 1;
    }

    return 0;
#else
    if (!app_init())
    {
        SDL_Log("Initialization failed: %s", SDL_GetError());
        app_shutdown();
        return 1;
    }

    while (!app.quit)
        app_frame();

    app_shutdown();

    return 0;
#endif
}
