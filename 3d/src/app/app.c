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
#include "sound/sound_scene.h"
#include "view/camera.h"
#include "world/room.h"
#include "world/scene.h"

#define DEFAULT_WIDTH 1280
#define DEFAULT_HEIGHT 720

/*
 * Simulation: fixed 60 Hz steps (solvers substep internally). At most
 * MAX_STEPS_PER_FRAME per frame: if a solver is too slow for real
 * time, the simulation slows down instead of freezing the page.
 */
#define FIXED_TIMESTEP (1.0 / 60.0)
#define MAX_STEPS_PER_FRAME 2
#define MAX_FRAME_TIME 0.1

/* HUD refresh period, s. */
#define HUD_PERIOD 0.25

/*
 * Heat gun power reaching the surface, W: a hand-held 2 kW hot-air gun
 * at close range (the workshop's objects weigh grams to kilograms).
 */
#define HEAT_GUN_POWER 1500.0f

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
    Scene scene;
    bool sceneReady;

    SoundScene sound;
    bool soundReady;

    Uint64 previousCounter;
    double accumulator;
    double simulationTime;

    /* HUD */
    double hudTime;
    int hudFrames;

    /* Browser start gate. */
    bool startRequested;
    double startRequestTime;

} App;

static App app;

#ifndef __EMSCRIPTEN__
/* Capture option: heat gun at the screen centre (TUNGSTEN_HEAT=1). */
static bool captureHeat = false;
#endif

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
/* Scene                                                              */
/* ---------------------------------------------------------------- */

static bool build_scene(void)
{
    room_init_default(&app.room);

    MeshBuilder builder;

    mesh_builder_init(&builder);
    room_build_mesh(&app.room, &builder);
    mesh_upload(&app.roomMesh, &builder);
    mesh_builder_free(&builder);

    if (!scene_init(&app.scene, &app.room))
        return false;

    app.sceneReady = true;

    /* Standing near the workshop's back wall, eyes at 1.6 m, looking down at the objects. */
    camera_init(&app.camera, vec3(0.2f, 1.6f, 1.35f), 0.0f, tg_radians(-38.0f));

    return true;
}

/* Ray through a window position (pixels, origin top-left). */
/* Vibration modes of every body, the room's acoustics (wall absorption). */
static void setup_sound(void)
{
    if (app.soundReady)
        sound_scene_destroy(&app.sound);

    app.soundReady = sound_scene_init(&app.sound, &app.scene.physics, app.audio.sampleRate);

    const PhysicsWorld *world = &app.scene.physics;
    float minimum[3] = {world->boundsMin.x, world->boundsMin.y, world->boundsMin.z};
    float maximum[3] = {world->boundsMax.x, world->boundsMax.y, world->boundsMax.z};

    Acoustics *acoustics = audio_lock(&app.audio);

    acoustics_set_room(acoustics, minimum, maximum,
                       physics_material_get(world->boundaryMaterial)->acousticAbsorption);
    audio_unlock(&app.audio);
}

static void pointer_ray(float x, float y, Vec3 *origin, Vec3 *direction)
{
    int width;
    int height;

    SDL_GetWindowSize(app.window, &width, &height);

    float aspect = (float)app.renderer.width / (float)app.renderer.height;
    float screenX = 2.0f * x / (float)(width > 0 ? width : 1) - 1.0f;
    float screenY = 1.0f - 2.0f * y / (float)(height > 0 ? height : 1);

    camera_ray(&app.camera, aspect, screenX, screenY, origin, direction);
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
    (void)context;

    if (app.state != APP_RUNNING)
        return;

    Vec3 origin;
    Vec3 direction;

    pointer_ray(x, y, &origin, &direction);
    scene_grab(&app.scene, origin, direction, camera_forward(&app.camera));
}

static void on_pointer_move(void *context, float x, float y)
{
    (void)context;

    Vec3 origin;
    Vec3 direction;

    pointer_ray(x, y, &origin, &direction);
    scene_drag(&app.scene, origin, direction);
}

static void on_pointer_up(void *context, float x, float y)
{
    (void)context; (void)x; (void)y;

    scene_release(&app.scene);
}

static void on_key_down(void *context, int scancode)
{
    (void)context;

    switch (scancode)
    {
        case SDL_SCANCODE_1: scene_set_solver(&app.scene, PHYSICS_SOLVER_XPBD); break;
        case SDL_SCANCODE_2: scene_set_solver(&app.scene, PHYSICS_SOLVER_IMPLICIT); break;
        case SDL_SCANCODE_3: scene_set_solver(&app.scene, PHYSICS_SOLVER_VBD); break;
        case SDL_SCANCODE_R:
            scene_reset(&app.scene);

            if (app.soundReady)
                sound_scene_rebind(&app.sound, &app.scene.physics);
            break;
        case SDL_SCANCODE_T: app.scene.showTemperature = !app.scene.showTemperature; break;
        default: break;
    }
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

    setup_sound();

    input_init(&app.input, app.window, (InputHandler){
        .context = &app,
        .pointer_down = on_pointer_down,
        .pointer_move = on_pointer_move,
        .pointer_up = on_pointer_up,
        .key_down = on_key_down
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
    if (app.soundReady)
        sound_scene_destroy(&app.sound);

    if (!app.initialized)
        return;

    if (app.audioAvailable)
        audio_destroy(&app.audio);

    if (app.sceneReady)
        scene_destroy(&app.scene);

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

static void update_hud(double deltaTime)
{
    app.hudTime += deltaTime;
    app.hudFrames++;

    if (app.hudTime < HUD_PERIOD)
        return;

    PhysicsEnergy energy;

    physics_world_energy(&app.scene.physics, &energy);

    float coldest;
    float hottest;

    physics_world_temperature_range(&app.scene.physics, &coldest, &hottest);

    const PhysicsThermal *th = &app.scene.physics.thermal;

    char text[320];

    SDL_snprintf(text, sizeof(text),
                 "%s | %.0f fps | step %.1f ms | kinetic %.0f J | heat %+.1f kJ | "
                 "max %.1f C, air %.2f C | energy books %+.1f J%s",
                 physics_solver_name(app.scene.physics.solverKind),
                 (double)app.hudFrames / app.hudTime,
                 app.scene.stepMilliseconds,
                 (double)energy.kinetic,
                 (energy.heat + th->heatToWalls) / 1000.0,
                 (double)hottest - 273.15, th->airTemperature - 273.15,
                 energy.balance - app.scene.initialBalance,
                 app.input.heating ? " | HEATING" : "");

#ifdef __EMSCRIPTEN__
    char script[448];

    SDL_snprintf(script, sizeof(script),
                 "if (window.tungsten) window.tungsten.setHud(\"%s\");", text);
    emscripten_run_script(script);
#else
    SDL_SetWindowTitle(app.window, text);
#endif

    app.hudTime = 0.0;
    app.hudFrames = 0;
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

    /* Heat gun follows the cursor while the key is held. */
    bool heating = app.input.heating;
    float heatX = app.input.mouseX;
    float heatY = app.input.mouseY;

#ifndef __EMSCRIPTEN__
    if (captureHeat)
    {
        int width;
        int height;

        SDL_GetWindowSize(app.window, &width, &height);

        heating = true;
        heatX = 0.5f * (float)width;
        heatY = 0.55f * (float)height;
    }
#endif

    if (heating)
    {
        Vec3 origin;
        Vec3 direction;

        pointer_ray(heatX, heatY, &origin, &direction);
        scene_heat(&app.scene, origin, direction, HEAT_GUN_POWER);
    }
    else
    {
        scene_heat_off(&app.scene);
    }

    /* Simulation: fixed steps. */
    app.accumulator += deltaTime;

    int steps = 0;

    /* A step costing more than half a frame: one per frame keeps input responsive. */
    int maxSteps = app.scene.stepMilliseconds > 0.5 * 1000.0 * FIXED_TIMESTEP ? 1 : MAX_STEPS_PER_FRAME;

    while (app.accumulator >= FIXED_TIMESTEP && steps < maxSteps)
    {
        scene_step(&app.scene, (float)FIXED_TIMESTEP);

        if (app.soundReady)
        {
            Acoustics *acoustics = audio_lock(&app.audio);
            sound_scene_step(&app.sound, &app.scene.physics, acoustics, (float)FIXED_TIMESTEP);
            audio_unlock(&app.audio);
        }

        app.simulationTime += FIXED_TIMESTEP;
        app.accumulator -= FIXED_TIMESTEP;
        steps++;
    }

    /* The listener is the camera. */
    {
        Acoustics *acoustics = audio_lock(&app.audio);
        sound_scene_listener(acoustics, app.camera.position, camera_right(&app.camera));
        audio_unlock(&app.audio);
    }

    /* Too slow for real time: drop the backlog (slow motion, no freeze). */
    if (app.accumulator >= FIXED_TIMESTEP)
        app.accumulator = 0.0;

    update_hud(deltaTime);
}

#ifndef __EMSCRIPTEN__
static void capture_if_requested(void);
#endif

static void render_frame(void)
{
    float aspect = (float)app.renderer.width / (float)app.renderer.height;

    renderer_begin_frame(&app.renderer,
                         camera_view_projection(&app.camera, aspect),
                         app.camera.position,
                         room_light_position(&app.room));

    renderer_draw(&app.renderer, &app.roomMesh);

    if (app.sceneReady)
        scene_draw(&app.scene, &app.renderer);

#ifndef __EMSCRIPTEN__
    /* The capture reads the back buffer before it is presented. */
    capture_if_requested();
#endif

    SDL_GL_SwapWindow(app.window);
}

#ifndef __EMSCRIPTEN__

/*
 * Automated capture (native only): TUNGSTEN_CAPTURE=<file.bmp> and
 * TUNGSTEN_CAPTURE_FRAMES=<n> render n frames, save the image, quit.
 * Optional TUNGSTEN_SOLVER=1|2|3 picks the solver first.
 */
static void capture_if_requested(void)
{
    static int frame = 0;
    static int target = -1;
    static const char *path = NULL;

    if (target < 0)
    {
        /* SDL_getenv may reuse one buffer on Windows: copy each value at once. */
        const char *value = SDL_getenv("TUNGSTEN_CAPTURE");

        path = value != NULL ? SDL_strdup(value) : NULL;

        value = SDL_getenv("TUNGSTEN_CAPTURE_FRAMES");
        target = path != NULL ? (value != NULL ? SDL_atoi(value) : 300) : 0;

        value = SDL_getenv("TUNGSTEN_TEMPERATURE_VIEW");
        app.scene.showTemperature = value != NULL && SDL_atoi(value) != 0;

        value = SDL_getenv("TUNGSTEN_HEAT");
        captureHeat = value != NULL && SDL_atoi(value) != 0;

        value = SDL_getenv("TUNGSTEN_SOLVER");
        int solver = value != NULL ? SDL_atoi(value) : 0;

        if (solver >= 1 && solver <= 3)
            scene_set_solver(&app.scene, (PhysicsSolverKind)(solver - 1));
    }

    if (path == NULL || ++frame < target)
        return;

    int width = app.renderer.width;
    int height = app.renderer.height;

    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(0, width, height, 24, SDL_PIXELFORMAT_RGB24);

    if (surface != NULL)
    {
        glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, surface->pixels);

        /* OpenGL rows go bottom-up. */
        Uint8 *pixels = surface->pixels;
        int pitch = surface->pitch;
        Uint8 *row = SDL_malloc((size_t)pitch);

        for (int y = 0; row != NULL && y < height / 2; ++y)
        {
            SDL_memcpy(row, pixels + y * pitch, (size_t)pitch);
            SDL_memcpy(pixels + y * pitch, pixels + (height - 1 - y) * pitch, (size_t)pitch);
            SDL_memcpy(pixels + (height - 1 - y) * pitch, row, (size_t)pitch);
        }

        SDL_free(row);

        if (SDL_SaveBMP(surface, path) != 0)
            SDL_Log("Capture to %s failed: %s", path, SDL_GetError());
        else
            SDL_Log("Captured frame %d to %s", frame, path);

        SDL_FreeSurface(surface);
    }

    app.quit = true;
}

#endif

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
