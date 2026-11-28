# Box2D + SDL2 + Flecs → WebAssembly example (2D version)

> This is the **2D version** of the project, the starting point of
> [tungsten](../README.md). It is kept as is and can still be updated.
> Run all commands below from this `2d/` folder. Its state at the time
> the 3D version started is tagged `v1-2d-box2d`.

An example of a **C17 application compiled to WebAssembly** with Emscripten.
Colored rectangles made of different materials (steel, aluminum, glass,
wood, plastic, rubber) fall under gravity inside a browser page. You can grab
any of them with the mouse (or a finger) and throw it around. Each rectangle's
**mechanics** (mass, bounce, friction) and its **sound** both come from one
set of real material properties: stiffness, density, Poisson's ratio, yield
strength, internal damping and friction. Every impact is heard through
**physically based modal synthesis**. No sound files are used:
each rectangle rings at the frequencies its size and material give it, and
where and how hard it is hit shapes the sound.

The same source code also builds as a **native desktop application**, which
shows how to keep a WebAssembly project portable.

| Concern | Library | Role |
|---|---|---|
| Physics | [Box2D 3.2](https://box2d.org) (C API) | Rigid bodies, gravity, collisions, impact events |
| Entities | [Flecs 4.2](https://www.flecs.dev/flecs/) (C API) | Entity Component System that stores the rectangles |
| Platform | [SDL2](https://wiki.libsdl.org/SDL2/) | Window/canvas, 2D rendering, mouse input, audio output |
| Materials | Own modules (`material`, `contact`) | Contact mechanics: Hertz, Thornton restitution, Bowden–Tabor friction |
| Sound | Own modules (`impact_sound`, `audio`) | Modal synthesis from beam theory and Hertzian contact |
| Toolchain | [Emscripten](https://emscripten.org) | Compiles C to WebAssembly plus the JavaScript glue and HTML page |

---

## Contents

1. [Cheat sheet](#1-cheat-sheet)
2. [Requirements](#2-requirements)
3. [Project layout](#3-project-layout)
4. [Architecture](#4-architecture)
5. [Build pipeline](#5-build-pipeline)
6. [Runtime in the browser](#6-runtime-in-the-browser)
7. [Frame loop](#7-frame-loop)
8. [Data model (ECS ↔ physics)](#8-data-model-ecs--physics)
9. [Coordinate systems](#9-coordinate-systems)
10. [Dragging](#10-dragging)
11. [Materials and mechanics](#11-materials-and-mechanics)
12. [Physically based sound](#12-physically-based-sound)
13. [Customizing](#13-customizing)
14. [Reusing the modules](#14-reusing-the-modules)
15. [Troubleshooting](#15-troubleshooting)

---

## 1. Cheat sheet

Run everything from the `2d/` folder in a Linux/WSL shell.

### Build and run in the browser

```bash
./build.sh          # compile to WebAssembly, output in build-wasm/
./serve.sh          # serve it over HTTP (Ctrl+C to stop)
```

Open **http://localhost:8000/box2d_app.html**.

### Everyday loop

1. Edit the files in `src/` or `include/`.
2. Run `./build.sh` (only changed files are recompiled).
3. Refresh the browser page (Ctrl+F5 if you still see the old version).

You can leave `./serve.sh` running in a second terminal while you rebuild.

### All commands

| Command | Effect |
|---|---|
| `./build.sh` / `./build.sh wasm` | WebAssembly build with a full-window page → `build-wasm/` |
| `./build.sh wasm --console` | WebAssembly build using Emscripten's default page (logo header and text console) for debugging |
| `./build.sh native` | Desktop build → `build/` (needs SDL2 dev files) |
| `./build.sh clean` | Delete `build/` and `build-wasm/` |
| `BUILD_TYPE=Debug ./build.sh` | Debug build (default is `Release`) |
| `./serve.sh 9000` | Serve on another port |
| `HOST=0.0.0.0 ./serve.sh` | Let other devices on your network open the page |
| `EMSDK=/path/to/emsdk ./build.sh` | Use an Emscripten SDK outside `~/emsdk` |

### Good to know

- **Every material behaves and sounds different.** Steel and aluminum ring
  and land heavily, glass tinkles, wood clacks, plastic ticks and bounces a
  little, and rubber thuds and bounces a lot. Throw them at the walls and at
  each other.
- **Sound starts after the first click.** Browsers keep audio muted until the
  user interacts with the page.
- **Don't open the `.html` file directly.** WebAssembly has to be served over
  HTTP, not loaded from `file://`, so use `./serve.sh`.
- **Deploying:** upload `box2d_app.html`, `box2d_app.js` and `box2d_app.wasm`
  from `build-wasm/` to any static web host. The server must send `.wasm`
  files as `application/wasm`.

---

## 2. Requirements

| Tool | Needed for | Install (Ubuntu / WSL) |
|---|---|---|
| CMake ≥ 3.24 | all builds | `sudo apt install cmake` |
| make, gcc | all builds | `sudo apt install build-essential` |
| git | downloading Box2D and Flecs | `sudo apt install git` |
| Python 3 | `serve.sh`, Emscripten | `sudo apt install python3` |
| Emscripten SDK | WebAssembly build | see below |
| SDL2 dev files | native build only | `sudo apt install libsdl2-dev` |

```bash
git clone https://github.com/emscripten-core/emsdk.git ~/emsdk
cd ~/emsdk && ./emsdk install latest && ./emsdk activate latest
```

`build.sh` activates `~/emsdk` by itself, so you don't need to `source` it.

You don't install Box2D, Flecs or the browser version of SDL2 yourself. CMake
downloads Box2D and Flecs at pinned versions on the first build, and
Emscripten builds its own port of SDL2 and caches it.

On Windows (outside WSL), the native build also works from an MSYS2 MinGW64
shell with `mingw-w64-x86_64-{cmake,gcc,SDL2}` installed.

---

## 3. Project layout

```
.
├── CMakeLists.txt        Build definition (native + WebAssembly)
├── build.sh              Compile script
├── serve.sh              Local HTTP server script
├── web/
│   └── shell.html        Full-window HTML page template for Emscripten
├── include/              Public interface of every module
│   ├── application.h
│   ├── audio.h
│   ├── components.h      Flecs component types
│   ├── contact.h
│   ├── impact_sound.h
│   ├── input.h
│   ├── material.h
│   ├── modal_sound.h     Data passed from the sound model to the synth
│   ├── physics.h
│   ├── renderer.h
│   └── scene.h
└── src/
    ├── main.c            Entry point → application_run()
    ├── application.c     Lifecycle, main loop, fixed timestep, wiring
    ├── scene.c           Flecs world: rectangle entities and queries
    ├── physics.c         Box2D world, walls, boxes, drag spring
    ├── renderer.c        SDL2 window and rectangle drawing
    ├── material.c        Physical material table (E, ρ, ν, yield, η, friction)
    ├── contact.c         Contact mechanics: restitution, friction, contact time
    ├── impact_sound.c    Physically based sound model (modes from beam theory)
    ├── audio.c           Polyphonic modal synthesizer (SDL2 audio callback)
    └── input.c           SDL2 events → pointer callbacks
```

---

## 4. Architecture

The application is split into **layers**. Each module exposes a small C
interface in `include/` and hides its library behind it. Dependencies only
point downwards.

```mermaid
flowchart TB
    subgraph L0["Entry"]
        MAIN["main.c"]
    end

    subgraph L1["Orchestration"]
        APP["application<br/>lifecycle · main loop · fixed timestep · wiring"]
    end

    subgraph L2["Domain"]
        SCENE["scene<br/>rectangle entities · picking · drawing order<br/>hit → impact description"]
    end

    subgraph L3["Services (reusable, independent of each other)"]
        PHYS["physics<br/>world · walls · boxes · drag spring · hits · px↔m"]
        REND["renderer<br/>window · clear · rotated colored rectangles"]
        SND["impact_sound<br/>modal model (pure math)"]
        AUD["audio<br/>polyphonic modal synthesizer"]
        INP["input<br/>SDL events → pointer callbacks"]
    end

    subgraph L35["Material science (pure math, no libraries)"]
        CONTACT["contact<br/>E* · contact time · restitution · friction"]
        MAT["material<br/>E · ρ · ν · yield · η · friction"]
        MODAL["modal_sound<br/>modes + contact pulse"]
    end

    subgraph L4["Third-party libraries"]
        FLECS[("Flecs 4.2")]
        B2D[("Box2D 3.2")]
        SDL[("SDL2")]
    end

    MAIN --> APP
    APP --> SCENE
    APP --> PHYS
    APP --> REND
    APP --> AUD
    APP --> SND
    APP --> INP
    SCENE --> PHYS
    SCENE --> REND
    SCENE --> MAT
    SCENE --> CONTACT
    SCENE --> FLECS
    SND --> CONTACT
    SND --> MAT
    SND --> MODAL
    CONTACT --> MAT
    AUD --> MODAL
    PHYS --> B2D
    REND --> SDL
    AUD --> SDL
    INP --> SDL
```

### Module responsibilities

| Module | Owns | Knows about | Does **not** know about |
|---|---|---|---|
| `application` | All subsystem instances, time | Every module's interface | Box2D/Flecs internals |
| `scene` | Flecs world, rectangle definitions, material → physics mapping | physics, renderer, material, contact, Flecs | SDL events, audio |
| `physics` | Box2D world, walls, drag state, last step's hits, pair contact table | Box2D | SDL, Flecs, rendering, materials |
| `renderer` | SDL window, renderer, texture | SDL | Physics, meters, entities |
| `material` | The material table | nothing | everything else |
| `contact` | Nothing (pure functions) | material | SDL, Box2D, Flecs |
| `impact_sound` | Nothing (pure functions) | material, contact, modal_sound | SDL, Box2D, Flecs |
| `audio` | SDL audio device, voice pool | SDL, modal_sound | Collisions, materials, Box2D |
| `input` | Quit flag | SDL events, an `InputHandler` | Scene, physics |

The design follows four rules:

- **Values cross module boundaries, library types don't.** For example, the
  sound model receives a plain `ImpactDescription` (sizes, local contact
  point, speed, materials), not a Box2D contact; the audio engine receives a
  list of modes, not a material; the renderer
  receives *pixels and a color*, not a body; input emits *pointer callbacks*,
  not SDL events.
- **Units are converted in one place.** Only `physics` converts between pixels
  and meters.
- **One owner per resource.** Every `*_init` has a matching `*_destroy`, and
  `application` calls them in reverse order.
- **Platform differences are isolated.** `#ifdef __EMSCRIPTEN__` appears only
  in `application.c` (browser loop and canvas size), `audio.c` (audio
  unlock) and `renderer.c` (window flags).

---

## 5. Build pipeline

One `CMakeLists.txt` drives both targets. `build.sh` only chooses the
toolchain and checks the outputs.

```mermaid
flowchart LR
    subgraph SRC["Sources"]
        APPSRC["src/*.c<br/>include/*.h"]
        SHELL["web/shell.html"]
    end

    subgraph DEPS["Fetched by CMake (FetchContent)"]
        B2DSRC["Box2D v3.2.0"]
        FLSRC["Flecs v4.2.0"]
    end

    subgraph WASM["./build.sh  (emcmake cmake)"]
        EMCC["emcc / clang<br/>target wasm32"]
        SDLPORT["SDL2 Emscripten port<br/>(--use-port=sdl2, cached)"]
        LINK["wasm-ld + Emscripten linker"]
    end

    subgraph OUT["build-wasm/"]
        HTML["box2d_app.html"]
        JS["box2d_app.js<br/>JavaScript glue"]
        WASMF["box2d_app.wasm<br/>compiled C code"]
    end

    subgraph NATIVE["./build.sh native  (cmake)"]
        GCC["gcc / clang<br/>host CPU"]
        SDLSYS["System SDL2<br/>(find_package)"]
        EXE["build/box2d_app"]
    end

    APPSRC --> EMCC
    B2DSRC --> EMCC
    FLSRC --> EMCC
    EMCC -->|".o / .a"| LINK
    SDLPORT --> LINK
    SHELL -->|"--shell-file"| LINK
    LINK --> HTML
    LINK --> JS
    LINK --> WASMF

    APPSRC --> GCC
    B2DSRC --> GCC
    FLSRC --> GCC
    SDLSYS --> GCC
    GCC --> EXE
```

| Output | What it is |
|---|---|
| `box2d_app.wasm` | Your C code plus Box2D, Flecs and SDL2, compiled to WebAssembly bytecode |
| `box2d_app.js` | Glue code generated by Emscripten: loads the `.wasm`, provides memory and connects C calls to browser APIs (WebGL, Web Audio, DOM events) |
| `box2d_app.html` | The page, built from `web/shell.html` (or from Emscripten's default page with `--console`) |

---

## 6. Runtime in the browser

The browser runs the WebAssembly module on its main thread. The C code never
calls browser APIs directly. SDL2 and the Emscripten runtime translate them in
both directions.

```mermaid
flowchart TB
    subgraph BROWSER["Browser tab"]
        direction TB
        subgraph PAGE["box2d_app.html"]
            CANVAS["&lt;canvas id=canvas&gt;<br/>CSS: fills the viewport"]
        end

        subgraph JSRT["box2d_app.js (Emscripten runtime)"]
            LOADER["WASM loader<br/>+ linear memory"]
            RAF["Main-loop driver<br/>requestAnimationFrame"]
            SDLJS["SDL2 browser backend"]
        end

        subgraph WASMMOD["box2d_app.wasm"]
            CCODE["application · scene · physics<br/>renderer · audio · input"]
            LIBS["Box2D · Flecs · SDL2 core"]
        end

        subgraph APIS["Web platform APIs"]
            WEBGL["WebGL"]
            WEBAUDIO["Web Audio<br/>AudioContext"]
            DOM["DOM events<br/>mouse · touch · resize"]
        end
    end

    LOADER -->|"instantiate"| WASMMOD
    RAF -->|"application_frame() once per display refresh"| CCODE
    CCODE --> LIBS
    LIBS <--> SDLJS
    SDLJS -->|"draw calls"| WEBGL --> CANVAS
    SDLJS -->|"audio buffers"| WEBAUDIO
    DOM -->|"queued as SDL_Event"| SDLJS
    DOM -->|"resize callback"| CCODE
```

Key points:

- **No blocking loop.** A browser tab can't run `while (running) {...}`
  without freezing. Instead, `emscripten_set_main_loop()` registers
  `application_frame()`, and the browser calls it once per display refresh.
  The loop is registered *before* initialization, because creating the SDL
  renderer with vsync sets the loop's timing to `requestAnimationFrame`.
  `main()` then returns, and the runtime stays alive for the loop.
  The native build uses an ordinary `while` loop. Both call the same
  `application_update()`.
- **Full-window canvas.** `web/shell.html` makes the canvas cover the
  viewport with CSS. On every browser `resize` event, the application reads
  the canvas's CSS size and resizes the SDL window to match. On the next
  frame, physics rebuilds its walls for the new size.
- **Audio unlock.** Browsers create the `AudioContext` suspended. On the first
  pointer press, `audio_resume()` calls `AudioContext.resume()`.

---

## 7. Frame loop

Physics runs at a **fixed 60 Hz timestep**, whatever the display refresh rate.
An accumulator absorbs the difference, and frame time is capped at 100 ms so
the simulation doesn't try to catch up after a tab was in the background.

```mermaid
sequenceDiagram
    autonumber
    participant Host as Browser rAF / native while
    participant App as application
    participant In as input
    participant Sc as scene
    participant Ph as physics (Box2D)
    participant Au as audio
    participant Re as renderer

    Host->>App: application_update()
    App->>App: dt = now - previous (max 0.1 s)<br/>accumulator += dt
    App->>In: input_process()
    In-->>Sc: pointer_down / move / up (via InputHandler)
    Sc->>Ph: begin / update / end drag
    App->>Re: renderer_get_size()
    App->>Ph: physics_resize(w, h)
    alt size changed
        App->>Sc: scene_on_resize() — keep rectangles inside
    end
    opt pointer pressed this frame
        App->>Au: audio_resume()
    end
    loop while accumulator ≥ 1/60 s
        App->>Ph: physics_step()
        Ph->>Ph: apply drag force<br/>b2World_Step(1/60, 4 substeps)<br/>record hits faster than 0.3 m/s
        App->>Ph: physics_get_hits()
        App->>Sc: scene_describe_impacts(hits)
        Sc-->>App: one ImpactDescription per rectangle hit
        loop each impact
            App->>App: impact_sound_build() → ModalSound
            App->>Au: audio_play(sound)
        end
        App->>App: accumulator -= 1/60 s
    end
    App->>Sc: scene_draw(renderer)
    Sc->>Re: begin_frame, draw_rectangle × N, end_frame
```

---

## 8. Data model (ECS ↔ physics)

Each rectangle is a **Flecs entity** with four components. The Box2D body is
the single source of truth for position and rotation. The ECS stores
references to the body plus the data physics doesn't need (size for drawing
and sound, color, material).

```mermaid
classDiagram
    direction LR

    class Entity {
        ecs_entity_t id
    }
    class PhysicsBody {
        b2BodyId body
        b2ShapeId shape
    }
    class BoxSize {
        float width_m
        float height_m
    }
    class BoxColor {
        uint8 r, g, b, a
    }
    class BoxMaterial {
        const Material* material
    }
    class Material {
        <<static table>>
        E, rho, nu, eta
        friction, restitution
    }
    class B2Body {
        <<Box2D dynamic body>>
        position, rotation
        linear / angular velocity
        polygon shape, density 1
    }
    class Physics {
        b2WorldId world
        b2BodyId boundaries[4]
        drag state
    }

    Entity *-- PhysicsBody
    Entity *-- BoxSize
    Entity *-- BoxColor
    Entity *-- BoxMaterial
    BoxMaterial --> Material : points to
    PhysicsBody --> B2Body : references
    Physics o-- B2Body : owns (in b2World)
```

The scene uses one cached Flecs query, `PhysicsBody, BoxSize, BoxColor,
BoxMaterial`, for four jobs:

| Use | What it does |
|---|---|
| `scene_draw` | Reads each body's transform, converts it to pixels and draws it with its size and color |
| `scene_begin_drag` | Tests the pointer against every shape. The last match (drawn on top) is grabbed. |
| `scene_on_resize` | Moves any rectangle left outside a moved wall back inside |
| `scene_describe_impacts` | Matches each hit's shapes to rectangles (anything else is a wall) and expresses the contact point and normal in the rectangle's own frame |

Masses are real: Box2D bodies are 2D, so each body is given a depth of
0.1 m into the screen and its 2D density is ρ × 0.1 m. The steel plank
weighs about 550 kg and the glass block about 34 kg (see
[Materials and mechanics](#11-materials-and-mechanics)).

Entities come back in creation order, which is also the drawing order.

---

## 9. Coordinate systems

```mermaid
flowchart LR
    subgraph SCREEN["Screen (pixels)"]
        S["origin top-left<br/>x → right, y ↓ down<br/>W × H = canvas size"]
    end
    subgraph WORLD["Physics world (meters)"]
        W["origin bottom-left<br/>x → right, y ↑ up<br/>height = 5 m, width = 5·W/H m"]
    end
    S -->|"x_m = x_px / s<br/>y_m = 5 − y_px / s"| W
    W -->|"x_px = x_m · s<br/>y_px = H − y_m · s"| S
```

The scale is **s = H / 5 pixels per meter**, so a 600 px tall window gives
120 px/m. The world is always 5 m tall. Its width follows the window's aspect
ratio, which is why a wider window gives the rectangles more room rather than
making them bigger. Because the y axis is flipped, a Box2D angle θ
(counter-clockwise) is drawn as −θ (clockwise in SDL).

---

## 10. Dragging

Box2D 3.x has no mouse joint, and teleporting a body would break the
simulation. Instead, a spring-damper force is applied **at the exact point you
grabbed**, so dragging a corner also makes the rectangle rotate:

```
F = m · ( k · (target − anchor) − c · v_anchor ),   |F| ≤ m · a_max
k = 125 s⁻², c = 25 s⁻¹, a_max = 780 m/s²
```

Because the force is scaled by the body's mass `m`, the 550 kg steel plank
and the 34 kg glass block feel equally responsive. The constants are in `src/physics.c`.

---

## 11. Materials and mechanics

A material is described only by measurable physical properties
(`src/material.c`). Everything the simulation and the sound model need is
**derived** from them by the `contact` module, so mechanics and acoustics
always agree.

```mermaid
flowchart LR
    subgraph IN["material (inputs)"]
        E["E — Young's modulus"]
        RHO["ρ — density"]
        NU["ν — Poisson's ratio"]
        Y["Y — contact yield strength"]
        ETA["η — loss factor"]
        MU["μ — friction on a hard surface"]
    end

    subgraph CT["contact (per pair of materials)"]
        ES["E* effective modulus<br/>(Hertz)"]
        TAU["τ contact time<br/>(Hertz)"]
        REST["e restitution<br/>(Thornton × viscoelastic)"]
        FR["μ pair friction<br/>(Bowden–Tabor: softer governs)"]
    end

    subgraph SIM["physics (Box2D)"]
        MASS["mass = ρ · area · depth"]
        TABLE["pair table<br/>friction · restitution<br/>via mixing callbacks"]
    end

    subgraph SND["impact_sound"]
        MODES["mode frequencies<br/>√(E/ρ)"]
        DECAY["mode decay<br/>π f η"]
        SPEC["excitation spectrum<br/>from τ"]
    end

    RHO --> MASS
    E --> ES
    NU --> ES
    ES --> TAU --> SPEC
    ES --> REST
    Y --> REST
    RHO --> REST
    ETA --> REST
    Y --> FR
    MU --> FR
    REST --> TABLE
    FR --> TABLE
    E --> MODES
    RHO --> MODES
    ETA --> DECAY
```

### Input properties

| Material | E (GPa) | ρ (kg/m³) | ν | Contact yield Y (MPa) | Loss factor η | μ on hard surface |
|---|---|---|---|---|---|---|
| steel (S355) | 200 | 7850 | 0.29 | 350 | 0.001 | 0.60 |
| aluminum (6061-T6) | 69 | 2700 | 0.33 | 275 | 0.001 | 0.60 |
| glass (soda-lime) | 70 | 2500 | 0.22 | 1800 (hardness / 3, brittle) | 0.002 | 0.50 |
| wood (oak) | 11 | 700 | 0.30 | 40 | 0.015 | 0.40 |
| plastic (ABS) | 2.3 | 1050 | 0.35 | 40 | 0.03 | 0.35 |
| rubber | 0.01 | 1100 | 0.49 | none (elastomer) | 0.15 | 0.90 |
| concrete (walls) | 30 | 2400 | 0.20 | 100 (confined) | 0.02 | 0.60 |

Friction is the one property that can't be derived from bulk properties,
because it depends on surface chemistry. It's therefore a measured input:
the coefficient of the material sliding on a hard surface.

### Derived mechanical properties

**Mass.** `m = ρ · area · depth`, with a depth of 0.1 m into the screen
(`BODY_DEPTH` in `src/scene.c`).

| Rectangle | Material | Mass |
|---|---|---|
| Blue plank 1.40 × 0.50 m | steel | 550 kg |
| Yellow slab 1.00 × 0.35 m | aluminum | 95 kg |
| Red square 0.80 × 0.80 m | rubber | 70 kg |
| Teal pillar 0.50 × 1.20 m | wood | 42 kg |
| Orange square 0.60 × 0.60 m | plastic | 38 kg |
| Purple block 0.30 × 0.45 m | glass | 34 kg |

**Restitution (bounce), per pair.** Two losses are multiplied together:

1. **Plastic deformation** (Thornton's elastic–perfectly-plastic impact
   model). The softer surface starts to yield above the speed

   ```
   v_y = 1.56 · √( Y⁵ / (E*⁴ · ρ*) ),     Y = min(Y₁, Y₂),  ρ* = 2ρ₁ρ₂/(ρ₁+ρ₂)
   ```

   Below `v_y` the impact is elastic. Above it, with `r = v_y / v`:

   ```
   e_p = √(6√3/5) · √(1 − r²/6) · ( r / (r + 2√(6/5 − r²/5)) )^(1/4)
   ```

   Faster impacts lose a larger share of their energy. An elastomer never
   yields, and its low modulus keeps the contact pressure low on the other
   body too.
2. **Internal damping.** During the contact, the softer body stores most of
   the elastic energy and loses about π·η of it:

   ```
   e_v = exp(−π η* / 2),     η* = compliance-weighted mean of η₁, η₂
   ```

`e = e_p · e_v`. Box2D accepts one restitution per contact, so the table is
evaluated at a typical impact speed of 2 m/s (`CONTACT_REFERENCE_SPEED`):

| e at 2 m/s | steel | aluminum | glass | wood | plastic | rubber | concrete |
|---|---|---|---|---|---|---|---|
| **steel** | 0.24 | 0.31 | 0.37 | 0.23 | 0.46 | 0.79 | 0.23 |
| **aluminum** | 0.31 | 0.40 | 0.40 | 0.25 | 0.48 | 0.79 | 0.27 |
| **glass** | 0.37 | 0.40 | 1.00 | 0.25 | 0.48 | 0.79 | 0.28 |
| **wood** | 0.23 | 0.25 | 0.25 | 0.35 | 0.55 | 0.79 | 0.27 |
| **plastic** | 0.46 | 0.48 | 0.48 | 0.55 | 0.68 | 0.79 | 0.49 |
| **rubber** | 0.79 | 0.79 | 0.79 | 0.79 | 0.79 | 0.79 | 0.79 |
| **concrete** | 0.23 | 0.27 | 0.28 | 0.27 | 0.49 | 0.79 | 0.33 |

Glass on glass is almost perfectly elastic. Glass doesn't flow plastically
and has very little internal damping, so in this model it only loses energy
when it fractures, which isn't simulated.

**Friction, per pair.** In Bowden–Tabor adhesion theory, friction is the
shear strength of the junctions divided by the hardness of the softer
surface. So **the softer material's friction applies**: rubber grips
everything at 0.9, and plastic slides at 0.35 on metals and glass. Hardness
is taken as 3 × Y, and elastomers count as softer than any solid.

**How it reaches Box2D.** Each shape carries its material's index in
Box2D's `userMaterialId`. When two shapes touch, Box2D calls the world's
friction and restitution mixing callbacks, which look up the pair in the
table (`physics_set_contact_table`). The table is built once by the scene
from the `contact` model.

**Checked against the simulation.** A 0.6 m block of each material, dropped
flat from 3 m onto the concrete floor, rebounds with a measured e of
steel 0.21, aluminum 0.25, glass 0.25, wood 0.25, plastic 0.46 and
rubber 0.76. That's within 0.03 of the table; Box2D's soft contact absorbs a
little extra energy.

### Shared with the sound model

The same **contact time** `τ` (from `E*`) that shapes the impact sound also
underlies the restitution model. The same **loss factor** `η` that damps the
vibration modes also takes energy out of each bounce. So a material that
rings long (low η) also bounces more, other things being equal.

---

## 12. Physically based sound

The sound of an impact is the sum of the **vibration modes** of the struck
body. Each mode is a sine wave with its own frequency and decay rate.
Physics decides which modes exist, how fast they die out and how strongly
the impact excites each of them. This method is called *modal synthesis*.

### Pipeline

```mermaid
flowchart LR
    HIT["Box2D hit event<br/>shapes · point · normal · speed"]
    DESC["scene<br/>ImpactDescription per rectangle<br/>material · other material<br/>size · local point · local normal"]
    MODEL["impact_sound<br/>beam modes · damping<br/>mode shapes · contact spectrum"]
    MS[("ModalSound<br/>≤ 16 modes<br/>+ contact pulse")]
    SYN["audio callback<br/>24 voices × resonators<br/>DC blocker · tanh limiter"]
    OUT["SDL audio<br/>48 kHz mono<br/>(Web Audio in the browser)"]

    HIT --> DESC --> MODEL --> MS --> SYN --> OUT
```

A collision between two rectangles produces **two** sounds, one per body,
each computed with the other body's material. A collision with a wall makes
only the rectangle ring; the walls are concrete.

### The model, step by step

**1. Mode frequencies: free-free Euler–Bernoulli beam.** Each rectangle is
treated as a free bar along each of its two axes. For a bar of length `L`
and thickness `h` (the other side), the bending modes are

```
f_n = (β_n L)² / (2π L²) · h · √( E / (12 ρ) )
β_n L = 4.730, 7.853, 10.996, 14.137, 17.279, 20.420
```

so the overtones are inharmonic, at 1 : 2.76 : 5.40 : 8.93 : 13.3 : 18.6,
which is what makes struck bars sound like bars. Modes below 20 Hz or above
18 kHz (or the Nyquist limit) are dropped.

**2. Decay: internal friction of the material.** Each mode loses amplitude
at the rate

```
α_n = π · f_n · η + α_air        (α_air = 2 s⁻¹)
```

where `η` is the material's loss factor. Metals (η ≈ 0.001) ring for about a
second; wood (0.015) and plastic (0.03) die out in tens of milliseconds;
rubber (0.15) only thuds. Higher modes always fade faster, as in real
objects.

**3. Where it was hit: mode shapes.** A mode is excited in proportion to
how much the body moves at the contact point in that mode:

```
φ_n(x) = cosh βx + cos βx − σ_n (sinh βx + sin βx),
σ_n = (cosh βL − cos βL) / (sinh βL − sin βL)
```

Hitting a bar at its centre (a node of every antisymmetric mode) leaves
modes 2, 4 and 6 silent; hitting it at an end excites them all. The
direction matters too: a force across the long side bends the long axis, and
a force across the short side bends the short axis. Each axis is weighted by
the matching component of the contact normal.

**4. How hard and how stiff: Hertzian contact.** Two bodies stay in
contact for a time that depends on their stiffness and the impact speed
(computed by the shared `contact` module, see
[Materials and mechanics](#11-materials-and-mechanics)):

```
1/E* = (1 − ν₁²)/E₁ + (1 − ν₂²)/E₂
τ ∝ E*^(−2/5) · v^(−1/5)          (≈ 0.1 ms for steel on steel at 1 m/s)
```

The contact force is a half-sine pulse of length `τ`, whose spectrum
`|cos(π f τ) / (1 − (2 f τ)²)|` sets how strongly each mode is excited. Hard
contacts (steel on concrete, about 0.14 ms) excite modes up into the
kilohertz range; soft ones (rubber, about 3 ms) only reach the low modes. A
faster impact shortens the contact, so the sound is brighter as well as
louder. The pulse itself is also heard: a sharp click for hard contacts and
a thump for soft ones.

**5. Loudness.** Proportional to the impact speed (full level at 8 m/s) and
to the square root of the body's area, because larger bodies radiate more.

### What the rectangles sound like

Values computed by the model for a hit near the end of the long face on the
concrete floor at 3 m/s:

| Rectangle | Material | Lowest modes | Ring time (−60 dB) | Character |
|---|---|---|---|---|
| Blue plank 1.40 × 0.50 m | steel | 1324, 3649, 7153 Hz | 1.1 s | ringing bar |
| Yellow slab 1.00 × 0.35 m | aluminum | 1819, 5013 Hz | 0.9 s | bright ring |
| Purple block 0.30 × 0.45 m | glass | 8058 Hz | 0.13 s | tink |
| Teal pillar 0.50 × 1.20 m | wood | 1415, 3900 Hz | 0.10 s | clack |
| Orange square 0.60 × 0.60 m | plastic | 2536 Hz | 0.03 s | tick |
| Red square 0.80 × 0.80 m | rubber | 123, 338 Hz | 0.12 s | thud |

### Synthesizer

Each mode runs as a two-pole resonator, which produces an exact
exponentially decaying sine wave for two multiplications per sample:

```
y[n] = 2r·cos(ω)·y[n−1] − r²·y[n−2],   ω = 2πf / fs,  r = e^(−α / fs)
```

- **Voices:** 24. When all are busy, the one closest to finishing is
  replaced. A voice ends when its slowest mode drops below −80 dB (at most
  5 s).
- **Click-free start:** each mode starts at zero phase, so impacts don't
  click.
- **Mixing:** the voices are summed, passed through a DC blocker (which
  removes the offset of the contact pulses), then through a `tanh` soft
  limiter, so many simultaneous impacts never clip.
- **Threading:** `impact_sound_build()` and the coefficient computation run
  on the main thread. Only copying the finished voice into the pool happens
  under the audio device lock. Natively, the callback runs on SDL's audio
  thread; in the browser it runs on the main thread whenever Web Audio needs
  more samples.

---

## 13. Customizing

| To change… | Edit |
|---|---|
| Rectangles (position, size, color, material, number) | The `RECTANGLES` table at the top of `src/scene.c` |
| Material properties, or a new material | `src/material.c` (and its id in `include/material.h`). Its mass, bounce, friction and sound all follow. |
| Body depth (sets the masses) | `BODY_DEPTH` in `src/scene.c` |
| Impact speed of the restitution table | `CONTACT_REFERENCE_SPEED` in `include/contact.h` |
| Wall material | `BOUNDARY_MATERIAL` in `src/scene.c` |
| Gravity | `worldDef.gravity` in `physics_init()` (`src/physics.c`) |
| World height (5 m) | `PHYSICS_WORLD_HEIGHT` in `include/physics.h` |
| Friction and bounciness | Derived per pair. Change the inputs (`friction`, `yieldStrength`, `lossFactor`) in `src/material.c`, or the model in `src/contact.c`. |
| Drag feel | `DRAG_STIFFNESS_PER_KG`, `DRAG_DAMPING_PER_KG`, `MAX_DRAG_ACCELERATION` |
| Sound model (contact time, loudness, air damping) | Constants at the top of `src/impact_sound.c` |
| Number of voices, master gain | `AUDIO_MAX_VOICES` in `include/audio.h`, `MASTER_GAIN` in `src/audio.c` |
| Slowest impact that makes a sound | `PHYSICS_HIT_SPEED_THRESHOLD` in `include/physics.h` |
| Native window size | `DEFAULT_WIDTH` / `DEFAULT_HEIGHT` in `src/application.c` |
| Page look (background, title) | `web/shell.html` |

Adding a rectangle is a single line in the table:

```c
/*   x      y     width  height   color (r, g, b, a)    material                  */
{ 0.50f, 4.20f, 0.70f, 0.30f, { 46, 196, 182, 255}, MATERIAL_ALUMINUM }, /* mint bar */
```

`x` is a fraction of the world width (0 to 1), and `y`, `width` and `height`
are in meters. Its material sets both how it moves and how it sounds. To
create one at runtime, call
`scene_spawn_rectangle(&scene, x, y, w, h, color, MATERIAL_STEEL)`.

---

## 14. Reusing the modules

Each service module can be copied into another project on its own:

| Module | Depends on | Minimal use |
|---|---|---|
| `physics` | Box2D | `physics_init` → `physics_set_contact_table` (optional) → `physics_create_box` → `physics_step` + `physics_get_hits` each tick → `physics_destroy` |
| `renderer` | SDL2 | `renderer_init` → per frame `begin_frame` / `draw_rectangle` / `end_frame` |
| `contact` + `material` | nothing (libm) | `contact_restitution(a, b, speed)`, `contact_friction(a, b)`, `contact_duration(a, b, speed)` for any physics engine |
| `impact_sound` + `contact` + `material` | nothing (libm) | Fill an `ImpactDescription`, call `impact_sound_build()`, get a `ModalSound`. Works with any physics engine. |
| `audio` | SDL2 | `audio_init` → `audio_play(&modalSound)` → `audio_destroy`. Plays any modal sound, from any source. |
| `input` | SDL2 | `input_init(&in, handler)` with your own callbacks → `input_process` each frame |
| `scene` | the modules above + Flecs | The example-specific glue. Replace it for a different game or simulation. |

Conventions used throughout:

- `module_verb()` function names, with `module_init` / `module_destroy` pairs.
  `init` returns `bool`, and `destroy` is safe on a partially initialized or
  zeroed struct.
- State lives in a caller-owned struct (`Physics`, `Renderer`, …), not in
  globals, so you can create several instances.
- Physical quantities are in SI units (meters, seconds, kilograms); screen
  quantities are in pixels.
- C17, no compiler extensions. The code compiles cleanly with
  `-Wall -Wextra -Wpedantic`.

---

## 15. Troubleshooting

| Symptom | Fix |
|---|---|
| `'emcc' not found` | Install the Emscripten SDK in `~/emsdk` (see [Requirements](#2-requirements)) or set `EMSDK` |
| `'cmake' not found` | `sudo apt install cmake build-essential` |
| Blank page or a "both async and sync fetching" error | Open the page through `./serve.sh`, not `file://` |
| Black page, console shows `Stack overflow! Stack cookie has been overwritten` | The WebAssembly stack is too small. It's set with `-sSTACK_SIZE` in `CMakeLists.txt` (1 MB; Emscripten's default of 64 KB is too small for Flecs). Raise it if you add deep recursion or large local arrays. |
| Console shows `emscripten_set_main_loop_timing: ... main loop does not exist` | The SDL renderer was created before the main loop was registered. `application_run()` must call `emscripten_set_main_loop()` before `application_init()`. |
| Old version still showing | Hard-refresh with Ctrl+F5 |
| No sound | Click the page once. Also check the tab isn't muted. |
| Rubber sounds very quiet | Its lowest modes (about 120 to 340 Hz) are below what small laptop speakers reproduce well. Try headphones. |
| `Clock skew detected` warning | Harmless. It comes from building on a Windows drive (`/mnt/c`) from WSL. |
| Slow builds from WSL | Move the project into the Linux file system (for example `~/projects/`) |
| Native build: `SDL2Config.cmake` not found | `sudo apt install libsdl2-dev`, or build from an MSYS2 MinGW64 shell on Windows |
| Windows CMake from WSL can't find git | Add `"-DGIT_EXECUTABLE=C:/Program Files/Git/cmd/git.exe"` |

---

## Versions

| Component | Version |
|---|---|
| Box2D | v3.2.0 (pinned in `CMakeLists.txt`) |
| Flecs | v4.2.0 (pinned in `CMakeLists.txt`) |
| SDL2 | Emscripten port (browser) / system package (native) |
| C standard | C17 |
| CMake | ≥ 3.24 |
