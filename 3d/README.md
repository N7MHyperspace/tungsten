# tungsten — 3D version

A physically based 3D simulation in the browser: C17 compiled to WebAssembly
with Emscripten, rendered with WebGL2 through SDL2. The goal is soft bodies
simulated by a custom physics library, thermal energy that changes their
mechanical properties, and sound that comes directly from the physics.

> **Status: phase 1 of 4.** The foundation is in place: renderer, closed room,
> first-person camera, start-up and tab handling. The six boxes are static
> placeholders until the physics library arrives in phase 2.
> The 2D version lives in [`../2d`](../2d/README.md).

---

## Cheat sheet

Run from this `3d/` folder in a Linux/WSL shell.

```bash
./build.sh          # WebAssembly build -> build-wasm/
./serve.sh          # then open http://localhost:8000/tungsten.html
```

| Command | Effect |
|---|---|
| `./build.sh` | WebAssembly build, full-window page |
| `./build.sh wasm --console` | Emscripten's default page with a text console, for debugging |
| `./build.sh native` | Desktop build in `build/` (needs SDL2 and OpenGL development files) |
| `./build.sh clean` | Delete `build/` and `build-wasm/` |
| `BUILD_TYPE=Debug ./build.sh` | Debug build |
| `./serve.sh 9000` | Serve on another port |

### Controls

| Input | Action |
|---|---|
| **Right mouse** (hold) | Look around (the pointer is locked while held) |
| While holding it: **Z Q S D** (AZERTY) / **W A S D** (QWERTY) | Move forward / left / back / right, parallel to the floor |
| While holding it: **Space** / **A** (AZERTY) or **Q** (QWERTY) | Move up / down |
| **Left mouse** drag | Pull an object with a spring (phase 2) |

Keys are read by **physical position**, so both keyboard layouts work
without settings. Looking up or down never makes you fly: movement stays
parallel to the floor, and up/down are separate keys. The camera stays 25 cm
away from every wall, the floor and the ceiling.

### Tests

The native build includes unit tests:

```bash
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

---

## How it starts and pauses

Two problems are handled explicitly:

- **Audio taking time to start.** Browsers only start audio after a click,
  and the `AudioContext` then resumes asynchronously. The app therefore
  waits: the page shows *Loading…*, then *Click to start*. The click resumes
  audio inside the browser's own event handler, and the simulation begins
  only once audio is actually running (or after 3 s without it). No
  sound from the first moments is lost.
- **Switching tabs.** A hidden tab stops receiving frames. The app now
  *pauses*: the simulation stops, audio is paused, and held buttons and keys
  are released so nothing stays stuck. On return, the clock restarts from
  zero, so the time spent away is never simulated.

```mermaid
stateDiagram-v2
    [*] --> Starting: initialized
    Starting --> Running: clicked + audio running<br/>(native: immediately)
    Running --> Paused: tab hidden / window minimized
    Paused --> Running: visible again<br/>(clock restarted)
    Running --> [*]: window closed
```

The simulation uses a **fixed 120 Hz step** with an accumulator, capped at
0.1 s per frame. The camera moves in real time, so it stays smooth at any
display rate.

---

## Architecture

```mermaid
flowchart TB
    MAIN["app/main.c"] --> APP["app<br/>lifecycle · loop · fixed step"]

    APP --> INPUT["input<br/>mouse · keys (scancodes)"]
    APP --> CAMERA["view/camera<br/>yaw · pitch · bounded moves · rays"]
    APP --> ROOM["world/room<br/>closed volume"]
    APP --> RENDER["render/renderer<br/>lit shader · grid"]
    APP --> AUDIO["audio<br/>device · readiness · pause"]

    RENDER --> MESH["render/mesh<br/>builder · GPU upload"]
    ROOM --> MESH
    MESH --> GL["platform/gl<br/>WebGL2 / OpenGL 3.3 loader"]
    RENDER --> GL

    CAMERA --> MATH["core/math3d<br/>Vec3 · Quat · Mat4"]
    ROOM --> MATH

    subgraph LIBS["Libraries"]
        SDL[("SDL2")]
        GLAPI[("WebGL2 / OpenGL")]
    end

    INPUT --> SDL
    AUDIO --> SDL
    GL --> GLAPI
```

| Folder | Responsibility |
|---|---|
| `core/` | Math (header-only): vectors, quaternions, column-major matrices |
| `platform/` | OpenGL access: WebGL2 functions in the browser, run-time loading of OpenGL 3.3 natively. Shaders use the shared GLSL ES 3.00 / GLSL 3.30 subset. |
| `render/` | Meshes (CPU builder → GPU buffers, updatable every frame) and the renderer |
| `view/` | First-person camera: look, movement parallel to the floor, bounds, picking rays |
| `input/` | SDL events → looking, movement, pointer callbacks for dragging |
| `world/` | The closed room the scene lives in |
| `audio/` | Audio device, "is audio actually running", pause |
| `app/` | Lifecycle, start gate, visibility, frame loop |

The modules communicate through plain values and small callback interfaces,
not shared globals. For example, input reports pointer events through a
`PointerHandler`, and the renderer draws whatever `Mesh` it is given.

---

## Roadmap

| Phase | Content | Status |
|---|---|---|
| 1 | Repository split (2d/ and 3d/), WebGL2 renderer, room, camera, start gate, tab pause | **done** |
| 2 | Custom physics library, extensible and dimension-agnostic: tetrahedral soft bodies with three interchangeable solvers behind one interface (XPBD with FEM energies, implicit variational FEM, Vertex Block Descent), collisions with the room and between bodies, left-drag spring joints, energy tests | next |
| 3 | Thermal energy in every volume (heat from friction, damping and deformation; conduction between touching bodies; exchange with air), with temperature-dependent stiffness and damping | |
| 4 | Audio from the physics itself: the soft-body meshes are the vibrating structures, contact forces drive them directly, and 3D sound reaches the listener at the camera | |
