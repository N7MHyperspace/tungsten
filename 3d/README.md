# tungsten — 3D version

A physically based 3D simulation in the browser: C17 compiled to WebAssembly
with Emscripten, rendered with WebGL2 through SDL2. The goal is soft bodies
simulated by a custom physics library, thermal energy that changes their
mechanical properties, and sound that comes directly from the physics.

> **Status: phase 2 of 4.** A custom soft-body physics library with three
> interchangeable solvers runs the scene: six boxes of real materials fall,
> collide, stack and can be dragged with a spring. Thermal effects (phase 3)
> and physics-coupled sound (phase 4) come next.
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
| **Left mouse** drag | Pull an object with a spring (on a plane facing you, at the grabbed depth) |
| **1** / **2** / **3** | Solver: XPBD / energy-momentum / Vertex Block Descent (switch any time) |
| **R** | Reset the scene |

Keys are read by **physical position**, so both keyboard layouts work
without settings. Looking up or down never makes you fly: movement stays
parallel to the floor, and up/down are separate keys. The camera stays 25 cm
away from every wall, the floor and the ceiling.

The HUD at the top left shows the solver, frame rate, cost of a physics step
and the energy of the scene.

### Tests and captures

The native build includes unit tests (camera, and the physics library for
every solver):

```bash
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

Native builds can also render a set number of frames, save a screenshot and
quit (useful for visual checks):

```bash
TUNGSTEN_SOLVER=1 TUNGSTEN_CAPTURE=shot.bmp TUNGSTEN_CAPTURE_FRAMES=420 ./build/tungsten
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

The simulation uses a **fixed 60 Hz step** (the solvers substep inside it)
with an accumulator, capped at 0.1 s per frame. If a solver is slower than
real time, the app runs at most one or two steps per frame and drops the
backlog, so the simulation slows down instead of freezing the page. The
camera moves in real time, so it stays smooth at any display rate.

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
    APP --> SCENE["world/scene<br/>soft bodies · drag · surface mesh"]
    SCENE --> PHYS["physics library<br/>(see below)"]
    SCENE --> MESH
    SCENE --> CAMERA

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
| `world/` | The closed room, and the scene: soft bodies, drag spring, per-frame surface mesh |
| `physics/` | The physics library (next section) |
| `audio/` | Audio device, "is audio actually running", pause |
| `app/` | Lifecycle, start gate, visibility, frame loop |

The modules communicate through plain values and small callback interfaces,
not shared globals. For example, input reports pointer events through a
`PointerHandler`, and the renderer draws whatever `Mesh` it is given.

---

## Physics library

`src/physics/` is a standalone C library: no SDL, no OpenGL, its own CMake
target (`tungsten_physics`) and test suite. Everything is a **soft body**:
bodies are meshes of tetrahedra made of the stable Neo-Hookean material, with
the real material properties of the 2D version (steel, aluminum, glass, wood,
plastic, rubber; the room is concrete).

```mermaid
flowchart TB
    subgraph INPUTS["Shared by every solver"]
        MAT["material + contact_model<br/>E, nu, rho, damping, friction, restitution"]
        MESH["tetmesh<br/>box to conforming tetrahedra + closed surface"]
        NH["neohookean<br/>energy, stress, tangent"]
        COL["collision<br/>spatial hash: node-wall, node-surface"]
    end

    WORLD["world<br/>nodes, tetrahedra, surfaces, bodies,<br/>contacts, drag spring, energy, picking"]

    subgraph SOLVERS["solver.h: one interface (step, destroy)"]
        XPBD["XPBD + FEM<br/>energy constraint per tetrahedron<br/>small steps"]
        EM["Energy-momentum FEM<br/>discrete gradient, Newton + MINRES"]
        VBD["Vertex Block Descent<br/>implicit Euler, symmetric Gauss-Seidel<br/>+ Chebyshev"]
    end

    INC["incremental<br/>penalty, damping, friction terms"]

    MAT --> WORLD
    MESH --> WORLD
    WORLD --> COL
    WORLD --> SOLVERS
    NH --> SOLVERS
    INC --> EM
    INC --> VBD
    EM -. "steps that do not converge" .-> VBD
```

The world owns all state; solvers only own caches. That is why switching
solver (keys 1/2/3) never changes the scene, only the algorithm.

### The three solvers

| | XPBD + FEM | Energy-momentum FEM | Vertex Block Descent |
|---|---|---|---|
| Method | Extended position-based dynamics; each tetrahedron is one constraint whose energy is its Neo-Hookean strain energy (C = sqrt(2 V Psi), compliance 1); 16 substeps of one pass | Implicit time integration with a **discrete gradient** (Gonzalez), so energy is conserved exactly by construction; Newton with the exact tangent, MINRES inner solve, adaptive step splitting | Implicit Euler as a minimization, one 3x3 Newton step per vertex (Chen, Macklin et al. 2024), symmetric sweeps, Chebyshev acceleration |
| Energy (free elastic motion, 2 s) | dissipates (94% lost) | **conserved: 0.08% drift** | dissipates (92% lost) |
| Linear momentum | exact (0.03%) | exact (0.08%) | approximate (drifts when not converged) |
| Contacts | projection: no penetration | smooth (C2) penalty | penalty |
| Cost, scene of 1500 tetrahedra (WebAssembly) | **2.7 ms/step**: real time | about 55 ms/step with the app's interactive settings: slow motion | 24 ms/step: slightly slower than real time |
| Use it for | interaction (default) | accuracy, energy studies | robustness, comparisons |

Measured by `tests/physics_test.c`, which also checks for each solver: a
closed outward mesh, an extreme 10% volume change of rubber staying bounded,
rubber and steel cubes dropped from 1 m landing at the right height, a rubber
cube resting on a wooden block, and picking plus the drag spring lifting a
45 kg cube by 1 m.

### Honest limitations

- **Stiffness limits.** Real metals (E = 200 GPa) are far stiffer than any
  iterative solver can resolve at 60 Hz. XPBD uses the real moduli (stiff
  materials behave rigidly by projection). The energy-momentum solver caps
  Young's modulus at 2x10^8 Pa, and VBD at 2x10^7 Pa (Gauss-Seidel moves
  whole bodies slowly when each vertex is held by very stiff neighbours).
  Above the cap, a body behaves like a softer material of the same density;
  at these values deformation under gravity is still a fraction of a percent.
- **Near incompressibility.** Rubber (nu = 0.49) makes the bulk stiffness 50x
  the shear stiffness, which slows Newton and block solvers ("volumetric
  locking"). The two optimization-based solvers cap Poisson's ratio at 0.45.
- **The energy-momentum solver is slow in the browser.** Exact conservation
  needs tightly converged solves. The library defaults are accurate (and
  used by the tests); the app uses fewer iterations so the scene runs in
  slow motion. Steps that still do not converge, typically hard impacts, are
  computed by an implicit Euler (VBD) step, which can only remove energy, never
  add it.
- **Resting contacts are inelastic.** Impacts slower than about 2 g dt are
  treated as fully inelastic (as XPBD does), otherwise stacks keep chattering.
- **Single precision.** Positions are 32-bit floats; with nearly
  incompressible materials, rounding limits how far Newton can converge.

---

## Roadmap

| Phase | Content | Status |
|---|---|---|
| 1 | Repository split (2d/ and 3d/), WebGL2 renderer, room, camera, start gate, tab pause | **done** |
| 2 | Custom soft-body physics library: tetrahedral FEM bodies, three interchangeable solvers behind one interface (XPBD, energy-momentum, Vertex Block Descent), collisions with the room and between bodies, left-drag spring, energy and momentum tests | **done** |
| 3 | Thermal energy in every volume (heat from friction, damping and deformation; conduction between touching bodies; exchange with air), with temperature-dependent stiffness and damping | next |
| 4 | Audio from the physics itself: the soft-body meshes are the vibrating structures, contact forces drive them directly, and 3D sound reaches the listener at the camera | |
