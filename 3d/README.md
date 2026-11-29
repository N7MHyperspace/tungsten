# tungsten — 3D version

A physically based 3D simulation in the browser: C17 compiled to WebAssembly
with Emscripten, rendered with WebGL2 through SDL2. The goal is soft bodies
simulated by a custom physics library, thermal energy that changes their
mechanical properties, and sound that comes directly from the physics.

> **Status: phase 5 done; phases 6-9 planned ([roadmap](docs/roadmap.md)).**
> A workshop of real, manufacturable objects (steel rod, aluminium I-beam,
> copper bus bar, oak plank, rubber puck, PTFE sheet, a 12 V lead-acid
> battery, EPS foam, a silicone gel pad) falls, collides, comes to rest and
> can be dragged with a spring. Each body gets the right solver
> automatically: rigid + vibration modes for everything too stiff for a
> 60 Hz soft-body solver, tetrahedral FEM (three interchangeable solvers)
> for the soft gel pad. Every body carries heat:
> friction, damping and impacts warm it, heat conducts through bodies and
> contacts, and temperature changes the materials. Every body sounds: its
> vibration modes come from its own mesh and material, the solver's
> impacts and contacts drive them, and the sound reaches you through the
> room's air, from where the object is relative to the camera.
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
| **H** (hold) | Heat gun (1.5 kW, a hand-held hot-air gun) on the surface under the cursor |
| **T** | Temperature view (dark blue = room temperature, then red, orange, yellow, white at +300 K) |

Keys are read by **physical position**, so both keyboard layouts work
without settings. Looking up or down never makes you fly: movement stays
parallel to the floor, and up/down are separate keys. The camera stays 25 cm
away from every wall, the floor and the ceiling.

The HUD at the top left shows the solver, frame rate, cost of a physics step,
kinetic energy, heat produced, the hottest point and the air temperature,
and the **energy books**: how far motion + heat + heat lost to the walls has
drifted from its value at the last reset. It stays at zero.

### Tests and captures

The native build includes unit tests (camera, the physics library for
every solver, heat, and sound; `sound_test` prints a verdict for each of
the phase 4 hypotheses below):

```bash
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

Native builds can also render a set number of frames, save a screenshot and
quit (useful for visual checks):

```bash
TUNGSTEN_SOLVER=1 TUNGSTEN_CAPTURE=shot.bmp TUNGSTEN_CAPTURE_FRAMES=420 ./build/tungsten
```

`TUNGSTEN_TEMPERATURE_VIEW=1` turns the temperature view on, and
`TUNGSTEN_HEAT=1` aims the heat gun at the screen centre.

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
    APP --> AUDIO["audio<br/>device · readiness · pause<br/>compressor · limiter"]
    APP --> SOUND["sound<br/>modal analysis · bridge · acoustics"]
    SOUND --> PHYS
    AUDIO --> SOUND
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
| `physics/` | The physics library and its thermal model (next sections) |
| `sound/` | Modal analysis of each body's mesh, the physics → sound bridge, the acoustics engine (modes, contacts, room, ears); no SDL |
| `audio/` | Audio device, "is audio actually running", pause; renders the acoustics engine with a compressor and limiter |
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

### Rigid + modal solver and automatic selection (phase 5)

At real sizes a soft-body solver stepping at 60 Hz cannot resolve elastic
waves (steel would need 1.5 us substeps), and real objects of this size do
not visibly wobble anyway. Each body's dynamics is chosen automatically:

- **rigid + modal** when its stiffest element is above what the active
  soft solver resolves at its element size and step: rigid motion with
  substepped XPBD rigid-body contacts and friction (Mueller et al. 2020),
  the gyroscopic term by the implicit midpoint rule, and quasi-static
  deflection of its lowest vibration modes under contact loads;
- **soft** (FEM, one of the three solvers below) otherwise; in the
  workshop, only the silicone gel pad.

Soft and rigid bodies meet through a compliance set by the soft
material's local stiffness, used by both sides. Shapes come from a
geometry builder (`physics/shape.h`: boxes, cylinders, spheres, extruded
profiles such as an I-beam, unions and cuts, a material per region) and a
material bank with mechanical, thermal, acoustic and electrical
properties. Design, measured results and limitations:
[docs/phase5.md](docs/phase5.md).

### The three soft-body solvers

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

### Energy guard (all solvers)

A step may never end with more mechanical energy than it started with.
Unconverged iterations at impacts (a landing corner pushed out of the floor
before the rest of the body follows, crushing an element) and contacts that
start already penetrating can create energy. Such a step is projected back
onto its starting energy level (a standard *projection method*, Hairer,
Lubich & Wanner, *Geometric Numerical Integration*, IV.4):

1. the excess is removed from the kinetic energy relative to each body's
   centre of mass (momentum preserved);
2. what remains is stored in positions; they are relaxed along the
   Jacobi-preconditioned descent of the potential energy, with a line
   search that lands on the starting level (at most 2 cm per round).

Real dissipation (friction, damping, inelastic impacts) is untouched and
becomes heat. Measured on 30 random drops (rubber, steel and wood, random
orientation and height): **XPBD never rises above its starting energy
(0.0%)**; without the guard the excess averaged 224%.

### Honest limitations

- **Stiffness limits.** Real metals (E = 200 GPa) are far stiffer than any
  solver can resolve at 60 Hz. XPBD caps each body's modulus at what its
  substep resolves, rho (L / h)^2 (about 3x10^8 Pa for steel with 20 cm
  elements); above it XPBD stops simulating elasticity and becomes a
  projection whose energy is meaningless. The energy-momentum solver caps
  Young's modulus at 2x10^8 Pa and VBD at 2x10^7 Pa (Gauss-Seidel moves
  whole bodies slowly when each vertex is held by very stiff neighbours).
  Above the cap a body behaves like a softer material of the same density;
  deformation under gravity stays a fraction of a percent.
- **XPBD energy is guaranteed not to rise, not to be conserved.** XPBD still
  dissipates numerically (about 94% of a free vibration in 2 s); the guard
  only prevents creation. For energy-accurate dynamics use the
  energy-momentum solver.
- **The guard can leave a node past a wall for one step.** Relieving a
  crushed corner sometimes needs a node to move up to ~2.5 cm past the
  floor; XPBD's hard contact puts it back in the next substep. Clamping it
  immediately would re-crush the element and restore the excess, so it is
  allowed.
- **VBD is only partly covered by the guard.** Its excess sits in stiff
  penalty contact springs that the simple relaxation cannot fully unwind
  (30 random drops: still 60-130% transient excess). The energy ledger keeps
  the books exact anyway (the excess becomes a temporary debt), but VBD's
  transient energy is not bounded.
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

## Heat

`src/physics/thermal.c` gives every mesh node a temperature (stored in
double precision: the energy books need micro-kelvin resolution) and its
share of the body's heat capacity (m c_p).

```mermaid
flowchart LR
    subgraph MECH["Mechanics (one step)"]
        STEP["solver step"]
        LOST["mechanical energy lost<br/>(before - after)"]
    end

    LEDGER[("ledger<br/>pending energy")]

    subgraph WHERE["Placed in proportion to"]
        FR["friction work<br/>at sliding contacts"]
        DA["damping power<br/>per element"]
        IM["impact energy m v^2<br/>at contacts hit"]
    end

    subgraph HEAT["Temperatures"]
        NODES["nodes (m c_p)"]
        AIR["room air"]
        WALLS["walls<br/>(reservoir, 20 C)"]
    end

    STEP --> LOST --> LEDGER --> WHERE --> NODES
    NODES -- "conduction (FEM)" --> NODES
    NODES -- "contact conductance 2 a k" --> NODES
    NODES -- "contact with walls" --> WALLS
    NODES -- "convection 10 W/m2K" --> AIR
    NODES -- "radiation (emissivity)" --> WALLS
    AIR -- "convection" --> WALLS
    NODES -. "expansion, E(T), damping(T),<br/>glass transition" .-> STEP
```

**Energy conservation.** Each step the world measures the mechanical energy
(kinetic + gravity + elastic + spring) before and after the solver. The
difference goes through a **ledger** into heat. A solver that briefly
creates energy (XPBD's contact handling does, by a few hundred joules during
impacts) leaves a debt that later dissipation repays, so heat never exceeds
what was really lost. Material changes with temperature (expansion,
stiffness) alter the elastic energy; that thermoelastic exchange is taken
from or given to the heat. Heat leaving into the walls is counted. The
result:

```
motion + heat in bodies and air + heat into walls + pending
    - work you did with the drag spring - heat gun input  =  constant
```

The tests check this to better than 0.01 J for all three solvers.

**Where heat appears.** The amount is the solver's actual dissipation; the
location follows the mechanisms, in proportion to their local estimates:

- **friction work** at sliding contacts, split between the two surfaces by
  thermal effusivity sqrt(k rho c_p) (Blok's partition: steel on concrete
  heats the concrete side more, rubber on steel heats the rubber);
- **material damping** in each element (damping stress times strain rate);
- **impacts**, at the contacts that were hit, mostly into the softer side.

**Heat transfer.** Conduction inside bodies uses linear finite elements on
the same tetrahedra. Touching bodies exchange heat through the Hertz contact
area (constriction conductance 2 a k). Surfaces lose heat to the room air by
convection and to the walls by radiation (each material's emissivity). The
air, with its own heat capacity, loses heat to the walls.

**Temperature changes the materials** (before every step, per element):

| Effect | Model | Example |
|---|---|---|
| Thermal expansion | rest shape scaled by 1 + alpha dT | aluminum +100 K: +0.69% volume (test) |
| Stiffness | E(T) = E0 (1 + s_E dT) | metals and wood soften; **rubber stiffens** (entropic elasticity, Gough-Joule) |
| Damping | eta(T) = eta0 (1 + s_eta dT) | warm rubber is bouncier, warm plastic more damped |
| Glass transition | smooth step to ~0.1% of E above T_soft | ABS above 105 C becomes rubbery and sags (test) |

### Thermal properties

| Material | k (W/m K) | c_p (J/kg K) | alpha (1/K) | Emissivity | s_E (1/K) | Softening |
|---|---|---|---|---|---|---|
| steel | 50 | 490 | 12e-6 | 0.30 | -2.6e-4 | |
| aluminum | 167 | 896 | 23e-6 | 0.10 | -5e-4 | |
| glass | 1.0 | 840 | 9e-6 | 0.92 | -1e-4 | 820 K |
| wood | 0.17 | 1700 | 5e-6 | 0.90 | -3e-3 | |
| plastic (ABS) | 0.17 | 1400 | 90e-6 | 0.90 | -4e-3 | 378 K (Tg) |
| rubber | 0.15 | 2000 | 200e-6 | 0.90 | +3.4e-3 | |
| concrete (walls) | 1.7 | 880 | 10e-6 | 0.90 | | |

### Tests (`tests/thermal_test.c`)

| Test | Result |
|---|---|
| Hot end of an isolated aluminum bar | heat conserved exactly; temperature range 100 K to 42 K in 30 s |
| Rubber cube dropped, all three solvers | energy books exact (error < 0.01 J); heat = mechanical energy lost |
| Steel block sliding on concrete at 0.92 m/s | friction makes ~540 W of heat (mu_k m g v = 640 W; the rest of the dissipation goes to the other mechanisms) |
| Aluminum +100 K | volume +0.690% (theory 0.692%) |
| ABS cube at 140 C | sags 0.75 mm below its expanded size under its own weight |
| Rubber cube at 100 C | stiffer: sags less than at 20 C |
| Heat gun 10 kW for 2 s | 20 kJ in, all accounted for |

### Honest limitations

- **Heat is slow, as in reality.** Friction from dragging warms a contact
  by fractions of a kelvin, and heat diffuses over centimetres per minute;
  the 1.5 kW heat gun warms the small objects within seconds.
- **Mesh resolution.** One temperature per node, nodes 5 to 30 mm apart:
  hot spots are as wide as an element.
- **XPBD contacts are not energy-consistent.** During impacts they create a
  few hundred joules; the ledger absorbs it, so heat is still correct, but
  the energy-momentum solver is the one to use for energy studies.

---

## Sound

```mermaid
flowchart LR
    MESH["body mesh +<br/>true material"] --> MODAL["modal analysis<br/>K φ = ω² M φ<br/>(once, at load)"]
    SOLVER["solver step<br/>contacts · velocities"] --> BRIDGE["sound_scene<br/>per physics step"]
    THERMAL["temperatures"] --> BRIDGE
    MODAL --> BRIDGE
    BRIDGE -->|"bodies: f(T), damping(T), radiation"| ENGINE["acoustics<br/>48 kHz"]
    BRIDGE -->|"impacts: impulse on the modes"| ENGINE
    BRIDGE -->|"contacts: Hertz spring, friction, texture"| ENGINE
    CAMERA["camera"] -->|"listener: ears, right axis"| ENGINE
    ENGINE --> ROOMAIR["air: 343 m/s, 1/r,<br/>6 wall images, ITD + head shadow"]
    ROOMAIR --> OUT["compressor · limiter · speakers"]
```

- **Why separate modes.** The solver cannot sing: it steps at 60 Hz
  (nothing above 30 Hz) and runs stiff materials softer than real. Each
  body therefore gets a linear vibration model of **its own tetrahedral
  mesh with the true material**: the stiffness matrix of linear elasticity
  (the Neo-Hookean tangent at rest), the lumped masses, and the generalized
  eigenproblem solved densely once at load (Householder + QL). The six
  rigid modes are dropped; up to 24 elastic modes below 16 kHz are kept.
  Mode shapes rotate with the body (rotation from shape matching).
- **Impacts.** A contact pair closing faster than 0.3 m/s is an impact. Its
  impulse is measured from the body's own momentum change, m (Δv − g dt),
  over three steps. That is exact whatever contact model the solver uses.
  The impulse is shared among the pair's contact points by force and
  projected on each mode's shape there along the normal. The real Hertz
  contact duration filters it, so stiff pairs excite high modes and soft
  ones only low modes. A rigid-body acceleration pulse is added.
- **Persistent contacts** become one acoustic contact per touching pair: a
  Hertz spring between the two bodies' modes (vibration passes from body to
  body), energy lost into the concrete walls, a Stribeck friction law driven
  by the solver's normal force and slip speed, roughness texture noise and
  diffuse high-frequency vibration (statistical energy analysis). Slip below
  2 cm/s counts as resting.
- **Temperature** changes pitch through the same law as the solver's
  stiffness, f ∝ √E(T), and the damping through the loss factor's law.
- **Room and listener.** Each body radiates with its modes' radiation
  efficiency. The sound travels at 343 m/s, falls off as 1/r, and reflects
  on the six faces of the room (first-order image sources, concrete
  absorption). It reaches two ears 18 cm apart on the camera's right axis,
  each with its own delay, plus a simple head shadow. Moving the camera or
  the objects changes where the sound comes from.

### Hypotheses and results (`tests/sound_test.c`)

Written before the implementation, then measured:

| # | Hypothesis | Measured | Verdict |
|---|---|---|---|
| H1 | The solver's own motion cannot provide sound: too slow and too soft | Physics Nyquist 30 Hz; lowest modes with the true material: steel 2614 Hz, wood 2046 Hz, rubber 46 Hz (XPBD's capped stiffness would put steel at 99 Hz) | confirmed |
| H2 | 20 cm linear tets make modes 20–60% too high | 1.4 m steel bar, first bending mode against beam theory (529 Hz): **+43%** on the 20 cm game mesh, −2% on a 7 cm mesh | confirmed |
| H3 | Onsets quantized to the 60 Hz step (≤ 16.7 ms) | XPBD and VBD 17.3 ms **early** (contact is detected at the start of the step, ahead of touch); implicit 0.5 ms | confirmed (one step, but early rather than late) |
| H4 | No false impacts once resting | XPBD 0, VBD 0; implicit **11**: the energy-momentum solver keeps a steel block rocking on its corners for seconds (about 20–40 J of motion at 4–5 s), and those are real re-strikes | refuted for the implicit solver (physics, not the bridge) |
| H5 | No phantom scraping at rest | XPBD and VBD silent (−726 and −487 dB); implicit −51 dB below the impact with 106 sliding steps, the same rocking | refuted for the implicit solver |
| H6 | +100 K: rubber pitch +16%, steel −1.3% | rubber +15.8%, steel −1.3% | confirmed |
| H7 | The solver barely changes the sound (within 30%) | impulse within **22%**; but peak pressure differs by **109%**: each solver spreads the impact over different contact points and steps, which excites the modes differently | half: impulses agree, the excitation pattern does not |
| H8 | Sound < 30% of a core in WebAssembly; modal analysis < 1 s | **21%** of one core (wasm, node); 9% native. Modal analysis of the 6 bodies (144 modes) **1.2 s** in wasm, 0.6 s native | half: run time yes, load time no |

### Honest limitations

- **Absolute pitch is approximate.** Linear tetrahedra at 20 cm are too
  stiff in bending: low modes are about 40% sharp, and the meshes resolve
  nothing realistic above a few kHz (higher detail is the statistical
  diffuse noise, not modes).
- **Modes are linear around the rest shape.** They rotate with the body
  but don't change when it is strongly deformed (squashed rubber).
- **Timing:** onsets are quantized to the 60 Hz physics step (up to
  ~17 ms, below what most people notice).
- **The sound depends on the solver's contact pattern.** For the same drop
  the impulse agrees within 22%, but loudness and timbre differ by up to
  about 2×. The implicit solver keeps resting steel rocking and clicking
  for seconds, because it hardly dissipates.
- **Load time:** 1.2 s of modal analysis when the page starts (dense
  eigensolver, O(n³)). Reset (R) reuses the modes, so it is instant.
- **Room acoustics** are first-order reflections only (no late reverb); the
  head model is ears 18 cm apart with a level shadow, not an HRTF.
- **Very loud by nature:** a 0.5 t steel block dropped 1 m peaks near
  580 Pa (149 dB) at 4 m. Realistic in magnitude; the compressor and
  limiter keep it listenable.

---

## Roadmap

| Phase | Content | Status |
|---|---|---|
| 1 | Repository split (2d/ and 3d/), WebGL2 renderer, room, camera, start gate, tab pause | **done** |
| 2 | Custom soft-body physics library: tetrahedral FEM bodies, three interchangeable solvers behind one interface (XPBD, energy-momentum, Vertex Block Descent), collisions with the room and between bodies, left-drag spring, energy and momentum tests | **done** |
| 3 | Thermal energy in every volume: heat from friction, damping and impacts with exact energy books; conduction inside and between bodies, into the walls; convection and radiation; expansion, temperature-dependent stiffness and damping, glass transition; heat gun and temperature view | **done** |
| 4 | Audio from the physics itself: vibration modes computed from each body's own tetrahedral mesh (stiffness and mass, so temperature changes the pitch), driven directly by the solver's contact forces, impacts and friction; vibration passing between touching bodies; sound travelling through the room's air with wall reflections to the listener at the camera | **done** |
| 5 | Engine foundations: geometry builder, material bank (with electrical properties), material per element, scalable modal analysis (Lanczos), rigid + modal solver, automatic solver choice, realistic workshop scene ([details](docs/phase5.md)) | **done** |
| 6-9 | Sliding sound and regime maps; charges, triboelectricity, sparks; currents, battery, arcs; magnetism ([roadmap](docs/roadmap.md)). New needs (air as a compressible medium, explosions, radiation, instruments, assets, fittings and functional parts) are collected in [docs/needs.md](docs/needs.md) and will reshape this plan | planned |
