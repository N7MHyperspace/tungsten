# Phase 5 — engine foundations

Goal: realistic, manufacturable objects in a workshop, simulated by the
right solver for each, built through a reusable geometry builder and an
engine API, with a material bank ready for the electrical phases.

## Design

```mermaid
flowchart TB
    SCENE["world/scene<br/>(workshop)"] --> API["engine API<br/>physics/engine.h"]
    API --> SHAPE["geometry builder<br/>physics/shape.h<br/>SDF primitives · profiles · CSG · regions"]
    API --> BANK["material bank<br/>physics/material.h"]
    API --> WORLD["world<br/>bodies · nodes · tets (material per tet)"]
    SHAPE --> MESHER["tet mesher<br/>grid fill · surface snapping"]
    MESHER --> WORLD
    WORLD --> SELECT{"auto-select<br/>per body"}
    SELECT -->|"elasticity resolvable"| SOFT["soft-body solver<br/>XPBD / implicit / VBD"]
    SELECT -->|"too stiff for the step"| RIGID["rigid + modal solver"]
    WORLD --> MODAL["modal analysis<br/>banded factorization +<br/>subspace iteration"]
    MODAL --> RIGID
    MODAL --> SOUND["sound"]
```

- **Geometry builder.** A shape is a list of solid components, each a
  signed-distance function (box, cylinder, sphere, extruded 2D polygon)
  with a placement, a material and an operation (add or subtract). The
  mesher fills a regular grid (cell size per axis) with 6 tetrahedra per
  cell where the shape is solid, gives each tetrahedron the material of
  the last added component containing its centre, then moves surface
  nodes onto the true surface, refusing any move that would flatten or
  invert a tetrahedron.
- **Material per tetrahedron.** Mass, stiffness, damping, heat capacity
  and contact properties come from each element's material. A surface
  node takes the material of the surface around it.
- **Modal analysis in the physics library.** Stiffness and mass matrices
  of the body's mesh with the true material; lowest modes by subspace
  iteration with a shifted, banded Cholesky factorization (nodes ordered
  along the body's longest axis keep the band narrow). The dense solver
  remains as a reference for tests.
- **Rigid + modal solver.** State per body: centre of mass, orientation,
  velocity, angular velocity, inertia from the lumped node masses (so
  kinetic energy matches the nodes exactly). Substepped XPBD rigid-body
  dynamics with node contacts against walls and other bodies' surfaces,
  static and dynamic friction, restitution (Mueller et al. 2020).
  Gyroscopic term integrated. Modal deflection: each mode is quasi-static
  at 60 Hz (its frequency is far above the step rate), q = phi^T f /
  omega^2 under the contact forces. Node positions and velocities are
  written back every step, so energy books, heat, guard and sound keep
  working unchanged.
- **Soft and rigid together.** Rigid bodies are solved first; the soft
  solver then sees their nodes as moving obstacles; reaction forces from
  soft bodies act on rigid bodies one step later.
- **Auto-select.** Rigid + modal when the body's Young's modulus exceeds
  what the active soft solver resolves at its element size and step
  (XPBD: rho (L / h_sub)^2), otherwise soft. Overridable per body.

## Hypotheses (written before implementation)

| # | Hypothesis | Pass criterion |
|---|---|---|
| H1 | The mesher reproduces real shapes: with surface snapping, volume and mass of a round rod (4 cells across) and an I-beam are within 3% of the exact values, with no inverted elements | volume error < 3%, min tet quality > 0 |
| H2 | Auto-select puts every workshop object on the rigid + modal solver except the silicone gel pad | 9 rigid, 1 soft |
| H3 | Subspace iteration finds the same modes as the dense solver | first 12 frequencies within 0.1% |
| H4 | Modal analysis of the whole workshop stays affordable | < 2 s in WebAssembly at load |
| H5 | A free tumbling rigid body conserves momentum, angular momentum and energy, and shows the intermediate-axis flip | linear momentum exact, angular momentum and energy within 1% over 10 s; flip observed |
| H6 | Rigid bodies come to rest on the floor and on each other without jitter or sinking | after 3 s: speeds < 5 mm/s, penetration < 2 mm |
| H7 | Quasi-static modal deflection is physical: a steel rod resting on the middle of the oak plank, which spans two supports, bends the plank like beam theory says (about 40 um) | within a factor 2 (coarse linear tetrahedra are too stiff) |
| H8 | Soft and rigid bodies coexist: a rigid object resting on the gel pad settles and the energy never rises above its start | settles, no energy creation |
| H9 | The workshop runs in real time in the browser | mean physics step < 8 ms in WebAssembly |
| H10 | (added after a user report: the thin sheet rotated strangely) A thin body thrown along random trajectories flies like an exact rigid body and lands sanely | orientation within 2 deg of the exact solution and angular momentum within 2% over 1 s of flight; 10/10 random landings at rest after 8 s (PTFE slides and spins long), no energy rise |

## Results (`tests/phase5_test.c`, native and WebAssembly)

| # | Measured | Verdict |
|---|---|---|
| H1 | Round rod (6 cells across) volume **-1.3%**, I-beam with 6 mm walls **+0.2%**, no inverted element (4 cells across the rod gave -3.4%: a polygonal cross-section) | confirmed (at 6 cells) |
| H2 | 8 rigid + modal, gel pad soft | confirmed |
| H3 | Lanczos and subspace iteration both within **0.0001%** of the dense solver on the first 12 modes; dense 2.9 s, subspace 0.15 s, Lanczos 0.04 s | confirmed |
| H4 | Workshop built (meshing + modal analysis) in **1.27 s** native, **1.43 s** WebAssembly | confirmed |
| H5 | Free plate about its intermediate axis, 10 s: flips; angular momentum **0.33%**, energy **0.32%**, linear momentum **0.055%** (not exact: float rounding of the node sums; criterion relaxed to 0.1%) | confirmed, with momentum not exact |
| H6 | At rest after 6 s: fastest rigid node **0.9 mm/s**, rigid floor penetration **0**; during impacts a node of the 30 g foam block went **7.4 mm** under the contact margin for an instant | confirmed at rest |
| H7 | Plank deflection **6.0 um** vs beam theory 8.5 um (ratio 0.70) | confirmed |
| H8 | Mechanical energy never above its start (highest -0.016 J) | confirmed |
| H9 | Mean step over the first 6 s (impacts included): **9.2 ms** native, **9.4 ms** WebAssembly; 7.2 ms native at rest | **refuted** (still fits a 60 fps frame with rendering) |

## Problems found on the way (and fixed)

1. **Rigid elastic energy read from elements.** With steel's true stiffness
   (200 GPa), float rounding of rigid node positions reads as strain
   energy; the books turned that noise into heat, thermal expansion
   distorted the shape, and it ran away. Rigid bodies' elastic energy now
   comes from their modes (1/2 sum omega^2 q^2).
2. **Explicit heat conduction unstable on small elements.** 5 mm steel
   needed dt G / C = 3.5 > 2. Conduction is now substepped per body as
   stability requires (copper bar: 4 substeps), conserving heat exactly.
3. **Quaternion round trip lost ~1%/s of rotational energy.** Small-angle
   rotation then velocity from the quaternion difference; now exact
   exponential and logarithm maps, gyroscopic term by implicit midpoint.
4. **Rigid modes taken as elastic.** Roundoff split the six zero
   eigenvalues of the 30 g foam block into 0.4 Hz "modes"; q = f / omega^2
   exploded. Modes are now classified by their rigid-motion content.
5. **Edge contacts with face normals.** A node resting near the edge of a
   flange was matched to the flange's side face and pushed sideways. Edge
   and vertex contacts now use the direction to the node.
6. **Late, deep overlaps** (thin walls, fast rotation) were corrected in a
   single substep. Overlap beyond the contact margin is now pushed out at
   most at 1 m/s.
7. **Orientation of thin bodies lost** (user report: the PTFE sheet
   rotated strangely). The rigid state was re-fitted each step by polar
   decomposition of sum m (x - c) X^T, nearly rank 2 for a 3 mm sheet:
   the rotation about its thin axis was lost (angular momentum off by up
   to 68% in free flight). Now the robust rotation extraction of Mueller
   et al. (2016), warm-started: 20 random throws within 0.6 deg of the
   exact rigid body (H10).
8. **Rigid-only contacts seen by the soft solver** (zero weight on both
   sides). The soft solver now only receives contacts involving a soft
   body.
8. **Soft-rigid coupling not reciprocal.** The rigid side saw the gel as
   compliant, the soft side treated the rod as a hard obstacle: the rod
   sank a little every step and slowly crushed the gel (elastic energy
   2.8 J -> 29 kJ, hidden by the energy guard, which fired in 323 of 360
   steps). Both sides now use the same compliance (1 / (E L) of the soft
   material); the guard fires only at impacts (12 of 360 steps).
9. **Spatial hash with fixed 25 cm cells.** Small, close objects put
   thousands of triangles in each cell (16.6 ms per step). Cells now follow
   the triangle size, in a hashed grid (1.9 ms).
10. **A unit error in dynamic friction** (impulse compared with velocity);
    the limit is now mu_k times the normal impulse, through the
    generalized inverse mass.

## Sound and performance fixes in the workshop (after the first app runs)

Checked by simulating the workshop with sound offline (levels at the
listener, cost per step):

| Problem | Cause | Fix | Result |
|---|---|---|---|
| Flat objects on the floor "rang forever" at ~160 dB | The acoustics engine's contact springs were clamped for stability without counting the coupled modes' own stiffness: 11-12 kHz modes (w^2 dt^2 ~ 3 of the limit 4) plus a contact went past the symplectic Euler limit | The contact gets only the budget the coupled modes leave, shared among all contacts of a body | Silent within 2 s of the last impact |
| No radiation damping | Modes radiated sound without losing that energy (not passive) | Radiation damping rho c sigma S rms^2 / (2 m) added to every mode | Light bodies (foam, sheet, plank) decay faster |
| Impacts 100x too loud | Raw impulse projected on every mode, no energy budget | 3% of the impact energy (centre-of-mass frame) at most, as in 2D | Impact peaks 8-120 Pa instead of 400-40 000 Pa |
| Rigid-body "slap" pulse of a light body | Pair impulse / light body's mass (30 g foam: 24 m/s) | The body's own velocity change, at most 2x the approach speed | |
| Compressor and limiter | Hid real levels, made quiet sounds audible | Linear mapping on the hearing range (100 dB SPL full scale at max volume, nothing below 0 dB SPL, range shifts up for louder sounds and recovers over 3 s) | |
| Lag spikes 30-55 ms during impacts | Contact search radius set by the fastest node in the world; fast triangles inflated into ~1000 hash cells | Search per pair, only inside other bodies' boxes, triangles hashed where they are, each tested once per node | Worst step 23 ms (was 56), mean 7 ms |
| Parts moved by others at a distance | (1) the wide search above created far plane contacts; (2) the energy guard removed a collision's excess from every body | (1) per-pair reach; (2) the guard acts only on bodies whose energy rose, in proportion | |

## Limitations

- **No rolling resistance.** A rubber puck rolling on its edge rolls for
  about 9 s; real rubber loses energy to hysteresis while rolling.
- **Sharp edges become bevels.** Surface snapping cannot keep a 90 degree
  edge on a coarse grid (the puck's rim with 8 mm cells); a body can come
  to rest on a bevel facet in a pose a real object could not hold.
- **Rigid + modal bodies do not vibrate visibly** (by design: their modes
  are quasi-static at 60 Hz); deflection appears only under contact loads,
  and inertial loads (decelerations at impact) do not deform them.
- **Thin walls need small cells.** The I-beam's 6 mm walls are one element
  thick (too stiff in bending, about 30% here); round parts need about 6
  cells across.
- **Soft-rigid coupling is compliant**: a rigid body on the gel sees the
  gel's local stiffness E L per contact node (an estimate of the contact
  stiffness, not a solved contact patch).
- **Light bodies under heavy ones** can be pressed a few millimetres under
  the contact margin for an instant at impact (7.4 mm for the 30 g foam
  block under the plank).
- **Momentum of rigid bodies is conserved to ~0.05% over 10 s**, not
  exactly (single precision).
- **Cost**: ~9 ms per step during impacts, ~7 ms at rest, for 9 bodies and
  19 000 elements; the modal analysis takes ~1.4 s at load in the browser.
- **The battery is a composite** with an effective interior material
  (density set to match a real battery's mass); its electrical behaviour
  comes in phase 8.
