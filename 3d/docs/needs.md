# Needs and requirements (living document)

Methodology, agreed: **needs** (what the user wants, in their words) →
**requirements** (testable statements) → **solutions** (chosen algorithms
and their alternatives) → **hypotheses** (predicted results, written before
the implementation) → **tests** → **results** → **limitations** (what the
solution does not do, stated honestly). Each phase file (`phaseN.md`)
carries the last five; this file carries the first two.

Status: phase 5 (engine foundations) is in progress. **After phase 5, the
phase organisation in [roadmap.md](roadmap.md) is to be reworked from the
requirements below.**

---

## 1. Raw needs (as expressed, grouped)

### Electricity (session of 2026-11-29)
- Electric charges, conductivity, dipoles, currents, magnetic fields.
- Coupled effects: triboelectricity, Joule heating from resistance,
  charge transfer through mechanical contact between conductors.
- A battery: a box with anode and cathode bumps (smaller boxes merged into
  it), with correctly chosen materials.
- Charged metals approaching: rapid current, maybe an arc; low energy
  should not arc; the arc removes energy from the system as heat and light.
- Electrostatic forces only where they matter (scale); between surfaces,
  not nodes.
- Electric arcs with as many effects as possible: wind, charges flowing,
  the arc itself, new sounds, other bodies made to vibrate.
- Magnetic fields (feared complex).

### Plasma, fire, air (this session)
- Arcs ionise air into **plasma** (a state of matter) that emits light;
  model its principal effects. Arc vs fire: different, possibly several
  stacked effects.
- **Air is a compressible fluid** to simulate: propagating effects
  (pressure waves at the speed of sound, decaying with distance), dropped
  when they become negligible, or propagated to the atmosphere if they
  return as echoes.
- Three kinds of scene: **enclosed** (current room), **open** (ground
  only), **hybrid** (room with doors open to the outside).
- **Aerodynamics**: moving bodies displace air; pressure waves propagate
  at the speed of sound; pressure acts on the moving body and on other
  bodies. Only the air where waves matter needs computing.
- A strong, sudden pressure front must be **heard** by the listener when
  it reaches them.
- **Chemistry / explosives**: a material that can be ignited (by an
  electric, thermal or mechanical event, depending on the material) and
  explodes (rapid expansion → pressure wave); implosion as rapid
  compression. Energy is conserved: products depend on the materials.
- **Residues**: small-scale products not simulated by the body solvers; a
  "dirt map" for particulate aggregates and surface damage on objects.

### Radiation
- Radioactive materials: atoms decay over time, changing material
  properties; decays far slower than the simulation's time scale are not
  simulated. Energy accounting must stay consistent (decay energy is not
  infinite; floating-point limits to be stated).
- A **radiation measuring instrument** simulating the principal effects of
  real detection.

### Instruments and electronics
- Instrumentation electronics with an abstraction layer: **components made
  of several real materials**, connected through contacts and wired to an
  internal electronic simulation (like the battery).
- Components larger than real ones, but not too big: "old big clunky
  technology that works".

### Tools
- A **cold gun** (removes heat) next to the heat gun.

### Assets and scene description
- A **material bank as asset files**: one file per material, e.g.
  `assets/materials/<name>.<ext>`, defined by properties; common materials
  can be added later, including elements and manufacturable compounds.
- The simulator decides from the material properties and the shape how
  best to simulate an object (as auto-select does now).
- **Scenes as assets**: `assets/scenes/<scene>/` with several files, each
  with one purpose: world (walls, ground, atmosphere openings, possibly a
  subfolder), starting camera pose, objects (a subfolder), geometry
  defined through engine functions, possibly by an interpreted language.

### Parts, fittings, functional parts
- **Part** = material + geometry (mostly exists); the abstraction layers
  must be properly defined.
- **Fittings**: two parts geometrically constrained together, by a thermal
  fitting (shrink fit) or an isothermal press fit that deforms the pieces;
  this leaves internal stress. Demo: a bore and a shaft of different
  materials.
- **Functional parts**: fitted bodies become a multi-material functional
  part; the solver simplifies the mechanical, thermal and electrical
  transmission. Example: bearings (inner ring, outer ring, balls,
  spacer): rings joined by a joint constraint, balls and spacer visual,
  rolling sound from the materials; several bearing types (deep groove,
  self-aligning, axial).
- Functional parts can contain functional parts; **physics ports** define
  their interfaces and connections; a parent part connects children.
  Example: a battery as a functional part, wires as parts connected at the
  right places to form circuits.

### Method
- Store needs, requirements, solutions, limitations as design artefacts.
- Real-time effects with high impact on the simulation; the best algorithm
  to approximate each effect; effects with little impact can become visual
  only (a later physically based renderer), or be skipped.
- Regime/phase diagrams with defined transitions (instant or smooth).

---

## 2. Requirements (draft, to be refined when the roadmap is reworked)

IDs are stable; "→ phase" is the current assignment, to be revisited.

### Engine and assets
| ID | Requirement | → |
|---|---|---|
| E1 | The scene uses only an engine API; solvers are hidden behind it | 5 |
| E2 | Each body's solver is chosen automatically from its materials and shape, overridable | 5 |
| E3 | Geometry from reusable primitives, profiles, unions/cuts, material regions | 5 |
| E4 | Materials are asset files (one per material), loaded at start; a schema documents every property and unit | new |
| E5 | Scenes are asset folders: world, environment (enclosed / open / hybrid with openings), camera, objects; geometry described with engine functions in a small declarative or interpreted language | new |
| E6 | Effects below a significance threshold are not fed back into the mechanics; they go to an effects output for a future renderer | 7+ |
| E7 | Regime maps: each effect with regimes defines its state variables, boundaries (computed from physics) and transition type | 6 |

### Parts and assemblies
| ID | Requirement | → |
|---|---|---|
| P1 | Part = geometry + materials (composite allowed) | 5 |
| P2 | Fittings join parts: shrink fit (thermal) and press fit (isothermal); the interference leaves an internal stress state that affects contact pressure, friction and heat/electric conduction across the joint | new |
| P3 | Functional parts: assemblies with simplified internal physics and **ports** (mechanical, thermal, electrical) through which they connect; nesting allowed | new |
| P4 | Bearings as functional parts: a joint between rings, visual rolling elements, rolling sound and friction from the materials; several types | new |
| P5 | Demo: bore and shaft of different materials fitted together | new |

### Air, waves, aerodynamics
| ID | Requirement | → |
|---|---|---|
| A1 | Air is a compressible medium: pressure waves travel at the local speed of sound and decay with distance; computed only where they matter | new |
| A2 | Environments: enclosed (reflecting walls), open (ground only; waves leave), hybrid (openings let waves out and in) | new |
| A3 | Moving bodies displace air (drag, added mass, radiated pressure); pressure acts on all bodies | new |
| A4 | Strong pressure fronts reach the listener as sound (the existing acoustics engine as the far-field end of the same air model) | new |

### Electricity, plasma, magnetism
| ID | Requirement | → |
|---|---|---|
| C1 | Surface charge, conductors equipotential, insulators keep charge and leak (tau = epsilon/sigma) | 7 |
| C2 | Triboelectric charging from sourced data, limited by air breakdown | 7 |
| C3 | Contact discharge between conductors through the contact resistance; spark across a gap only above breakdown (Paschen), energy to heat, light, pressure | 7 |
| C4 | Currents in conductors, Joule heat in the heat ledger, resistivity vs temperature | 8 |
| C5 | Battery as a functional part (equivalent circuit, stored energy in the ledger) | 8 |
| C6 | Arcs: ionised air (plasma channel) with conductivity, light emission, heating and pressure; arcs and flames share the hot-gas/plasma model where their physics overlap | 8 |
| C7 | Magnetism: magnets, induced magnetization, fields and forces from currents, eddy currents | 9 |

### Chemistry and residues
| ID | Requirement | → |
|---|---|---|
| X1 | Reactive materials with ignition conditions (temperature, spark energy, impact) and reaction energy; products follow energy conservation | new |
| X2 | Explosions: rapid gas release as a pressure source in the air model; implosion as rapid collapse | new |
| X3 | Residues and damage as surface maps (soot, particulates, scorch, dents), not as bodies | new |

### Radiation and instruments
| ID | Requirement | → |
|---|---|---|
| R1 | Radioactive materials: activity from half-life and amount; decays slower than the simulated time scale are constant sources; decay heat enters the heat ledger as an external source (finite, accounted) | new |
| R2 | Radiation transport simplified (emission, attenuation by materials, inverse square) | new |
| R3 | A detector as a functional part whose reading follows its real principle (e.g. a Geiger-Mueller tube: ionisation in a gas, counts, dead time) | new |
| R4 | Instruments as functional parts with real materials, electrical ports, internal circuit simulation, oversized "clunky" scale | new |

### Robustness and performance
| ID | Requirement | → |
|---|---|---|
| W1 | Physics watchdog: snapshot before each step; health checks after it (finite values, physically possible speeds, energy within the step's inputs, bounded overlaps); on failure either **record and stop** (development: save the snapshot and what the step did, so the failing step can be replayed and debugged) or **recover** (product: roll back and rerun with protections: split step, stricter depenetration, last resort freeze the body and report). Switchable; every intervention is reported | next |
| W2 | Performance governor: the engine measures its own cost per step and lowers quality (substeps, contact points, sound detail) when over budget, restoring it when there is headroom | next |
| W3 | Contact reduction for rigid bodies: a flat face on a surface uses a small contact manifold (4-8 points) instead of one contact per node | next |

### Audio output
| ID | Requirement | → |
|---|---|---|
| S1 | Output mapped linearly on the human hearing range: full scale = a set SPL at maximum system volume; below the threshold of hearing nothing is heard; louder sounds shift the range (fast) and it recovers (slowly), with the threshold shifting along | done (phase 5 fixes) |

### Tools
| ID | Requirement | → |
|---|---|---|
| T1 | Cold gun: removes heat at a set power (the heat gun's counterpart), books exact | soon |

---

## 3. Reality notes (to carry into limitations)

- **Radioactivity is not an energy loophole.** Every decay releases a fixed,
  finite energy and the number of atoms only decreases, so total energy
  released is finite (roughly MeV per atom times the atom count). At room
  scale, sources small enough to handle give microwatts to milliwatts of
  heat. Fixed sources are an explicit external input in the energy books,
  like the heat gun. Single precision cannot resolve 1 uW against joules of
  mechanical energy per step: books for such sources are accumulated in
  double precision, as heat already is.
- **Plasma** (arc channel ~5000-20000 K) and **flames** (~1500-2300 K) are
  both hot, partly ionised gas, but a flame is sustained by chemical
  reaction and an arc by electric current. A shared "hot gas" model
  (temperature, ionisation fraction, conductivity, emitted light, buoyancy,
  pressure) with different energy sources covers both.
- **Compressible air at real time** cannot be a full 3D fluid solve at the
  resolution needed for audio. Likely approach: a coarse grid (or
  ray/wavefront) solver for strong, low-frequency pressure fronts near
  their source, handing over to the existing acoustics engine for the far
  field; drag and added mass from simple per-body models.
