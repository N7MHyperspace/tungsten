# tungsten 3D — roadmap (phases 5 to 9)

Phases 1–4 (repository, soft-body physics, heat, sound) are done; see the
[README](../README.md). This file is the reference for what comes next: the
decisions taken, the direction of each phase, and how each will be
verified. Each phase gets its own file (`phaseN.md`) with hypotheses written
**before** the implementation and the measured results after it.

## Decisions (agreed)

| Topic | Decision |
|---|---|
| Scale | Realistic, manufacturable objects in a workshop-sized room; real material values, no exaggeration factors |
| Stiff bodies | A fourth solver, **rigid body + vibration modes**, using the modal analysis; **auto-selected per body** from its material and shape |
| Engine layering | The scene only calls an engine API (world, bodies, shapes, materials, fields, effects); never solver internals |
| Geometry | A reusable builder: primitives, extruded profiles, unions and subtractions, a material per region |
| Material bank | One table with mechanical, surface, thermal, acoustic and electrical properties, from handbook values |
| Insignificant effects | Effects below a significance threshold (force small against weight/contact forces, energy below a floor) are not fed back into the mechanics; they go to an **effects output** for a future physically based renderer |
| Regimes | Phase diagrams: each regime boundary is computed from physics; transitions are either instant with hysteresis (real bifurcations) or smooth with a defined width (crossovers). Where one continuous law produces the regimes, the map is a diagnostic and a test oracle, not a switch |
| Sliding sound | Deterministic roughness profiles replace noise; impulses split into normal and tangential parts; chatter (intermittent sliding) emerges from a one-sided contact at audio rate |
| Electric forces | Charge lives on surface triangles (charge per area), not nodes; forces are applied only when significant |
| Arcs | Spark if the gap field reaches breakdown (Paschen, never below ~330 V in air); below that, charge flows only on touch, as contact heat. The released energy leaves the books as heat, light and sound |

## Why a rigid + modal solver (measured)

At real sizes a soft-body solver stepping at 60 Hz (16 substeps, 1 ms)
cannot resolve elastic waves: it needs a substep shorter than the time a
wave takes to cross one element.

| Object | Wave speed | Substep needed | Verdict |
|---|---|---|---|
| Steel rod (7.5 mm elements) | 5050 m/s | 1.5 us | rigid + modal |
| Oak plank | 3960 m/s | 5 us | rigid + modal |
| Rubber puck | 95 m/s | 84 us | rigid + modal |
| EPS foam block | 408 m/s | 49 us | rigid + modal |
| Silicone gel pad | 7 m/s | 4 ms | soft-body FEM |

Real objects of this size do not visibly wobble either. Their elasticity
matters for contact (handled by the contact model) and for sound (the
modes); their motion is rigid. A silicone gel pad is the realistic soft
object of the scene.

## Phases

### Phase 5 — engine foundations ([phase5.md](phase5.md))

- Engine API layer used by the scene
- Geometry builder: signed-distance primitives (box, cylinder, sphere,
  extruded 2D profile), union and subtraction, material per region;
  tetrahedral fill with the surface snapped to the true shape
- Material bank: new materials (copper, lead, polypropylene, PTFE,
  EPS foam, silicone gel), electrical columns (resistivity and its
  temperature coefficient, permittivity, dielectric strength); a material
  per element, so composite bodies (battery) work
- Modal analysis that scales to thousands of nodes (banded factorization,
  subspace iteration), in the physics library, shared with sound
- Rigid + modal solver: rigid motion with XPBD contacts and friction
  (Mueller et al. 2020), quasi-static modal deflection under contact loads
- Auto-select per body: rigid + modal when the soft solver cannot resolve
  the body's elasticity
- Workshop scene: room about 4 x 3 x 2.7 m; steel rod, aluminium I-beam,
  copper bus bar, oak plank, rubber puck, PTFE sheet, 12 V 7 Ah lead-acid
  battery (polypropylene case, lead terminals), EPS foam block, silicone
  gel pad

### Phase 6 — sliding sound and regime maps

- Deterministic surface roughness profiles from Ra and asperity spacing:
  scraping pitch follows speed; the same spot sounds the same
- Impacts and contacts: impulse split into normal and tangential parts
- Audio-rate one-sided normal contact: lift-off between samples, so
  chatter (intermittent sliding) emerges from high static friction,
  falling friction with speed and normal-tangential mode coupling
- Phase-diagram framework: regimes, computed boundaries, instant
  (hysteresis) or smooth transitions; first map: stick-slip vs steady
  sliding (critical speed ~ delta-mu N / sqrt(k m)); maps published as
  pages with simulated points plotted on them

### Phase 7 — charges, fields, triboelectricity, sparks

- Surface charge per triangle; metals equipotential (charge spreads in
  nanoseconds), insulators keep their charge and leak over minutes to
  hours (tau = epsilon / sigma); walls are ground
- Field computed every step (needed for breakdown); forces applied only
  when significant (conductor surface pressure sigma^2 / 2 epsilon0,
  panel-to-panel between insulators)
- Triboelectric charging from the quantified triboelectric series
  (sourced values), limited by air breakdown (~2.6e-5 C/m^2)
- Metal contact: voltages equalize through the contact resistance (same
  constriction model as heat); energy E = 1/2 C1 C2 / (C1 + C2) (dV)^2
- Sparks: Paschen breakdown across a gap; energy to electrode heat, air
  heat, light (leaves the room) and a pressure pulse; effects output
- Verified by: Coulomb's law, sphere capacitance 4 pi epsilon0 R, charge
  conservation, breakdown at the right gap and voltage, spark energy in
  the books

### Phase 8 — currents, battery, Joule heat, arcs

- Potential solved in conductors on the tetrahedral mesh (same machinery
  as heat conduction), current density per element, Joule heat into the
  heat ledger, resistivity rising with temperature
- Battery: 12 V lead-acid equivalent circuit (open-circuit voltage vs
  state of charge and temperature, ~5 mOhm internal resistance, one RC
  pair, coulomb counting); its stored energy is a ledger term
- Break arcs when a current-carrying contact opens (minimum arc voltage
  and current), arc power heating the contacts, arc sound from power
  fluctuations; shockwave when significant
- Possibly a capacitor bank as a high-energy source
- Verified by: Ohm's law, Joule heat exactly I^2 R in the books, battery
  energy balance, arc start and extinction thresholds

### Phase 9 — magnetism

- Layer 1: permanent magnets (NdFeB) as one dipole per body, induced and
  saturating magnetization in steel
- Layer 2: fields from currents (Biot-Savart), forces on currents and on
  arcs
- Layer 3 (stretch): eddy currents (a magnet sliding over aluminium)
- Verified by: dipole force ~ 1/r^4, parallel wires mu0 I^2 / (2 pi d)
