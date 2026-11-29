# Validation: what "good enough" means

Every workshop part is tested alone in the workshop room by
`tests/validation_test.c`, using the lab (`tests/lab.h`: spawn a part, let
it settle, print its state, hit it, throw it, slide it). Each criterion
below is written **before** running the tests, with its source of truth:
an exact result of mechanics, a material property, or measured real-world
behaviour. Results are appended at the end.

## Mechanical criteria

| # | Experiment | Criterion ("good enough") | Source of truth |
|---|---|---|---|
| M1 | Part at rest, hit by a strong impulse on a random point of its upper surface, upwards within 45 deg of vertical (8 random hits per part, enough to lift it ~0.2-0.4 m) | **In flight**: angular momentum about the centre constant within 2%; centre on the parabola within 1 cm | Free rigid body: L constant, centre in uniform gravity |
| | | **Energy** never above its value right after the hit (+1% or 0.01 J) | No energy source after the hit |
| | | **Comes to rest** within 10 s | Real parts settle in a few seconds |
| | | **Rest pose can hold**: centre above the support polygon of its floor contacts (margin >= 0) | Statics |
| | | **No sinking or floating** at rest: lowest point above the real surface (y = 0) and at most 2 mm above the contact margin; never more than 10 mm under the margin during impacts. *(Revised during the run: first "within 2 mm of the margin". The 5 mm margin is an artificial skin; with 4-point rigid manifolds a resting part may sit up to a few mm inside it while still above the floor. Sinking through the real surface is what must not happen.)* | Contact model |
| M2 | Parabolic throw from 1 m (random velocity and spin) | Apex height within 2% of y0 + vy^2 / 2g; then the M1 rest criteria | Ballistics |
| M3 | Part resting on its largest face, pushed horizontally (1.5 m/s) | Slide distance within 25% of v0^2 / (2 mu_k g) (mu_k of the pair from the contact model); it does not tip over | Coulomb friction |
| M5 | Breaking point: upward hits of escalating strength (dv = 1, 2, 4 ... 128 m/s) on a random upper point | Survives at least dv = 8 m/s (a hard throw by hand); reports where and how it breaks (non-finite state, leaving the room, energy rising, sinking > 2 cm, not settling) | Robustness |
| M6 | Compress / stretch: equal and opposite impulses at the two ends along the long axis, inwards or outwards, escalating (dv = 1 ... 32 m/s per end) | Survives at least 8 m/s per end; zero net impulse: the centre does not travel (< 2 cm); the shape recovers (volume within 1%) | Momentum conservation, elasticity |
| M4 | Dropped flat from 30 cm | First rebound height h1 / h0 within 0.15 of e^2 (e of the pair from the contact model) | Restitution |

## Acoustic criteria

Listener 1 m from the part at 0.4 m height; sound rendered at 48 kHz by the
same engine as the application; WAV files written to `build/validation/`
for listening.

| # | Experiment | Criterion | Source of truth |
|---|---|---|---|
| A1 | Drop from 30 cm onto the concrete floor | Peak level at 1 m between 70 and 115 dB SPL | Measured impact noise of hand-sized objects dropped on hard floors |
| A2 | Same | Dominant spectral peak (above 100 Hz) **of the ring** (from 25 ms after the onset) within 5% of one of the part's mode frequencies, for lightly damped materials (loss factor < 0.05) | Modal synthesis: the ring is the modes |
| A3 | Same | Decay time T60 **of the ring** (from 25 ms after the onset): metals (steel, aluminium, copper) > 0.3 s; rubber, foam and gel < 0.15 s | Loss factors: metals ring, elastomers and foam thud |
| A4 | Same | Sound onset within one physics step (16.7 ms) plus air propagation of the first contact | Phase 4 H3 |
| A5 | After the part has rested 1 s | Below the threshold of hearing (rms < 20 uPa) | A resting part is silent |
| A6 | Slide (M3) at 0.7 and at 1.5 m/s | Audible while sliding (rms > 0 dB SPL), louder at the faster speed, below the threshold of hearing within 0.3 s after it stops | Friction noise grows with speed, stops with the motion |

## Results (`validation_test`, after the fixes below)

**Mechanics: 79 of 80 checks pass.**

| Check | Result |
|---|---|
| M1 flight | Angular momentum within 0.01-0.65% for every rigid part; centre within 1.3-8.4 mm of the parabola. **Fails for the soft gel pad (19%)**: XPBD's first-order rotation loses angular momentum (6.4%/s in free flight at 9 rad/s; 2.6% with 64 substeps; the implicit solver keeps it within 0.9%) |
| M1 landing | Every part settles (1.6-4.6 s), every rest pose can hold, no energy rise, deepest transient overlap < 10 mm |
| M2 | Apex within 0.1% of ballistics for every part |
| M3 | Slide distance within 0-12% of Coulomb's v^2 / (2 mu g); no turning |
| M4 | Rebound h1/h0 matches e^2 of the pair for every rigid part (e.g. steel 0.044 vs 0.052, PTFE 0.146 vs 0.148, rubber 0.598 vs 0.624, battery ok) |
| M5 | Every part survives hits of dv = 128 m/s (except where noted at the time: none remaining) |
| M6 | Compress / stretch up to 32 m/s per end: no drift, shape kept |

**Acoustics: 35 of 49 checks pass.**

| Check | Result |
|---|---|
| A2 | The ring's dominant peak matches one of the part's modes within 0.1% for every lightly damped part |
| A3 | Metals ring (T60 0.43-1.18 s), rubber and foam thud (0.03-0.04 s) |
| A4 | Onsets within one physics step of the contact plus propagation |
| A5 | Rigid parts silent at rest (-24 to -373 dB SPL); **PTFE sheet 1.7 dB, gel pad 18 dB** |
| A6 | Rigid parts: +3.5 to +7.6 dB louder at 1.5 m/s than at 0.7 m/s, silent 0.3 s after stopping; **PTFE sheet at the threshold (0.0-0.6 dB) after stopping; gel pad 90-98 dB while sliding** |
| A1 | **All fail: peaks 121-139 dB SPL at 1 m**, the impact click (rigid-body acceleration). A steel part on concrete stops in 0.15 ms; both the piston bound and a baffled-piston estimate give ~120-135 dB, so the 70-115 dB window is probably too low for metals on concrete. **This criterion needs a better source before it can decide.** |

### Bugs the validation found (and fixed)

1. **Flat landings created energy** (a PTFE sheet rebounded to 2x its drop height): ~100 node contacts solved one after the other overshot. Fixed with **4-point contact manifolds** per rigid pair or wall, solved together by a small block system (exact, regularised for line contacts), contacts not in the manifold watched and joining when they truly penetrate.
2. **Manifold points chosen among far speculative contacts** (a falling rod's upper nodes): candidates now by predicted gap at the end of the step.
3. **Friction n times too weak** after the manifold change; each contact now removes at most its share of the slip, bounded by its own normal impulse.
4. **The velocity pass could not pull back the separating velocity a depenetration created** (energy kept as a bounce); it may now, as in XPBD.
5. **Energy guard took energy from free-flying bodies' spin** (their integration error at speed): it now acts only on bodies that touched something, and may take whole-body energy from bodies touching the walls (they do not conserve momentum).
6. **Angular momentum of fast-spinning free bodies** (33%/s for a rod at 30 rad/s): free substeps now integrate in angular-momentum form with a midpoint rotation.
7. **No rolling resistance** (a rubber puck rolled forever): C_rr = 0.1 x loss factor (rubber 0.015).
8. **Damping resisted rigid rotation in the implicit and VBD solvers** (a spinning gel pad lost 91% of its spin in 1 s): damping now acts on the rate of deformation only.
9. **Sound: friction regularisation and the contact spring shared no stability budget**; **parametric pumping** of a rolling body by jumping contact couplings (couplings now glide, the rest gap tracks slowly); **texture noise at zero slip** acted as a random-sign damper (140 dB after a slide stopped): texture now only while sliding, growing with speed; **sub-coincidence radiation** for soft materials.

### Later changes

- **Hard dragging broke the simulation** (`tests/drag_test.c`: each part whipped in fast circles and 2 m jumps for 6 s, then released). Fixes: the drag pulls like a hand (at most 3 g and 150 N; the anchor follows the cursor within that reach); rigid spin capped at 0.25 rad per substep; the energy guard no longer relaxes rigid bodies' nodes (it made a resting I-beam wobble, then explode). All 9 parts now pass.
- **Metals rang too briefly**: loss factors of plain bars (steel 1e-3 -> 4e-4, aluminium 1e-3 -> 3e-4) and residual air damping 2/s -> 0.1/s. Ring T60: I-beam 0.43 -> 0.62 s, copper 0.52 -> 0.60 s, steel rod 0.75 s (2039 Hz mode). Acoustics now 34/49: the PTFE sheet's residual at rest rose to 3.4 dB SPL (A5).

### Known limitations (from this validation)

- Soft bodies under XPBD lose angular momentum when spinning (above).
- The soft gel pad's sound is not credible (loud sliding, residual sound at rest).
- Impact click levels are unvalidated (A1).
- Analysis choices: the ring is measured from 25 ms after the onset until the next impact; the onset of a part bouncing more than once is the first contact.
