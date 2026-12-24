# Decision log

Short entries; the reasoning behind bigger decisions lives in SPEC.md.

## 2026-08-28 — Track drive mechanism (Phase 0 spike verdict)

Reflected over the installed BepuPhysics 2.5.0-beta.29 assembly:
`PairMaterialProperties` = { FrictionCoefficient, MaximumRecoveryVelocity,
SpringSettings } and `ConvexContactManifold` carries no per-contact target
velocity. The "conveyor belt surface velocity" trick is therefore NOT
expressible at the contact-material level. Per the SPEC's pre-committed
fallback, tracks will be per-contact tractive impulses capped at μ×N applied
inside `Step` (3–4 contact boxes per side, anisotropic friction), and
`Excavator/Tracks.fs` is written against that from the start.

## 2026-08-28 — .slnx over .sln

.NET 10's `dotnet new sln` emits the XML `.slnx` format; kept it (justfile and
CI reference `Gravemaskin.slnx`).

## 2026-08-28 — Soil facade compiles last, not first

SPEC lists `Soil/Api.fs` above `Soil/Volume.fs`, but F# compile order forbids
a facade before the types it re-exposes. The seam survives as the LAST soil
file (`Soil/Api.fs` defining the `Soil` module); the rule stands: `Sim.fs` and
`Excavator/*` call only the `Soil` facade, never chunk internals.

## 2026-08-29 — Deferred items closed

- **Moisture dynamics**: implemented as a water-table model (Soil/Moisture.fs)
  — moisture is a property of the ground, wicking up and evaporating, driving
  effective cohesion (capillary sandcastle bell, clay saturation weakening).
- **Compound bucket**: open-plate dynamic compound (bottom/back/sides);
  opening faces −X so curl swings it up. Cradles bodies, scoops loose clumps
  into the payload.
- **Renderer GL leak on F9 load**: Renderer implements IDisposable; the load
  path disposes before rebuilding.
- **Surface Nets**: still not used — the render mesh is now a 2×-subdivided,
  bilinearly smoothed heightfield with micro-noise and crevice AO, which
  delivers the smooth-dirt goal Surface Nets was for. The soil model remains
  2.5D columns; Surface Nets only earns its place if overhangs ever exist.

## 2026-08-29 — The grain layer (falling-sand presentation)

Loose-soil mass still rides in the capped BEPU clump bodies (ledger,
determinism, machine interaction) — but clumps are no longer drawn as balls.
Presentation is a falling-sand grain layer (Soil/Grains.fs): up to 45k small
grains that fall, bounce, stack on a half-cell pile field, avalanche past
repose, and re-mobilize when dug out from under; clumps render as grain
clusters; pours/dig-crumble/track-spray emit from sim events. Per the SPEC's
cosmetic contract the layer runs on wall-clock in the shell, carries zero
mass, and stays outside the determinism hash — the Release sim gates are
untouched by it.

## 2026-08-29 — Hard stroke limits (the 'bending backwards' question)

Checked against how real machines and training sims work: a hydraulic
cylinder is an ABSOLUTE mechanical end stop — the piston bottoms on the
cylinder cap (with hydraulic cushioning), so a linkage joint physically
cannot exceed the angle range its cylinder stroke defines; doing so means
bursting steel. AGX/Vortex model stroke ends as hard unilateral constraints,
stiffer than any relief valve. Our previous software velocity-clamp was
game-y and leaked under load. Now every cylinder joint carries a BEPU
TwistLimit (identity bases measure Z-twist with our exact sign convention —
verified by spike); an abuse test drives 40/15/12 kN·m of sustained external
torque into the joints and requires the stops to hold. The swing has no
limit — real houses rotate continuously.

Also: the bucket payload is now VISIBLE — rendered as a grain heap inside
the bucket that grows while digging and drains while pouring — and dig
crumble flows toward the mouth. The mass transport itself remains the
ledgered payload scalar (the training-sim standard); the heap is its honest
presentation. The bucket shell is drawn tilted 45° (mouth down-back at
rest, up at carry) over the axis-aligned collision container.

## 2026-11-11 — Review pass: swept cut, gravity pour, job site

- **Blade cut is a fractional column cut** (`Carve.bowl` → `Volume.cutColumnTo`):
  columns under the edge are lowered to the bowl's underside in occupancy
  units, so removal is proportional to what the lip swept. The old sphere
  carve popped out whole 0.25 m cells. Removed mass is the exact difference
  of the cells' scan masses, so the ledger still balances to the bit.
  `Carve.sphere` stays for the debug brush.
- **Cut geometry derives from the rig**: bowl radius × √scale, lip width ×
  scale, several cut points along a wide lip, fill rate × capacity. The Cat
  320 was digging with the U17's constants.
- **Spill rides the blade** (`World.SpillPending`): un-captured cut soil
  accumulates and leaves as shovelful clumps. It is mass in flight — the
  conservation check counts it next to clumps and the payload.
- **Gravity empties the bucket**: retention is a function of the mouth's
  world tilt (`Machine.Retention`), not the bucket joint angle; teeth below
  the bench hold the load in. `MachineRig.DumpAngle` is gone.
- **FEE samples the bench** (`Soil.sampleBelow`) instead of the cell at the
  edge, which the previous tick had emptied — clay now resists like clay.
  Resistance also rises with bucket fill (surcharge).
- **Tracks**: three contact points per side, drive along the chassis (slope-
  following), travel brakes when the lever is home, `TrackSlip` raised.
- **World boundary**: four static walls; the soil mesh used to just end.
- **Job site** (`Soil/Terrain.fs`): graded yard and road, staked foundation
  pit with a progress readout, loose stockpiles, knoll, gravel-pit pond,
  creek under the water table, sand/gravel lenses in the clay, fractional
  surface heights. Worlds under 56 m get plain terrain. Scenery (spruce,
  boulders, cabin) is seeded by `World.SeedScenery`.
- **Save format GRAV3**: adds machine heading, trees and the site layout;
  GRAV2 still loads.

## 2026-11-12 — Loose soil redone: packets in flight, piles as terrain

Loose soil had three overlapping representations: BEPU sphere bodies
("clumps") that rolled, rested 18 ticks and then banked into one column;
a cosmetic grain layer with its own pile-height field that decayed after
9 s; and a four-neighbour settle pass. The result was dirt that rolled like
marbles, heaps that appeared twice and then faded, and diamond-shaped piles.

Now there is one model:

- **In flight:** `ClumpPool` (Soil/Particles.fs) holds ballistic mass
  packets — position, velocity, f64 mass, material. No rigid bodies, no
  collisions. A packet that reaches the ground lands: its mass is split
  bilinearly over the four nearest columns (`ClumpPool.Land`) and the
  packet is gone. Cap 3000.
- **At rest:** the terrain. `Settle` relaxes every column against all
  eight neighbours with the true distance, so heaps are round cones at
  `Settle.reposeSlope` (tan φ plus a capped cohesion term). Cohesionless
  bank (dry sand, gravel) follows the same rule; cohesive bank still fails
  as a wedge, which now falls to the low side (`WallFailure.LowX/LowZ`).
- **Bucket vs loose soil:** terrain is a static collision mesh, so a berm
  would be a wall. The bucket shell ploughs instead: loose (uncompacted)
  soil overlapping the bucket body is removed (`Soil.ploughLoose`, bank is
  untouched) and thrown ahead of the bucket's motion. The clump-absorbing
  "scoop" is gone; a dumped pile reloads through the ordinary cut.
- **Grains:** airborne dust and crumbs only. A grain that lands sinks into
  the surface within 0.3 s; the layer keeps no pile of its own.

Consequences: packets fall through machine bodies (nothing rests on the
boom or tracks); a sleeping machine is now woken by arm/swing input
(previously live clump bodies kept it awake by accident).

## 2026-11-29 — Physics fidelity: audit + measurement harness (no model changes)

Phase 0 and Phase 1 of the physical-fidelity work, per
`docs/physics-fidelity.md`. The simulation's *behaviour* was not changed; what
changed is that it is now measurable.

- **`Excavator/Telemetry.fs` + `World.CaptureTelemetry`**: a read-only,
  allocation-free per-tick measurement channel (75 columns) covering joints,
  cylinder lengths/arms/caps, implied static load pressure, granted flow and
  flow-sharing scale, tip pose and speed, cut depth and FEE resistance, payload
  and mass ledger, pose/tilt, track drive/penetration/slip and load estimate.
  A test asserts that capturing telemetry does not perturb the body-pose hash.
- **Lumped constant** `CylinderState` and `Machine.GravityTorque`: the load
  pressure shown during digging is the *static* demand (gravity + payload +
  FEE torque ÷ arm ÷ area). It is a diagnostic; nothing reads it back. Clay
  digging peaks at 26.6 MPa against 21.6 MPa relief; topsoil never exceeds
  12.5 MPa.
- **`tools/Gravemaskin.Experiments`** (`just experiments`): ten scripted
  scenarios (boom lift, flow sharing, single-function flow, lift capacity, dig
  in topsoil/clay, full dig–swing–dump, drawbar, pivot turn, sandbox perf), a
  determinism run, and four analytic sweeps, emitting CSV + SVG + JSON.
  `just baseline` publishes the curated snapshot to `docs/physics-baseline/`.
  Every scenario carries pass/fail checks with the expected value in words.
- **Reference model** (`Reference.fs`, tool only): Reece/McKyes trial-wedge
  N-factors, `4c/γ`, `atan(tan φ)`, spec-inverted contact area. Used to compare,
  never in the sim.
- Audit findings recorded there, in order of leverage: removal is not
  force-gated (clay cuts 0.54 m deep while the stick is over relief); the
  moment-arm clamp leaks force capacity near stroke ends; the full lip width is
  assumed engaged; contact and FEE resistance can double-count at a face; and
  the folded N-factors over-predict clay by ~4× while under-predicting gravel
  at steep rake. Repose slopes run 7–12° too steep for cohesive soils.

## 2026-11-29 — Phase 2A: soil reaction clamped to cutting capability

Removal was kinematic and the FEE reaction was applied at its full demanded
magnitude whatever the hydraulics could produce. Both are now tied to the
machine's capability at the pose:

- `Machine.AvailableForceAt` maps relief × area × moment arm through the
  linkage Jacobian to the tool and takes the weakest joint. Joints locked
  against a stroke stop are skipped rather than counted as zero-capacity, or a
  fully curled bucket would report an inability to push at all.
- `Sim.DigTick` computes demand first, gates the carved fraction by
  `capability / demand`, and clamps the applied (smoothed) reaction to
  capability. `HydraulicStall` also fires when the gate is below 0.75, so a
  force-limited cut is audible while the linkage still creeps.
- Measured: reaction ≤ capability at every sampled tick (pre-fix it exceeded it
  by 1.9x in deep wet sand); clay is gated on 37.6% of cutting ticks vs 5.6% in
  topsoil; both buckets still fill; conservation and determinism unchanged.

Two things this corrected in the audit:

1. The claim "the machine digs soil it cannot cut" was wrong. Capability along
   the cut direction reaches ~32 kN at favourable poses; clay demand at 0.6 m is
   19.8 kN with the folded constants and 4.3 kN with published N-factors. The
   original observation came from the overestimated cohesion term.
2. Gating the removed volume does not gate tool penetration (the teeth are not
   colliders), so total excavation per stroke is not reduced — only the rate.
   Blocking the tool needs a cutting-edge contact; that is now part of Phase 2B.

Cost: the small dig bed's median tick roughly doubles (0.25 → 0.44 ms) because a
force-limited cut keeps the bucket in contact, so terrain tiles are rebuilt far
more often. The sandbox is unchanged (0.56 ms best-of-3). Filed as Phase 7.

## 2026-11-29 — Phase 2B: trial-wedge cutting model

The folded FEE constants (`½·γ·d²·6 + c·d·5`) are gone. `Excavator/Fee.fs` now
solves the flat-ground failure wedge's static equilibrium numerically, minimises
the blade force over the failure-plane angle, and takes the rake from the
bucket's pose (`Machine.BucketRake`: bottom plate against the direction of
travel, clamped 25–70° where the model is credible). Density comes from the
cell's compaction, so the separate compaction multiplier is removed. The
surcharge multiplier is the only tuned coefficient left in the cutting path.

Cross-check: the numerical derivation reproduces the published N_gamma closed
form to four significant figures for cohesionless soil (asserted in
`FeeTests`). `N_c` is not cross-validated — the sim's cohesion acts on the
failure-plane length d/sin β while the closed form is written against c·d — so
cohesive materials carry the larger uncertainty (model/closed 1.12–1.45 at
d = 0.3 m), documented rather than tuned.

Measured consequences:

- The folded model over-predicted every material, 1.2× (gravel) to 3.3× (clay)
  at a 45° rake. Clay was the worst case, which is where the "stalls in clay"
  feel came from.
- The U17 is no longer force-limited in the standard stroke at all (0% of
  cutting ticks gated, peak reaction 42–45% of capability). Digging is now
  limited by bucket filling, which is still hand-tuned — Phase 2C.
- Clay/topsoil ordering inverted, as the factors say it should: topsoil
  (φ 40°) resists more than clay (φ 21°) at equal depth.
- The `deep wet sand stalls the stick` test now asserts the measured truth
  instead: heavy load (8.8 MPa, 41% of relief), no stall. The stall contract
  is covered where it is physical, in `MachineTests`.

Also corrected in the audit: the first version of §4.4 applied an extra ½ to
the published gravity term and so reported the folded model's error as
2.4–4.4× instead of 1.2–3.3×. The independent wedge check is what caught it.

Cost: no regression. Sandbox 0.547 ms median (best of 3) vs 0.557 after 2A and
0.635 before; 0 B allocation.

## 2026-11-30 — Phase 2C: the bucket holds a volume, and capture follows the sweep

Bucket capacity was a hardcoded 70 kg for every material and the fill rate a
constant 1.2 kg/tick. Both are gone:

- `MachineRig.BucketVolumeM3` (0.04 m³ U17, 1.19 m³ Cat 320, both from published
  bucket sizes) replaces `BucketCapacityKg`. Payload volume is
  sum(mass / looseDensity), so the same bowl holds more sand than topsoil and
  nothing has to be retuned per material. `PayloadCapacityKg` is reported for
  the material actually carried, so the HUD fraction is honest.
- Capture is swept mass x mouth lead x (1 - fill). The sweep sets the rate and
  the volume sets the limit; a heap sheds what it cannot hold.
- Retention and pour release work on fill fraction, not mass.

Measured: topsoil 44.8 kg and clay 53.8 kg, both exactly their bowl volume
(fill 1.00) where the old model gave 65.8 and 34.3 kg against a flat 70 kg cap.
Cat 320 loads 754 kg (57%) of its 1.19 m³ bowl in one stroke. Sandbox tick
0.537 ms median, 0 B allocation.

Two remaining approximations, now explicit and next in line:
- Retention is material-independent (fixed mouth-tilt ramp), so sand and clay
  pour at the same angle.
- The surcharge multiplier (1 + 0.5*fill) is the last tuned coefficient in the
  cutting path, and it is what now lets a heaped bowl push a deep wet-sand cut
  over relief. Replacing it with N_q*Q from the spoil ahead of the blade is the
  next cutting improvement.

## 2026-11-30 — Surcharge is measured, not multiplied

`Tuning.FeeSurchargeFactor` (the `1 + 0.5·fill` multiplier) was the last tuned
coefficient in the cutting path. It is replaced by the published `Q·N_q` term:
`Soil.surchargeAhead` sums the weight of the loose soil in the top cell of the
columns within 0.5 m of the bench point, per metre of blade width, and the wedge
solution now carries that vertical load. The derivation yields N_q ~0.4-0.7 for
these materials, so a 400 N/m berm adds 10-20% — a plausible magnitude, and it
only appears when there is a berm to push.

Measured: peak applied resistance 4453 -> 3511 N (topsoil) and 3847 -> 2769 N
(clay), because the multiplier was inventing up to 50% while the real berm is
smaller. Clay's peak hydraulic pressure rose 13.9 -> 17.4 MPa even so, because
the load now arrives late in the stroke when the pile is in front of the lip.
Gating stays under 6% of cutting ticks. Sandbox 0.547 ms median, 0 B allocation.

New assertions in `FeeTests`: a berm adds resistance, no berm means no term,
and heavier piles resist more. `cut_surcharge` is now a telemetry column and a
figure in the dig scenarios.

## 2026-11-30 — Gamepad support finished; two keyboard inversions fixed

The pad path existed but had never been exercised, and the sign contract it
shared with the keyboard was wrong in five places:

- A/D were swapped (A swung right), and J/L were swapped (J dumped instead of
  curling). Both were contradicted by the help overlay.
- Left-stick X had the same swing inversion, and both Y axes were treated as
  positive-up when GLFW/SDL report Y positive-down.

The mapping now lives in `Core/PadMapping.fs` as a pure function from `PadState`
to `InputFrame`, with `ControlPattern` moved into Domain so it can be tested
without the shell. Nine tests pin the contract: swing/stick/boom/bucket signs in
ISO and SAE, trigger and bumper track control, radial deadzone with rescaling,
and button semantics. The two simulation-level conventions (positive swing =
anticlockwise, positive bucket = dump) are asserted in `MachineTests`, so a
future remap fails loudly.

Shell: positional face buttons (Xbox A/B/X/Y == PS Cross/Circle/Square/
Triangle) so one code path serves both consoles; Y/Triangle toggles the machine
menu with D-pad + A/Cross selection; L3 toggles camera mode (right stick looks,
right-stick machine axis blanked while on); R3 resets the camera; Back toggles
help; D-pad up toggles ISO/SAE. F2 draws raw axes and buttons, including a
"joystick present but unmapped" state, because GLFW only reports a pad as a
gamepad when it has a mapping.

Still unverified: the Y-axis polarity on real hardware. The raw overlay makes
that a five-second observation; see docs/controls-gamepad.md §6.

## 2026-12-24 — Loose soil at the bucket is colliding grains (issue #1)

The packet model could not push: `ploughLoose` lifted whatever the shell
overlapped and threw it ahead. Loose soil near the bucket is now a capped pool
of colliding grains (`Soil/ActiveGrains.fs`, `World.GrainsEnabled`; on in the
game, off by default for headless worlds, `--packets` in the shell to compare).

- **Cycle.** Loose columns around the shell (and ahead of its travel) drop and
  become grains in the space they left → grains collide with each other, the
  ground and the five shell plates → grains at rest away from the bucket land
  through `ClumpPool.Land`, and `Settle` finishes the slope. Bank soil is still
  cut only by `Fee`; what the bowl can't capture breaks out as grains.
- **Bowl and pour.** Grains lying in the bowl become the payload scalar, and a
  pour leaves as grains.
- **Not position-based dynamics.** The issue proposed PBD. It was built and
  measured first: friction there is limited by each iteration's own overlap, so
  1600-grain heaps oozed to a slope of ~0.1, and more iterations only bought
  cost. The solver is velocity-level with soft contacts and stored impulses
  (3 substeps, one solve and one relaxation sweep each).
- **No rotation.** Rolling is locked outright, which is what keeps this from
  being the marbles of 2026-08-29. A locked grain is stronger than its contact,
  so grain friction is 0.30·tan φ, fitted to `Settle.reposeSlope`. Poured heaps:
  sand 0.83 (target 0.81), topsoil 0.98 (0.94), gravel 0.94 (0.97), clay 0.64
  (0.62).
- **The bucket yields inside the grain solve** (`GrainTool.YieldMass`). With an
  immovable tool and the reaction applied a tick later, a jammed pile shook the
  arm at ±1 m/s and reached 7 kN. With it: 2.4–3.1 kN peak, still capped by
  `AvailableForceAt`.
- **Surcharge** needs no special case: `surchargeAhead` reads terrain, and soil
  held as grains is not terrain.
- **Sleep.** Parking is judged from pose change, because a held arm reports
  ~0.06 m/s of servo hum. A sleeping pool costs nothing and lets go of the arm
  gradually, so the machine can sleep too.

Measured on a 2-vCPU 2.1 GHz cloud Xeon, which runs `perf.tick-budget` at
0.85 ms against 0.55 ms on the reference machine: 2000 grains ≈ 1.9–2.7 ms
median for the solver alone; the topsoil push scenario 2.15 ms per tick against
0.94 ms with packets. Mass error ~1e-8, the same as packets. 0 B per tick.

Known limits (tools, size and cap superseded by the next entry): grains ignore
the tracks, blade and arm; a pool near its 4096 cap falls back to packets; the seam between two collision tiles can catch a chassis
edge (seen before this change too — scenes and tests stay inside one tile).

## 2026-12-24 — Finer grains, and all of the machine's steel

Feedback on the first version: grains too large, and only the bucket moved them.

- **Size.** Solved grains are 10x smaller by volume (radius 30 → 14 mm at
  Scale 1, ~2100 per U17 bucket, cap 32 768). Ten times smaller in *diameter*
  would be ~200 000 per bucket, out of reach for a CPU. Instead each grain is
  drawn as a core plus five crumbs a few millimetres wide, and so is the
  payload heap.
- **Tools.** `Machine.FillTools` describes bucket (now with its lip), tracks,
  belly, dozer blade, boom and stick, sized after the drawn model. Each has its
  own yield mass, reaction and force ceiling. The blade and arm break loose
  terrain up in front of them like the bucket does. Track plates carry a belt
  speed, so they drag soil under instead of bulldozing it.
- **Running soil over.** The leading end of the tracks breaks a heap down to a
  5 cm layer; grains caught under a track are pressed into the ground up to that
  layer and the rest is squeezed out to a berm beside it. (Pressing everything
  straight down built a ramp under the machine until it lifted itself off.)
  The strip between the tracks breaks up too, because the rigid chassis is one
  box as wide as both.
- **Speed.** Grains are solved in ground tiles, in four checkerboard colors:
  tiles of one color never share a grain, so they run in parallel and the result
  is bit-identical on any number of threads (tested on 1, 2 and 7). The pool
  has its own workers, up to 8. Tiles at rest freeze. Contacts are one cache
  line each and read through pinned pointers; landings are summed per column.
- **Not taken:** 2 substeps instead of 3 (30% cheaper) — a jammed ridge threw
  soil almost 3 m up.


## 2026-12-24 — One skin over grains and ground

Grains drawn as separate specks on a textured heightfield showed exactly where
one ended and the other began. Three changes remove the line:

- **Screen-space metaballs.** Ground and grain balls are drawn into one
  distance image, two rounds of a separable, depth-aware blur run them into
  each other, and a full-screen pass lights the result like terrain. Its cover
  fades out at the edge of the pile. Fragment shaders only, because macOS stops
  at GL 4.1 and has no compute; every pass is cut to the grains' rectangle on
  screen, so the cost follows the size of the pile in view. Marching cubes on
  the CPU was ruled out: it needs a volume at grain resolution.
- **The same look on both sides.** Loose terrain, the skin, and the ground
  within a column or so of a grain share one `crumble` function (3D noise in
  shape and shade). Grains take the ground's own color as they near it. Soil
  therefore keeps its look when it lands.
- **Material weights, not a layer index.** The terrain vertex carried an
  interpolated texture-layer number, which ran through every layer in between
  and drew a dashed outline round each patch. It now carries six shares.

Presentation only: nothing here feeds back into the simulation. Checked on a
software rasterizer; the cost on a real GPU has not been measured.
