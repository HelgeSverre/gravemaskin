# Physical simulation fidelity — audit and plan

Status: **Phase 0 (audit), Phase 1 (harness), Phase 2A (force-gated
removal), Phase 2B (trial-wedge cutting), Phase 2C (geometric bucket fill) and
the surcharge term complete.** §1 is the pre-change baseline; §1.5–§1.8 record
each change. Everything below is read out of the
code or measured with the harness in `tools/Gravemaskin.Experiments`.

Reproduce the numbers:

```sh
just experiments        # every scenario → experiments/out (CSV, SVG, JSON)
just experiments -- --only soil.dig-cycle --no-determinism
just baseline           # re-run all of it and publish docs/physics-baseline/
```

---

## 0. Evidence policy

The machine already looks convincing. This document is about whether it is
*right*, and it is careful about the difference. Every number that follows is
labelled with one of:

| Code | Meaning |
| ---- | ------- |
| **S** | Manufacturer spec sheet / workshop manual |
| **L** | Published literature (equation, table or stated method) |
| **A** | Analytical: exact for the model as written, or a closed form |
| **E** | Estimated parameter — an assumption is stated |
| **G** | Gameplay-tuned constant with no physical derivation |

Nothing here is a measured soil property. No excavator was instrumented. Where
a published measurement would be required, the text says so instead of
inventing one. The reference cutting-force model used in the figures is a
*comparison model*, not calibration data, and it has its own assumptions —
see §4.4 and §8.

---

## 1. Measured baseline (before any model change)

Machine: **U17 rig** (1 730 kg, three circuits 2 × 17.3 L/min @ 21.6 MPa +
10.4 L/min @ 18.6 MPa, 0.07 m³ bucket). Simulation: fixed 60 Hz, BEPU2 with 4
substeps and 8 velocity iterations, 4 pinned threads. Host: Apple Silicon,
.NET 10, Release.

### 1.1 Interaction and hydraulics

| Observable | Measured | Reference | Verdict |
| --- | --- | --- | --- |
| Boom joint rate under full lever, unloaded | 0.3287 rad/s | commanded 0.3295 rad/s (Q/A/arm) | **0.2 % tracking error (A)** |
| Flow sharing, 2 functions on one circuit | 0.500 / 0.500 | 0.5 by the allocation rule (A) | exact |
| Flow sharing, 1 function alone | 1.000 | 1.0 | exact |
| Shared circuit flow | 2.883 × 10⁻⁴ m³/s | supply 2.883 × 10⁻⁴ m³/s | at the limit, not over |
| Static lift capacity at the measured pose | **5.8 kN** (≈ 590 kg) | no published figure for this reach | baseline only |
| Peak implement power while digging clay | **7.5 kW** | engine 11.2 kW (**S**); hydraulic ceiling ≈ 16 kW | power is *never* the constraint |
| Peak static load pressure, topsoil dig | 12.5 MPa | relief 21.6 MPa (**S**) | 58 % of relief |
| Peak static load pressure, clay dig | **26.6 MPa** (stick) | relief 21.6 MPa | demand exceeds relief (stall) |
| Ticks with demand > relief, clay dig | 5 / 451 (peak 26.6 MPa) | relief 21.6 MPa | near-stationary only |
| Ticks with demand > relief, topsoil dig | 0 / 451 | — | never near stall |

### 1.2 Soil (pre-Phase 2A)

| Observable | Topsoil | Clay |
| --- | --- | --- |
| Peak FEE resistance | 4 497 N | 10 992 N |
| Peak cutting depth reached | 0.332 m | **0.543 m** |
| Payload after the stroke | 43.9 / 70 kg | 43.4 / 70 kg |
| Lowest column in probe region | 2.00 → 1.438 m | 2.00 → 1.453 m |
| Mass conservation error | 3.8 × 10⁻¹¹ | 7.0 × 10⁻¹¹ |
| Bucket emptied on dump | 0.000 kg left | (not run) |

Two things in that table are not soil properties. Clay resists 2.4× harder than
topsoil because the folded cohesion term overstates it (§4.4a), and the bucket
cuts **1.6× deeper** in clay because removal did not depend on force at all —
the defect Phase 2A addresses (§4.1 D2, §1.5).

### 1.3 Tracks

| Observable | Measured | Reference |
| --- | --- | --- |
| Steady chassis speed, both levers full | 1.089 m/s | commanded 1.166 m/s (6.6 % low) |
| Drive force per contact point | 2 333 N | cap `TrackMaxForce/3` = 2 333 N |
| Pivot turn, 7 s | 2.501 rad yaw | no reference |
| Nominal ground pressure, U17 | 25.5 kPa (**S**) | implied contact area 0.666 m² |
| Nominal ground pressure, Cat 320 | 40 kPa (**S**) | implied 5.32 m² vs 2 × 4.45 m × 0.60 m = **5.34 m²** (**S**) |

The Cat 320 cross-check (0.4 % difference between the spec-sheet ground
pressure and the published track length × shoe width) is the only piece of
reference data in this audit that validates a *published* number against
independent published geometry. It says the spec table is self-consistent; it
says nothing about the simulator.

### 1.4 Cost and determinism

| Scenario | median | p95 | max | median alloc |
| --- | --- | --- | --- | --- |
| Sandbox terrain (256 × 48 × 256), digging | 0.64 ms | 0.78 ms | 1.57 ms | **0 B** |
| Small soil bed (64 × 32 × 64), digging | 0.25 ms | 3.21 ms | 8.94 ms | **0 B** |
| Rigid slab, machine only | 0.25 ms | 0.28 ms | 9.80 ms | **0 B** |

The p95 spikes on soil worlds are terrain collision-mesh rebuilds: `World`
allows **one 2048-triangle tile rebuild per tick** (`MeshSwapBudget`). A single
tile is ~0.5–3 ms in Release. That is the existing budget, and it dominates the
tail — not the physics.

Determinism: the dig cycle run twice produces the same telemetry hash over all
83 recorded columns, sampled every second tick. Same binary, same platform,
same thread count. The hash changes whenever a model changes; the current value
is in `docs/physics-baseline/summary.json`.

---

## 1.5 After Phase 2A (superseded by §1.6)

Same scenarios, same host, Phase 0/1 commit `495041d` versus the Phase 2A
build. Soil reaction is now clamped by the implement's cutting capability, and
the removed volume is gated by the same ratio.

| Observable | Before (topsoil / clay) | After (topsoil / clay) |
| --- | --- | --- |
| Payload after the stroke | 43.9 / 43.4 kg | **46.9 / 66.4 kg** |
| Peak FEE resistance *applied* | 4 497 / 10 992 N | **4 574 / 7 994 N** |
| Peak static load pressure | 12.5 / 26.6 MPa | **11.3 / 18.4 MPa** |
| Peak implement power | 3.6 / 7.5 kW | 3.3 / 4.6 kW |
| Lowest column in probe region | 1.438 / 1.453 m | 1.442 / 1.572 m |
| Cutting ticks force-gated | n/a | 5.6 % / **37.6 %** |
| Minimum gate observed | n/a | 0.822 / **0.457** |
| Peak cutting capability at the pose | n/a | 20.7 / 32.6 kN |
| Mass conservation | 3.8e-11 / 7.0e-11 | 4.2e-11 / 4.3e-11 |
| Small-bed tick median | 0.25 / 0.22 ms | **0.44 / 0.50 ms** |
| Sandbox tick median (best of 3) | 0.64 ms | 0.56 ms |

Three things to read out of that table, and one that is a negative result:

1. **The force-accounting invariant now holds.** Applied reaction ≤ capability at
   every sampled tick, in every material (the harness asserts it; the pre-fix
   model exceeded the capability by 1.9× in a deep wet-sand cut).
2. **The cut rate now responds to material.** 37.6 % of clay cutting ticks are
   gated, 5.6 % in topsoil; the deepest gate in clay is 0.46, i.e. the machine
   takes less than half the bite it asked for.
3. **Clay's peak pressure fell below relief** (18.4 MPa vs 21.6) because the
   reaction is no longer allowed to exceed what the cylinders can produce. The
   "stall" event now means *force-limited*, and it fires in deep cohesive cuts
   where it previously stayed silent.
4. **Removal is still not blocked.** Gating the volume does not gate tool
   *penetration*: the teeth are not colliders, so the arm keeps sinking into
   soil it cannot shear while the bench stays high. The geometric cut depth in
   clay therefore looks *larger*, not smaller, and total excavation over a
   stroke is not reduced — only the rate is. The acceptance criterion "the U17
   cannot complete the stroke in clay" is **not met, and should not have been
   written**: §4.1's corrected capability numbers show this machine can
   legitimately shear clay at these depths.

Cost: the small dig bed roughly doubles (0.25 → 0.44 ms median) because a
force-limited cut keeps the bucket in contact for more ticks, so terrain tiles
are dirtied — and rebuilt — far more often. The sandbox is unchanged. This is
the existing one-tile-per-tick rebuild budget showing up, and it is Phase 7
work (dirty quantisation or `Tree.RefitAndRefine`), not a reason to keep the
wrong force path.

---

## 1.6 After Phase 2B (superseded by §1.7)

The folded N-factors are gone. Cutting force now comes from the static
equilibrium of a flat-ground failure wedge, minimised over the failure-plane
angle, with the rake taken from the bucket's actual pose. §4.4 has the
equation and the cross-check.

| Observable | 2A (topsoil / clay) | 2B (topsoil / clay) |
| --- | --- | --- |
| Peak FEE resistance applied | 4 574 / 7 994 N | **2 784 / 2 869 N** |
| Payload after the stroke | 46.9 / 66.4 kg | 65.8 / 34.3 kg |
| Peak static load pressure | 11.3 / 18.4 MPa | **9.6 / 12.1 MPa** |
| Peak implement power | 3.3 / 4.6 kW | 2.7 / 3.4 kW |
| Cutting ticks force-gated | 5.6 % / 37.6 % | **0 % / 0 %** |
| Peak reaction ÷ capability | — | 0.45 / 0.42 |
| Lowest column in probe region | 1.442 / 1.572 m | 1.333 / 1.367 m |
| Sandbox tick, median (best of 3) | 0.56 ms | 0.55 ms |

Read this as three findings and one open problem:

1. **The old model was uniformly too strong**, by 1.2× (gravel) to 3.3× (clay)
   at a 45° rake at 0.3 m depth (§4.4a). Clay was the worst case, which is
   exactly where the game's "stalls in clay" feel came from.
2. **Digging is now limited by bucket filling, not by soil strength.** The
   machine is not force-gated at all in the standard stroke (0 % of cutting
   ticks, peak reaction 42–45 % of capability). The gate remains as correct
   force accounting and still binds where it should — long reach, poor rake,
   deep cohesive bites — but the U17 no longer stalls in clay or wet sand.
   The test that asserted "deep wet sand stalls the stick" now asserts the
   measured truth: heavy load (8.8 MPa, 41 % of relief), no stall.
3. **The clay/topsoil ordering inverted, as the reference says it should.**
   With correct factors, topsoil (φ 40°) resists more than clay (φ 21°) at the
   same depth, because clay's low friction angle outweighs its cohesion. The
   old model had clay at 2.4× topsoil.
4. **Filling is now the dominant behaviour and it is still hand-tuned**
   (§3.4). Payload varies 34–66 kg between materials on the same open-loop
   stroke, which is a fill-model artefact as much as a soil difference. That is
   Phase 2C's job.

Cost: no regression. The wedge solve is ~30 small 2-D evaluations per cutting
tick; the sandbox is 0.547 ms median (was 0.557 after 2A, 0.635 before).
Allocation stays at 0 B.

---

## 1.7 After Phase 2C (superseded by §1.8)

Bucket capacity is now the published bowl volume, and capture follows the
swept soil instead of a constant kilogram-per-tick budget.

| Observable | 2B (topsoil / clay) | 2C (topsoil / clay) |
| --- | --- | --- |
| Payload at the end of the stroke | 65.8 / 34.3 kg | **44.8 / 53.8 kg** |
| Reported capacity | 70 / 70 kg (constant) | **44.8 / 53.8 kg** (0.04 m³ × loose density) |
| Fill fraction | 0.94 / 0.49 | **1.00 / 1.00** |
| Lowest column in probe region | 1.333 / 1.367 m | 1.333 / 1.297 m |
| Peak applied resistance | 2 784 / 2 869 N | 4 453 / 3 847 N |
| Sandbox tick, median (best of 3) | 0.55 ms | 0.54 ms |

What changed and why it matters:

1. **The bowl's limit is volume.** 0.04 m³ (U17, **S**) and 1.19 m³ (Cat 320,
   **S**) at the material's loose density. The same bowl therefore holds 44.8 kg
   of topsoil and 53.8 kg of clay — and 50+ kg of sand — instead of a hardcoded
   70 kg for everything. `PayloadCapacityKg` is now derived per material, so
   the HUD fraction means "how full is this bowl".
2. **Capture follows the sweep.** The `1.2 kg/tick` budget is gone. Each tick
   captures `swept mass × lead × (1 − fill)`, where `lead` is how directly the
   mouth faces the motion (0 at the 0.15 threshold, 1 straight on) and the
   fill taper is the heaped bowl shedding what it cannot hold. The rate is now
   set by how fast the operator actually cuts.
3. Both materials now fill their bowl completely in one stroke (measured
   1.00 fill fraction). That is the correct qualitative outcome, and it means
   the *stroke geometry* — how deep the arm can reach before the shell
   contacts — is what limits production, not an arbitrary fill rate.

Still hand-tuned in the fill path, and now the largest remaining approximation
here:

- **Retention is material-independent.** `PourFullTilt`/`PourEmptyTilt` are a
  fixed ramp on the mouth normal's world Y, so dry sand and wet clay pour at
  the same angle. A material term belongs here (repose + cohesion), but the
  honest version needs a bowl-geometry argument, not another tilt constant.
- **Surcharge is a multiplier.** `1 + 0.5·fill` stands in for N_q. It is now
  visible: a heaped bowl can push a deep wet-sand cut over relief late in the
  stroke, so this one coefficient drives the last remaining stall in the game.
  Replacing it with `N_q·Q` measured from the spoil ahead of the blade is the
  next cutting improvement.

---

## 1.8 After the surcharge term (current)

The `1 + 0.5·fill` multiplier was the last tuned coefficient in the cutting
path. It is gone: `Fee` now carries the published `Q·N_q` term, with `Q` the
weight of the loose spoil actually piled on the ground just ahead of the lip,
measured from the terrain each tick (`Soil.surchargeAhead`: top cell of the
columns within 0.5 m of the bench point, loose only, per metre of blade width).

| Observable | 2C (topsoil / clay) | now (topsoil / clay) |
| --- | --- | --- |
| Peak applied resistance | 4 453 / 3 847 N | 3 511 / 2 769 N |
| Peak surcharge ahead of the lip | (implicit in fill ratio) | **1 585 / 1 837 N/m** |
| Peak static load pressure | 12.5 / 13.9 MPa | 10.7 / **17.4** MPa |
| Cutting ticks force-gated | 3.2 % / 0 % | 1.5 % / 5.7 % |
| Sandbox tick, median (best of 3) | 0.54 ms | 0.55 ms |

What it changes:

- A clean face has **no** surcharge: the term only appears when the bucket is
  actually pushing a berm, which is when the operator is bulldozing rather than
  cutting.
- The load now arrives *late* in the stroke, when the spoil is ahead of the lip.
  Clay's peak hydraulic pressure rose (13.9 → 17.4 MPa) even though its peak
  cutting force fell — the machine is loaded by the pile it made, not by a
  fill-ratio multiplier.
- Because `Q` is measured in newtons per metre of width, the term scales with
  how much spoil is really there. There is no coefficient left to tune in the
  cutting path; every remaining number is a soil property, a machine dimension,
  or a published factor.

---

## 2. What the simulation is

Five dynamic bodies (chassis, house, boom, stick, bucket) joined by hinges.
Nothing is animated. Each tick:

```
input axis  →  deadband → x^1.7 → 100 ms valve lag        (Hydraulics.fs)
            →  circuit flow sharing (demand vs supply)    (Hydraulics.allocate)
            →  per joint: ω_target = Q/(A·arm),           (Linkage.angularVelocity)
                          τ_max    = p_relief·A·arm       (Linkage.torqueCap)
            →  BEPU AngularAxisMotor (velocity servo + torque cap)
            →  rigid-body solve (4 substeps)
DigTick:    FEE demand → force gate (capability/demand)     (Fee.resistanceAt, Machine.AvailableForceAt)
            →  carve the permitted fraction of the bite    (Carve.bowlFraction)
            →  payload / spill packets
            →  reaction impulse, clamped to capability     (Sim.DigTick)
            →  pour by mouth tilt                         (Machine.Retention/PourTick)
Settle:     per-column repose / cohesive wedge CA         (Settle.tick)
Contacts:   chassis box vs terrain mesh, μ = 0.45 for machine parts (Bepu.fs)
```

The ordering matters and is a finding in itself: **removal happens before
resistance.** `Sim.DigTick` carves the bowl, absorbs payload and spawns spoil
first, then computes the FEE force and applies it. The machine's ability to cut
is therefore decided by geometry and kinematics, and the force only decides how
fast the arm moves afterwards.

### 2.1 Where forces enter the rigid-body system

| Path | Where | Notes |
| --- | --- | --- |
| Cylinder torque | `Machine.Step` → `Bepu.retuneAngularMotor` | hard cap every tick |
| Swing torque | same, `rig.SwingTorque` | constant cap, no relief pressure |
| Track drive | `Machine.Step`, 3 impulse points/side | velocity servo, constant force cap |
| Track lateral damping | same | half the tractive cap |
| Soil cutting | `bucketRef.ApplyImpulse(feeForce·dt, edge)` | smoothed at 0.25/tick |
| Soil contact | BEPU narrow phase, terrain mesh | normal + friction, μ = 0.45 |
| Payload weight | bucket body inertia, refreshed every 4 kg | not a force |

---

## 3. Current models, as written

### 3.1 Hydraulics — quasistatic flow budget (`Excavator/Hydraulics.fs`)

```
demand_i = |axis_i| · Q_max_i            per circuit
scale    = min(1, supply / Σ demand)
Q_i      = |axis_i| · Q_max_i · scale
ω_target = Q_i / A_i / arm_i(θ)
τ_max    = p_relief · A_i · arm_i(θ)
```

There is **no pressure state, no compressibility, no relief flow, no leakage,
no oil volume, no pump power limit and no cylinder friction**. Pressure is not
an integrated quantity; §1.1's "load pressure" is a static demand computed for
telemetry (`Machine.GravityTorque` + FEE torque, divided by arm and area). It
is a *one-way diagnostic*: nothing in the simulation reads it.

Consequences that are visible in measurements:

- The motor is an ideal velocity source up to a torque cap. A blocked actuator
  goes to zero velocity instantly and then simply holds; it cannot build
  pressure, cannot oscillate, cannot store energy. The "relief valve squeal" is
  a diagnostic flag (`Machine.StallActive`), not a hydraulic event.
- Pump power is never checked. `HydraulicPower` peaks at 7.5 kW against an
  11.2 kW engine and a ~16 kW hydraulic ceiling. **A player can never run out of
  power, only out of flow.** The corner-power behaviour the research digest
  recommends (`P·Q ≤ P_engine`) does not exist.
- Holding uses `max(extend cap, retract cap)` — a check-valve assumption that is
  stated in the code and is defensible, but it is not modelled as two chambers.

### 3.2 Linkage (`Excavator/Linkage.fs`)

Triangle geometry, exact: cylinder length by the law of cosines, moment arm
`Ra·Rb·sin(θ_cyl)/L`, piston/annulus areas from bore and rod. Velocity from
flow and the torque cap from relief pressure are algebraically exact for the
model. `ω_target = Q/(A·arm)` tracked to 0.2 % (§1.1), so the *implementation*
of this layer is sound.

One defect, described in §4.1: the moment arm is clamped at 0.03 m **in both
the velocity and the force path**.

### 3.3 Soil cutting — trial wedge (`Excavator/Fee.fs`)

```
F/w = γ·d²·N_γ(φ, δ, ρ, β*) + c·d·N_c(φ, δ, ρ, β*) + Q·N_q(φ, δ, ρ, β*)
```

There is **no ½** in front of the gravity term: the published N_γ carries the
wedge-area factor. (The pre-2B implementation used `½·γ·d²·6`, i.e. an
effective N_γ of 3.0, which is why the audit's first comparison was wrong by a
factor of two — see §4.5.)

`N_γ` and `N_c` are obtained by solving the static equilibrium of the failure
wedge numerically and minimising over the failure-plane angle β; `ρ` is the
rake from the bucket's pose (`Machine.BucketRake`), `δ = ⅔φ` (**E**). `γ` comes
from the actual density at the cell's compaction (so loose soil cuts more
easily because it is lighter), `c` from `Moisture.effectiveCohesion`, `d` is
clamped to `CutMaxDepth`, and the rake is clamped to 25°–70° where the
closed forms and the derivation agree. `Q` is the weight of the loose spoil on
the ground within 0.5 m ahead of the lip, per metre of width, measured from the
terrain each tick — not a multiplier on fill.

The force is applied at the cutting edge along `−v̂`, low-passed by
`FeeSmoothing = 0.25` per tick (≈ 55 ms time constant at 60 Hz), and only while
`depth > 0.02 m && |v| > 0.12 m/s`.

Since Phase 2A the demand is compared with the force the implement cylinders
can deliver at that pose and direction (`Machine.AvailableForceAt`: relief ×
area × moment arm mapped through the linkage Jacobian, weakest joint wins). The
applied reaction is clamped to that capability **including after smoothing**,
and the removed fraction is gated by `capability / demand`. Both are recorded
as `cut_available` and `cut_gate`.

Depth is measured against the *bench ahead* of the edge:
`d = max(surface(edge), surface(edge + 0.3·scale·v̂)) − edge.Y` (**E**: the
0.3 m probe distance is arbitrary). Blade width is the full lip
(`Tuning.CutWidth · scale`) regardless of how much of the lip is engaged.

### 3.4 Removal and filling (`Soil/Carve.fs`, `Sim.DigTick`)

The lip is carved as a swept bowl: each column under a sphere of radius
`CutRadius` is lowered toward the sphere's underside by the force gate
(fraction 1 when the machine has the force), in occupancy units, so the cut is
proportional to the sweep rather than cell-quantised. Carved mass is
exact (difference of cell scan masses) and lands in the ledger-neutral
carve/payload/spill pipeline.

Capture into the payload is gated by the mouth's lead and the bowl's remaining
volume: `captured = swept × lead × (1 − fill)`, where
`lead = clamp((v̂·mouthNormal − 0.15)/(1 − 0.15), 0, 1)` and `fill` is
`LoadedVolume / BucketVolumeM3`. Capacity is the published bowl volume at the
material's loose density; there is no per-tick mass budget. Retention is a
linear function of the mouth normal's world Y between −0.20 and +0.30 (**G**,
material-independent — the largest remaining approximation in this path); pour
rate is `DumpRatePerTick · (0.3 + 0.7·(1 − retention))` (**G**).

### 3.5 Tracks (`Machine.Step`, track block)

Three contact points per side, at ±0.6 m × scale and ±0.55 m × scale. Each point
gets a proportional servo `F = clamp((v_target − v_point)·k/3, ±F_max/3)` along
the chassis heading, plus lateral damping at half the cap. `v_target` is the
lagged axis × `TrackMaxSpeed` × granted scale. Ground contact is the chassis
box against the terrain mesh with μ = 0.45 (**G**).

There is **no normal-load coupling**: the force cap is a constant, not μN. There
is no sinkage, no slip-dependent traction, no shear-displacement state and no
turning resistance. `sink_l_*` in the telemetry is *geometric penetration of
the contact point below the soil surface*, which on a rigid mesh is normally
zero or negative; it is not Bekker sinkage.

### 3.6 Soil failure and repose (`Soil/Settle.fs`)

Loose soil relaxes each column against eight neighbours toward
`tan φ` plus a cohesion bonus `min(0.05·c, 0.35)` (**G**). Cohesive bank fails
when a column stands more than `h_crit = 4c/γ` above a neighbour, and the wedge
is a fixed `WedgeUnits = 510` occupancy units (**G**) thrown to the low side as
packets.

`h_crit` matches the classical Taylor estimate exactly (`4c/γ`: 0.61 m
topsoil, 1.87 m wet sand, 1.12 m clay, 1.96 m grass). The **repose slope does
not**: §4.4.

### 3.7 Mass ledger

One `f64` per material. Every path either moves mass between representations
(terrain occupancy, in-flight packets, bucket payload, blade spill, unbanked
residual) or is ledger-neutral by construction. Measured end-to-end error after
a full dig–lift–swing–dump cycle: **3.9 × 10⁻¹¹ relative**. This is the part of
the system that should not be touched except additively.

---

## 4. Findings

### 4.1 Confirmed defects (implementation, not modelling choices)

**D1 — The moment-arm clamp leaks force.** `Linkage.momentArm` returns
`max(arm, 0.03 m)`. It is used by `angularVelocity` (where a floor is a
legitimate numerical guard against dividing the velocity target by zero) and by
`torqueCap` (where it is not). Near a stroke end, where the true arm is a few
millimetres, the cap is inflated by up to 6×, so a cylinder can push harder
than pressure × area × geometry permits. Separating a numerical safeguard for
the velocity target from the physical force computation is exactly the
distinction that matters here.
*Fix belongs to Phase 3 but is independent and small.*

**D2 — Removal and reaction were not tied to the machine's cutting force.**
`Sim.DigTick` carved whenever the edge was below the bench and moving, before
any force was computed, and then applied the FEE reaction at full demanded
magnitude regardless of what the hydraulics could produce. Two separate errors:
the removal rate ignored force, and the reaction could push the machine harder
than the machine pushed the soil (measured at 1.9× capability in a deep wet-sand
cut).

Corrected reading of the original observation: the machine *can* legitimately
shear clay at these depths. Its capability along the cut direction reaches
**32 kN** at favourable poses, while the (already inflated) FEE demand at
0.6 m in clay is 19.8 kN — and with published N-factors it would be 4.3 kN. The
"digs soil it cannot cut" framing in the first version of this audit was wrong;
it was an artefact of the overestimated cohesion term. What remains true is
that the tool is never *blocked* by soil it cannot shear, because penetration
is governed by collision, not by soil strength (see the Phase 2A result in
§1.5).

**D3 — Full blade width is assumed for every cut.** `Fee.resistance` and the
bowl cut use `m.CutWidth` regardless of engagement. A corner cut, a partially
submerged lip, or a bucket entering at an angle all behave like a full-width
square cut.

**D4 — Resistance is double-counted against contacts at the face.** The bucket
shell is a BEPU collidable against the terrain mesh *and* receives the analytic
FEE impulse at the edge. Where the lip is against an uncut face, both paths
push back on the same soil. There is no arbitration rule. (Direction and
location differ, so it does not simply double the force, but the split is
uncontrolled.)

**D5 — Capture has no momentum.** Soil is removed from the bench (velocity ≈ 0)
and added to the bucket body's inertia with no impulse. `RefreshLoadInertia`
also only runs when the load changes by more than 4 kg, so a slowly filling
bucket has a stale inertia for up to 4 kg.

**D6 — The TB216 inherits the U17's published ground pressure.** `tb216Rig` is
`{ u17Rig with ... }` and does not override `Spec.GroundPressure` (still
25.5 kPa). The implied contact area differs (0.691 m² vs 0.666 m²), so the
number presented as this machine's spec is not its spec. Data-honesty defect.

**D7 — Telemetry-adjacent: the `DumpRatePerTick`/`BucketFillPerTick` are per
*machine class* but scaled by capacity ratio.** For the Cat 320 that is
×22.9 — a 27 kg/s fill rate. Untested; flagged before Phase 2C.

### 4.2 Deliberate approximations (documented, not defects)

- Quasistatic hydraulics with no pressure state (§3.1). This is the
  training-sim-standard simplification and it produces the *feel* the README
  claims; it is simply not enough for stall dynamics, relief transients or
  power limits.
- Rigid terrain contact carrying the machine's weight, with track drive as a
  capped servo. No terramechanics at all.
- FEE N-factors folded into two constants (§3.3) — explicitly budgeted as
  hand-tuned in `Tuning.fs`.
- Pour and retention by mouth tilt — a gravity proxy, not granular flow.
- Cohesive failure as a per-pair column comparison with a fixed wedge size.
- Settling as a cellular relaxation rather than a stress field.

### 4.3 Where mass, momentum and energy are created, lost or duplicated

| Quantity | Where | What happens |
| --- | --- | --- |
| **Energy in** | Track servo (`TrackGain`, cap) | Tractive force is a function of velocity error alone. Nothing accounts for the mechanical power it implies, so full drawbar pull is available while stationary. |
| **Energy in** | Swing motor | Constant 2.5 kN·m cap, no relief pressure, no accumulator. |
| **Momentum lost** | `Carve` → packet spawn | Carved mass leaves with a *scripted* velocity (`min(speed, 1.5) m/s` + 0.3 up), not the tool's momentum. The soil does not slow the tool beyond the separate FEE force. |
| **Momentum created** | `RefreshLoadInertia` | Payload mass is added to the bucket with zero momentum. |
| **Momentum created** | `PourTick` | Poured mass leaves with the bucket *body* velocity, and the reaction on the bucket is not applied. |
| **Force duplicated** | D4 above | Contact normal force + analytic FEE at the same face. |
| **Force invented** | D1 above | Overstated torque cap near stroke ends. |
| **Force missing** | Track/soil | No normal-load-dependent traction, so no wheelspin, no sinkage resistance, no grade resistance beyond gravity. |
| **Energy dissipated** | Track lateral damping, FEE low-pass | Fine, but the damping coefficient has no μN basis. |

### 4.4 Quantitative model-versus-reference comparisons

Figures: `docs/physics-baseline/analytic/`.

**(a) FEE N-factors.** The pre-2B model used `½·γ·d²·6 + c·d·5`, i.e. an
effective `N_γ = 3.0` and `N_c = 5.0` for every soil and every pose. The
published trial-wedge closed forms (Reece/McKyes via Holz et al., ISARC 2013,
eq. 2 with α = 0 and δ = ⅔φ) give N-factors that depend on material and rake:

| Soil | φ | c (kPa) | N_γ @45° | N_γ @70° | N_c @45° | folded ÷ published at 45°, d=0.3 |
| --- | --- | --- | --- | --- | --- | --- |
| Topsoil | 40° | 2.1 | 2.06 | 3.40 | 1.25 | 2.05× |
| Dry sand | 39° | 0 | 1.98 | 3.16 | 1.25 | 1.51× |
| Wet sand | 33° | 8.7 | 1.59 | 2.13 | 1.25 | 3.05× |
| Gravel | 44° | 0 | 2.46 | 4.72 | 1.27 | 1.22× |
| Clay | 21° | 4.8 | 1.11 | 1.15 | 1.32 | **3.28×** |
| Grass | 38° | 6.5 | 1.90 | 2.94 | 1.25 | 2.84× |

So the folded model over-predicted every material, by **1.2× (gravel) to 3.3×
(clay)** at a typical 45° rake. The error is not a scale factor: it is
1.2–2.7× on the gravity term and 3.8–4× on cohesion, so materials where
cohesion dominates (clay, wet sand, grass) were the worst. At a steep 70° rake
the sign can flip — gravel's N_γ is 4.72 against the folded 3.0 — which is one
reason the rake is clamped into the range where the model is credible.

`N_γ` from the numerical derivation agrees with the closed form to four
significant figures (asserted in `FeeTests` for sand and gravel at 40–60°).
`N_c` is **not** cross-validated: the sim's cohesion acts on the actual
failure-plane length `d/sin β` while the published N_c is written against `c·d`,
and the two minimise β separately. Cohesive materials therefore carry the
larger uncertainty (model ÷ closed form at d = 0.3 m: 1.23 topsoil, 1.35 wet
sand, 1.12 clay, 1.45 grass).

**(b) Repose slope.** The `min(0.05c, 0.35)` bonus makes cohesive spoil stand
far steeper than its friction angle:

| Soil | reference `atan(tan φ)` | sim model | error |
| --- | --- | --- | --- |
| Clay | 21.0° | **32.0°** | +11.0° |
| Wet sand | 33.0° | **45.0°** | +12.0° |
| Grass | 38.0° | **45.0°** | +7.0° |
| Topsoil | 40.0° | 43.4° | +3.4° |
| Dry sand / gravel | 39° / 44° | unchanged | 0 |

Note the saturation: wet sand and grass both land on the 45° cap (0.35 added to
tan φ ≥ 0.65). Piles and trench floors in cohesive soil are 7–12° too steep,
which is visible and affects how much a trench can hold before failing.

**(c) Cohesive stand-up height is exact.** `Settle.criticalHeight` reproduces
`4c/γ` to the third decimal for all six materials. Good.

### 4.5 What has *not* been established

- No comparison against measured excavation forces, DEM reference data or
  instrumented machine data exists. The FEE comparison above is model-vs-model.
- No published lift-capacity curve for the U17 at a stated reach was found, so
  §1.1's 5.8 kN is a baseline, not a validation.
- Spec-sheet values disagree across revisions (U17 pump 16.6 vs 17.3 L/min;
  Cat swing torque 74 vs 82 kN·m). `Tuning.fs` freezes one config, which is the
  right call, but it means "spec" numbers carry ±5 %.
- The reference N-factor formulas were transcribed from a PDF whose Greek
  symbols did not survive text extraction. `N_γ` was reconstructed without
  ambiguity and is now confirmed independently: the simulator derives it from
  wedge equilibrium with no shared code and matches to four significant
  figures. `N_c` contains one ambiguous symbol and remains unconfirmed; the
  conclusion in (a) leans on `N_γ` and on the *uniform* direction of the folded
  model's error, not on the exact `N_c`.
- **A correction to this audit's own arithmetic.** The first version of §4.4
  compared the folded model against a reference that applied an extra ½ to the
  gravity term. The published N_γ already includes the wedge-area factor, so
  every published force in that table was read at half its value and the
  over-prediction was reported as 2.4–4.4× instead of 1.2–3.3×, with a claimed
  sign change for gravel that only occurs at steep rakes. The `FeeTests`
  cross-check against the closed form is what surfaced it. The qualitative
  finding survived; the numbers did not.
- At rake 90° with δ = ⅔φ the closed form approaches the singularity the paper
  warns about (ρ+δ+φ+β → π). The model therefore clamps the rake to 70°, which
  is inside the range where derivation and closed form agree, and documents the
  missing published fallback as a limitation rather than inventing one.

---

## 5. Numerical methods and stability

- Fixed 60 Hz, 4 substeps → 240 Hz constraint solve, 8 velocity iterations.
  Mass ratio chassis 860 kg : bucket 50 kg : packet ~3 kg, kept out of the
  constraint graph (packets are not rigid bodies).
- Nothing integrates a stiff ODE today. The stiffest dynamics are the motor
  caps and the contact springs (`SpringSettings(30, 1)`), both handled by the
  solver. **Phase 3 introduces the first genuinely stiff subsystem** — chamber
  pressure with `β_e ≈ 1.4 GPa` — and will need either substepping at ~1–2 kHz
  for the hydraulic state or an implicit/linearised update. The current tick
  must not be handed raw 1.4 GPa stiffness.
- The FEE low-pass makes resistance a 55 ms-lagged force. That hides cell
  boundary pops and makes the force *smooth*, but it also means the measured
  resistance peak lags the actual cut by ~3 ticks, and a force-gated removal
  rule (Phase 2A) must not be built on the smoothed value alone.
- `CutDepth` is a geometric measurement, not a deformation. When the terrain
  mesh under the bucket is rebuilt (≤ 1 tile/tick), contact geometry jumps; the
  tail latency in §1.4 is that rebuild.
- Determinism depends on pinned thread count + `Simulation.Deterministic`. It
  is same-binary/same-platform only; the harness's determinism check reflects
  that and must not be read as cross-platform reproducibility.

---

## 6. Phased plan

Ordered by (evidence × leverage) ÷ risk. Each phase states what changes, the
acceptance tests, and when to stop.

### Phase 2A — Force-gated removal — **IMPLEMENTED**, with a revised criterion

**Phenomenon.** A reaction force cannot exceed the force the tool applies, and
a cut should take longer in material the machine can barely shear.

**What was built.**
- `Machine.AvailableForceAt(point, direction)`: relief × area × moment arm per
  joint, mapped through the linkage Jacobian to the tool; the weakest joint
  wins; joints locked against a stroke stop are skipped (the stop carries the
  reaction, the rest of the chain still pushes). Pure statics — no gravity
  assist, inertia or track anchorage.
- `Sim.DigTick` computes the FEE demand first, gates the carved fraction by
  `capability / demand`, and clamps the applied reaction to capability
  *after* the smoothing lag.
- `Carve.bowlFraction` / `Soil.carveBowlFraction` take a fraction of the bite
  without changing the ledger accounting.
- The `HydraulicStall` event now also fires when the gate is below 0.75, so a
  force-limited cut reports a stall while the linkage is still creeping.

**Acceptance, as measured (§1.5).**
- Applied reaction ≤ capability at every sampled tick — **met** (harness check;
  the pre-fix model exceeded it by 1.9× in deep wet sand).
- Clay is force-limited for a large share of the stroke, topsoil is not —
  **met** (37.6 % vs 5.6 % of cutting ticks gated; minimum gate 0.46 vs 0.82).
- Buckets still fill; mass conservation unchanged; determinism holds —
  **met**.
- "Clay at 0.4 m: the U17 cannot complete the stroke" — **NOT MET, and the
  criterion was wrong**. The machine's capability is 32 kN at favourable poses
  against a 19.8 kN (inflated) clay demand at 0.6 m, so it can legitimately cut
  clay. The criterion came from §1's overestimated cohesion term, not physics.
- "No change to step cost beyond ±10 % p95" — **not met on the small dig bed**
  (median 0.25 → 0.44 ms; p95 unchanged). Cause: a force-limited cut keeps the
  bucket in contact longer, so tiles are dirtied and rebuilt more often. The
  sandbox is unchanged (0.64 → 0.56 ms best-of-3).

**What this does not do (measured, not assumed).** Gating the *volume* does not
gate *penetration*. The teeth are not colliders, so the arm keeps sinking into
soil it cannot shear; the geometric cut depth grows while the bench stays high,
and total excavation over a stroke is not reduced — only its rate. To make the
tool actually blocked, the cutting edge needs a contact patch (a small collider
behind the teeth, or an analytic one-sided contact against the heightfield),
which is now part of Phase 2B's entry condition.

**Revised order.** Phase 2B (real N-factors) was next, because the folded
constants were a larger error than the missing edge contact: they mis-state
demand by 1.2–3.3× and by a *different factor per material*, and every force
decision downstream (including this gate) inherits that. Done — see §1.6.
Next: the edge contact, then bucket filling (2C), then hydraulics.

### Phase 2B — Real N-factors, rake, slicing, adhesion — **IMPLEMENTED (N-factors + rake)**

**What was built.** `Excavator/Fee.fs` is now a trial-wedge model solved
numerically each tick: the failure angle is found by minimising the blade force
over β, the rake comes from the bucket's actual pose (`Machine.BucketRake`,
angle between the bottom plate and the direction of travel in the vertical
plane, clamped 25°–70°), density comes from the cell's compaction instead of a
separate multiplier, and the folded constants are gone. `FeeTests` pins the
physics: width linearity, the d² and d dependence of the two terms,
monotonicity in friction and rake, finiteness across every material and rake,
and agreement with the published N_γ to under 2 % for cohesionless soil.

**Acceptance, as measured (§1.6).**
- N_γ matches the published closed form to four significant figures —
  **met**.
- Force vs depth shows the d² gravity term and the d cohesion term —
  **met** (tested directly).
- The clay/topsoil ratio moves toward the reference ordering — **met, and it
  inverted**: topsoil now resists more than clay, as the factors say.
- "Ratio within 0.5–2.0 of the reference" — **met by construction and therefore
  no longer a meaningful check**. The independent check is the wedge-vs-closed-
  form agreement for N_γ, which is what the tests assert. For cohesive soil the
  ratio is 1.12–1.45 because of the `N_c` convention difference, which is
  documented rather than tuned away.
- Cutting force no longer saturates the machine in ordinary soil — **met**
  (0 % gated, peak reaction 42–45 % of capability). This is a finding, and it
  removes the soil-stall behaviour the game used to have.

**Not done in 2B, deliberately.**
- *Slicing* the lip into 8–16 planes with a per-slice free surface. The
  full-width assumption (D3) is unchanged; partial engagement still gets the
  full-width force. This is the next increment and needs the edge contact to be
  meaningful.
- *Adhesion* (`N_a`): no `c_a` data exists, and inventing one would be exactly
  the arbitrary coefficient this plan forbids.
- *Surcharge from the mass ahead of the blade*: **done** — see §1.8.
- *Cutting-edge contact*: the tool is still not blocked by soil it cannot
  shear. With the corrected forces the machine is rarely limited anyway, but
  that is a consequence, not a fix.

**Consequence worth stating plainly.** The "digs like a real machine, stalls in
clay" feel came from over-strong soil, not from the machine. With the corrected
model the U17 digs clay and wet sand comfortably and the interesting resistances
are the ones not yet modelled: bucket side friction, the weight of the spoil
being lifted, tooth bluntness and buried rock. Those are physical, measurable
and next — not multipliers.

### Phase 2C — Bucket filling and volume — **IMPLEMENTED (capacity + capture)**

**What was built.**
- `MachineRig.BucketVolumeM3` replaces `BucketCapacityKg`: 0.04 m³ (U17, **S**)
  and 1.19 m³ (Cat 320, **S**). Payload volume is tracked as
  `Σ mass / looseDensity`, so capacity is geometric and material-dependent.
- Capture is `swept × lead × (1 − fill)`, with `lead` the mouth's alignment
  with the cut. The fixed `1.2 kg/tick` budget is gone: the sweep sets the rate
  and volume sets the limit.
- Retention and pour release now work on fill fraction rather than mass, so a
  full bowl of sand and a full bowl of clay behave identically in *volume*
  terms while differing in weight.
- `PayloadCapacityKg` is derived per material for the HUD, telemetry and
  snapshots, so "how full" is honest.

**Acceptance, as measured (§1.7).**
- Both materials fill the bowl completely in one stroke (fill fraction 1.00
  for topsoil and clay) — **met**.
- The same bowl holds more sand than topsoil, by density — **met** (asserted
  in `SiteTests`; 0.04 m³ of sand vs topsoil differ by ~28 %).
- A full bowl takes no more of any material — **met**.
- Pour empties the bowl and the duration follows the load — **met**.
- Cat 320: one stroke fills 57 % of its 1.19 m³ bowl (measured 754 kg) —
  reported as a baseline; no published fill rate exists to compare against.
- "Fill mass within 25 % of swept volume × loose density" — **not asserted
  directly**. The measurable version of it is "the bowl reaches its volume",
  which is what the tests check; the share of the sweep that ends up inside the
  bowl (`lead × (1 − fill)`) is still a model, not a measurement.

**Not done, deliberately.**
- **Retention is still material-independent.** Sand and clay pour at the same
  mouth angle. Fixing it needs a bowl-geometry argument (free surface vs rim),
  not a fourth tilt constant; that is the next fill increment.
- **Discharge is a rate, not granular flow.** `DumpRatePerTick` is per rig and
  in kg, so heavy sand empties faster by weight than clay at the same rate.
  Physical discharge would follow the material and the remaining heap.

### Phase 3 — Lumped-parameter hydraulics

**Change.** Per chamber: `dp/dt = β_e/V·(Q_net − V̇)`, orifice valve flow
`Q = C_d·A_v·√(2|Δp|/ρ)·sgn`, relief valve, internal leakage, cylinder seal
friction, pump displacement with load sensing, and a corner-power limit
`Σ p·Q ≤ P_engine·η`. Fix D1 (separate the force path from the velocity clamp).
Substep the hydraulic state (target 1–2 kHz, or a linearly-implicit pressure
update) and feed the solver a *force* each 60 Hz tick, not a stiffness.

**Acceptance.**
- Blocked actuator: pressure rises to relief and holds; the joint creeps by an
  amount consistent with leakage; no oscillation, no NaN.
- Relief limiting: pressure never exceeds relief by more than 5 %.
- Flow sharing still matches Phase 1 (0.5/0.5 on a shared circuit).
- Pump power saturation: with all three functions at full lever against a
  moderate load, total power ≤ engine limit, and the functions slow together.
- Stability across dt: halving the tick and doubling it changes steady-state
  values by < 5 %.
- Phase 1 hashes will change; every changed expectation is justified in the
  commit message.

**Stop if** substepping cannot fit the budget: report the measured cost and
propose hydraulic-state decimation (update pressures at 240 Hz with force
interpolation) rather than silently dropping the model.

### Phase 4 — Track terramechanics

**Prerequisite (blocking):** the rig has no shoe width or track length on
ground. Add `TrackLengthOnGround` and `ShoeWidth` to `MachineRig` and fill them
from published geometry. For the U17, the spec ground pressure implies
**0.666 m²** of contact area; 2 × 1.45 m × 0.23 m = 0.667 m² is consistent with
the published 230 mm rubber track. For the Cat 320, 5.32 m² vs 2 × 4.45 × 0.60 m
= 5.34 m². Record both as **S** with the arithmetic, not as tunables.

**Change.** Per contact patch: Bekker pressure–sinkage
`p = (k_c/b + k_φ)·z^n` to get sinkage from the normal load; Janosi–Hanamoto
`τ = (c + p·tan φ)(1 − e^{−j/K})` over accumulated shear displacement `j`;
replace the constant force cap with `μ(j,N)`; add turning resistance; persist
sinkage/rut depth in the soil cells so repeated passes compact (the compaction
field already exists) and wet ground can trap the machine.

**Acceptance.**
- Static sinkage vs load follows `z = (p/(k_c/b + k_φ))^{1/n}` within 10 %.
- Traction–slip curve saturates at `c + p tan φ`; the drawbar pull at 20 % slip
  is within 20 % of `μ·N` at the measured normal load.
- Soft ground: with `k_φ` reduced, the machine becomes stuck (no forward
  progress at full lever) — and recovers if the bucket is used to pull.
- Incline: gradeability on gravel within 5° of the published figure, if one is
  available; otherwise report the measured limit as a baseline.
- Rut depth after N passes is monotonic and bounded.

**Stop if** per-patch sinkage destabilises contacts; then use the analytic
track-vs-heightfield contact the research digest recommends instead of mesh
contacts, and document the switch.

### Phase 5 — Soil failure and material behaviour

**Change.** Replace the per-pair repose bonus and the fixed 510-unit wedge with
a local Mohr–Coulomb margin on effective stress (using the existing moisture and
compaction fields), a wedge whose mass is computed from the geometry, and
dilatancy/compaction coupling. Keep the terrain cheap and detail local.

**Acceptance.**
- Repose angles match `atan(tan φ)` within 2° for cohesionless materials and
  follow the cohesion margin (not a cap) for cohesive ones.
- Trench wall of height `h` fails at `h ≈ 4c/γ` ± 15 % and the failed mass
  matches the computed wedge within 20 %.
- Repeated loading compacts without changing mass.

### Phase 6 — Verification and validation

Turn every acceptance test above into a scenario or an xUnit test. Add the
system-level list from the fidelity brief: lift the chassis with the arm, stall
against highly resistant material, tip due to load and reach, get stuck, full
cycle, deterministic replay, no NaN/infinity/runaway. Every changed existing
test expectation must be justified in the commit.

### Phase 7 — Performance

Budget: keep the sandbox tick at or below **1.5 ms median / 4 ms p95** on this
host (Phase 1 baseline: 0.64 / 0.78). Measure each subsystem separately and
together. Zero steady-state allocation is a hard gate; the harness already
reports it.

---

## 7. Reference data still needed

| Item | Needed for | Status |
| --- | --- | --- |
| U17/TB216 shoe width, track length on ground | Phase 4 (blocking) | **S** available in the spec digest (230 mm); length is implied (0.666 m² / 2 / 0.23 m = 1.45 m) — must be confirmed against the workshop manual |
| U17 lift capacity vs reach | validating Phase 1's 5.8 kN baseline | not found |
| Measured cutting force for any of these soils | Phase 2 validation | not available; model-vs-model only |
| Bekker `k_c`, `k_φ`, `n` for the four site soils | Phase 4 | literature values exist (Wong); must be recorded with provenance when used |
| Janosi `K` (shear deformation modulus) per soil | Phase 4 | literature, soil-dependent; needs a table with sources |
| Hydraulic bulk modulus, valve `C_d·A_v`, relief dynamics | Phase 3 | catalogue/typical values; must be labelled **E** |
| Engine torque/power curve (D902) | Phase 3 power limit | **S** rated 11.2 kW; curve not found |

---

## 8. Limits of this audit

- The harness measures the model as written. It cannot tell you whether the
  model *should* be written that way; that is what §6's references are for.
- The reference curves in §4.4 come from a comparison implementation in
  `tools/Gravemaskin.Experiments/Reference.fs`, not from the simulator and not
  from measurement. They are a yardstick with known assumptions (δ = ⅔φ,
  α = 0, planar failure, no surcharge term).
- Kinetic energy, constraint error and contact-force totals are not recorded
  yet. If a later phase needs an energy audit, `Physics` must expose constraint
  impulses; that is deliberately not in Phase 1.
- All timings are one machine, one run. Treat them as relative.
