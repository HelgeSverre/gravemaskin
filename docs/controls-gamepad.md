# Gamepad controls — investigation and plan

Status: **investigation.** One keyboard bug fixed (see §1). The pad mapping
below is a proposal, not implemented.

---

## 1. What already exists (and what was broken)

Gamepad support is **already in the shell**, in `src/Gravemaskin/Program.fs`
around the `input.Gamepads` block: thumbsticks drive swing/stick/boom/bucket
with ISO/SAE swapping the Y axes, triggers drive the tracks forward and
bumpers reverse. `Settings.GamepadDeadzone` is applied to the sticks. So this
is a *repair and finish* job, not a new subsystem. What is missing is buttons
(machine menu, camera), glyphs, hot-plug handling, and any way to see what the
pad is actually reporting.

Three sign errors were found. The keyboard ones are fixed and covered by tests
in `MachineTests`; the pad ones are fixed in the same commit but need one
hardware confirmation (see §6).

| Input | Was | Should be | Why |
| --- | --- | --- | --- |
| `A` / `D` | A = right, D = left | **A = left, D = right** | `InputFrame.Swing` positive means anticlockwise seen from above. Asserted by `positive swing input rotates the house anticlockwise seen from above`. |
| `J` / `L` | J = dump, L = curl | **J = curl, L = dump** | Positive bucket command retracts the cylinder and dumps. The help overlay already labelled J as CURL. Asserted by `positive bucket input dumps`. |
| Left stick X | right = left | **right = right** | Same contract as A/D; the pad had the identical inversion. |
| Stick / boom Y | forward = wrong way | **forward = away / boom down** | GLFW reports stick Y positive **down**; the code treated it as positive up. |

That last row is the one to verify on hardware: I can reason about the
convention (GLFW follows SDL: X right, Y down) but cannot press a stick in this
environment. It is a four-line flip if a pad disagrees — which is exactly why
§6 proposes a raw-input overlay before anything else is tuned.

---

## 2. What comparable simulators do

The direct comparable is **Construction Simulator** (astragon), which models
excavators with ISO/SAE patterns on a pad:

- **ISO / SAE / "Euro-ISO" presets** are selectable in its settings and affect
  the boom/stick/bucket mapping on the thumbsticks, exactly as this project
  already does ([StrategyWiki](https://strategywiki.org/wiki/Construction_Simulator/Controls),
  [r/constructionsim](https://www.reddit.com/r/constructionsim/comments/1838esi/control_patterns/)).
- **Tracks: each trigger/bumper pair is one track.** "Both triggers together is
  forward. Both bumpers together is backwards. Then to turn you just let go of
  one trigger/bumper" ([r/constructionsim](https://www.reddit.com/r/constructionsim/comments/1kv4fqu/need_tips_for_excavating_and_vehicles_with_tracks)).
  Also "the right trigger/bumper controls your right track and your left
  trigger/bumper controls the left track" ([r/constructionsim](https://www.reddit.com/r/constructionsim/comments/xmk5lx/settings)).
- **Camera mode is a stick click**: "you have to push the left analog stick like
  a button. This changes to camera mode. Now you can change the camera angle
  with the right analog stick"
  ([official FAQ](https://construction-simulator.com/en/faq-cs2022.php)).

So the scheme you proposed — sticks for the implement, triggers forward and
bumpers reverse per track, a face button for the machine selector — is the
scheme the genre already converged on. Two things follow from the research:

1. **Your trigger/bumper split is right**, and it is already implemented.
2. **The genre accepts binary reverse.** Nobody has solved "analog reverse on a
   pad" without a second stick or a modifier, because there is no analog
   control pointing the other way. Accept it and document it.

Real-machine ISO/SAE is already documented in `docs/research/excavator-physics.md`
(ISO: left Y = arm, right Y = boom; SAE swaps them). The pad should mirror the
levers, not invent a new layout.

---

## 3. Proposed mapping

Face buttons are used **positionally** so one code path serves both consoles.
Silk.NET exposes them as `ButtonName.A/B/X/Y`, which on a PlayStation pad are
Cross/Circle/Square/Triangle. Only the glyphs differ.

### Excavator (ISO; SAE swaps the two Y axes)

| Control | Xbox | PlayStation | Notes |
| --- | --- | --- | --- |
| Swing | L stick X | L stick X | Analog; positive = left |
| Arm / stick | L stick Y (ISO) | L stick Y | Push forward = arm out |
| Boom | R stick Y (ISO) | R stick Y | Push forward = boom down |
| Bucket | R stick X | R stick X | Right = dump, left = curl |
| Left track forward | LT (analog) | L2 (analog) | 0…1 → 0…max speed |
| Right track forward | RT (analog) | R2 (analog) | Both = drive forward |
| Left track reverse | LB | L1 | Digital (see §4) |
| Right track reverse | RB | R1 | Both = reverse |
| Machine selector | **Y** | **Triangle** | Opens the existing machine menu |
| Camera mode | L3 click | L3 click | Then R stick orbits, as Construction Simulator does |
| Reset camera | R3 click | R3 click | Recentre behind the machine |
| Help / controls | Back (View) | Share | Same as `H` |
| Toggle ISO/SAE | D-pad up | D-pad up | Same as `P`; or leave to the menu |

D-pad remains free for the dozer blade and aux circuits when those exist
(the U17 has a real blade; it is not modelled yet).

### Everything that is not an excavator

Trucks etc. would want the conventional layout (left stick steer, RT throttle,
LT brake). Nothing else is drivable today, so this is a note for later rather
than a table now.

---

## 4. Known rough edges, and the honest options

**Analog forward, binary reverse.** LT/RT give proportional forward speed; LB/RB
snap to full reverse. Options: (a) accept it, as Construction Simulator does;
(b) make LB/RB a "reverse gear" that the trigger then modulates (LT held =
reverse, then its travel sets speed) — more precise, but it silently changes
what the triggers mean; (c) leave reverse at a capped fraction of top speed so
it never feels like a light switch. I would take (a) plus (c): reverse is
capped, which is also what the real machine's travel relief effectively does.

**Double deadzone.** The shell applies `GamepadDeadzone` (0.15 default) and the
sim then applies its own input deadband (0.10) plus the response curve. That
composes into a ~0.24 dead band, which is a lot near centre. Proposal: set the
shell deadzone *below* the sim's (e.g. 0.08) and let the sim's shaping own the
feel, since that is what replays record.

**Rumble is probably unavailable.** The window/input backend here is GLFW, which
has no gamepad vibration API; `IGamepad.VibrationMotors` is very likely empty.
Rumble on stall/rock-strike would be excellent (the events already exist:
`HydraulicStall`, `RockStruck`, `TrackSlip`), but do not design around it. Check
`VibrationMotors.Count` at runtime and treat it as a bonus.

**No glyph source.** `IGamepad.Name` is the only identity signal
("DualSense Wireless Controller", "Xbox Wireless Controller", "Pro Controller").
Pick the glyph set from the name with a substring match and default to Xbox.

---

## 5. How it would be implemented

The bug hunt above is the argument for this shape: **the mapping must be a pure,
tested function, not inline in the frame loop.**

1. **`Core/Input/PadMapping.fs`** — a struct `PadState` (four stick axes, two
   triggers 0…1, two bumper flags, face/d-pad/start/back bits) plus
   `PadMapping.toFrame : ControlPattern -> deadzone -> PadState -> InputFrame`
   and `PadMapping.actions : PadState -> PadActions` (menu, camera, help,
   pattern toggle, as edge-latched flags). `ControlPattern` moves from
   `Settings.fs` to Core so the mapping is testable without the shell.
2. **Tests** (`PadMappingTests.fs`) — one per axis per pattern: the sign
   contract for swing/stick/boom/bucket in ISO *and* SAE, trigger → track
   speed, bumper → reverse, deadzone behaviour, clamping when keyboard and pad
   disagree, and edge-latching of the menu/camera buttons. These are the tests
   that would have caught the inversion.
3. **Shell wiring** — read `input.Gamepads.[0]`, build `PadState`, call the
   mapper, add to the keyboard frame (clamped, not summed past ±1). Re-read the
   gamepad list on `IInputContext.ConnectionChanged` so hot-plug works; today
   the list is captured once.
4. **UI** — glyph-aware help overlay (Xbox/PS wording from the device name);
   Y/Triangle drives the existing `menuOpen`; L3/R3 camera; D-pad ISO/SAE.
5. **Verification harness** — an **F2 raw-input overlay**: every axis value and
   pressed button, live. Five seconds of looking at it confirms or refutes the
   Y-axis convention, the trigger indices, and which physical button the pad
   reports for Triangle. This is worth building *first*, because it converts
   every remaining sign question into an observation instead of an argument.
6. **Rumble** — only if `VibrationMotors.Count > 0`: low continuous on
   `HydraulicStall`, a sharp pulse on `RockStruck`, a light buzz on `TrackSlip`.

Sequencing: (5) overlay → (1)+(2) pure mapping with tests → (3) wiring →
(4) UI. Rumble last and optional.

---

## 6. What I need from you

1. **Confirm the reverse behaviour**: accept binary reverse (genre standard),
   or have a bumper act as a reverse gear that the trigger modulates?
2. **Camera on L3/R3** — yes? Construction Simulator uses L3, so it is the
   genre convention, but it is also easy to hit by accident while swinging.
3. **Which pad do you actually have?** If it is a DualSense, I will prioritise
   the PlayStation glyph path and check `Name` detection against your device.
4. **Do you want the raw-input overlay permanently** (behind F2) for
   diagnostics, or only during bring-up?

Once the pad is plugged in, one pass with the overlay answers every remaining
question in §1 and §4.
