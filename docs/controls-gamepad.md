# Gamepad controls — investigation and plan

Status: **implemented** (mapping, buttons, camera mode, raw-input overlay).
One hardware pass is still needed to confirm the axis signs on a real pad —
see §6.

---

## 1. What was there (and what was broken)

Gamepad support is **already in the shell**, in `src/Gravemaskin/Program.fs`
around the `input.Gamepads` block: thumbsticks drive swing/stick/boom/bucket
with ISO/SAE swapping the Y axes, triggers drive the tracks forward and
bumpers reverse. `Settings.GamepadDeadzone` is applied to the sticks. So this
is a *repair and finish* job, not a new subsystem. What is missing is buttons
(machine menu, camera), glyphs, hot-plug handling, and any way to see what the
pad is actually reporting.

Five sign errors were found. All are fixed; the two keyboard ones are covered
by `MachineTests`, and the pad mapping is covered by `PadMappingTests`. The pad
Y-axis sign still needs one hardware confirmation (see §6).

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

## 5. How it was implemented

The bug hunt above is the argument for this shape: **the mapping must be a pure,
tested function, not inline in the frame loop.**

1. **`Core/PadMapping.fs`** — `PadState` (four stick axes, two triggers 0…1,
   bumpers, positional face buttons, d-pad, start/back, stick clicks),
   `PadMapping.toFrame`, `PadMapping.actions`, `PadMapping.cameraDelta`.
   `ControlPattern` moved from `Settings.fs` into `Domain.fs` so the mapping is
   testable without the shell. Done.
2. **Tests** (`PadMappingTests.fs`, 9 cases) — the sign contract for
   swing/stick/boom/bucket in ISO *and* SAE, trigger → track speed, bumper →
   reverse and bumper-over-trigger, radial deadzone with rescaling, and button
   semantics. Done.
3. **Shell wiring** — one `PadSession` object (`src/Gravemaskin/PadSession.fs`)
   owns the connected device, its `PadState`, the semantic actions, camera mode
   and the edge latches; `Poll` returns the frame's press events. The frame
   loop just polls it and mixes the mapped frame into the keyboard one with a
   clamp, so there are no loose pad mutables to thread around. Hot-plug relies on the
   backend updating that list; the raw overlay reports a pad that appears only
   as an unmapped joystick, which is the case that needs a different fix.
4. **UI** — gamepad help panel with device-appropriate names (A/B/X/Y or
   Cross/Circle/Square/Triangle, from `IGamepad.Name`); Y/Triangle toggles the
   machine menu, D-pad + A/Cross selects, L3 toggles camera mode, R3 resets the
   camera, Back toggles help, D-pad up toggles ISO/SAE. Done.
5. **Verification harness** — **F2 raw-input overlay**: every axis value and
   pressed button, live, plus the detected device name, and an explicit
   "joystick present, unmapped" state. Done.
6. **Rumble** — only if `VibrationMotors.Count > 0`: low continuous on
   `HydraulicStall`, a sharp pulse on `RockStruck`, a light buzz on `TrackSlip`.

Sequencing: (5) overlay → (1)+(2) pure mapping with tests → (3) wiring →
(4) UI. Rumble last and optional.

---

## 6. The one hardware pass that is still needed

Plug each pad in, press **F2**, and check one thing per pad:

1. Push the left stick **right** — Swing must go negative on screen (the house
   turns right) and the overlay's `LX` must be positive. If the house turns the
   wrong way, the pad's X is inverted relative to GLFW's documented convention.
2. Push the left stick **forward** — the overlay's `LY` must be negative and the
   arm must extend away. If `LY` is positive when pushed away, the backend is
   reporting Y up and the four stick signs in `PadMapping.toFrame` need the
   opposite polarity.
3. Squeeze LT and RT — `LT`/`RT` must rise and the tracks must drive forward.
4. Press the top face button — the machine menu must open (proves Y vs
   Triangle positional mapping and the button index).
5. Press L3 — camera mode; the right stick then orbits, and the bucket/boom
   axis stops responding until L3 is pressed again.

Anything that reads backwards is a one-line change in `PadMapping.toFrame`,
covered by a test once the correct polarity is known.

Settled by your answers: binary reverse is accepted; camera is on L3/R3; the
overlay stays behind F2.
