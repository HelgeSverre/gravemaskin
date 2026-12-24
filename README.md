# GRAVEMASKIN

**The dirt is real. The machine is real. Your problems are entirely self-inflicted.**

Gravemaskin is an excavator simulator where the soil is a physical material, not
a texture with a hole-punch tool. Every bucket of dirt you tear out of the
ground exists — it has mass, it spills, it piles, it slumps to its angle of
repose, and if you cut a trench wall too steep in the wrong soil, it will wait
until you park next to it and then collapse onto your tracks.

![A hole you will be strangely proud of](docs/screenshot.png)

## The machine fights back

There is no "dig" button. You operate hydraulic cylinders through real ISO or
SAE dual-stick controls, and the cylinders produce forces — nothing more.
Everything else is consequence:

- Load the bucket heavy at full reach and the boom **can't lift it**. Curl the
  stick in and suddenly it can. That's not a mechanic. That's leverage.
- Run three functions at once and they all slow down, because you're sharing
  one pump. Real operators feel this. Now you will too.
- Heap the bucket and keep pushing, and the load lands on the relief valves —
  the spoil piles up ahead of the lip and the arm slows to a crawl, or stops.
- Curl the bucket against the ground and the machine lifts **itself**.
- Swing a full bucket fast over the side with the tracks perpendicular, and
  the physics engine will quietly tip 1.7 tonnes of Norwegian engineering onto
  its cab. No canned animation. It just falls over, because you made it.

## Dirt with opinions

Sand runs back into your hole. Wet clay sticks to everything and stands in
proud vertical walls — until vibration finds them. Gravel is heavy, loose, and
disloyal. Buried rocks announce themselves mid-stroke with a **CLANK** that
stops the bucket dead, and then you have a little engineering problem: pry it,
roll it, drag it, or discover via the payload readout that this particular
pebble weighs 7.8 tonnes.

Every kilogram is accounted for. Dig it, spill it, pile it, drive over it,
compact it into ruts — the ground remembers.

## Honest machinery

- Machines modeled from real spec sheets: a 1.7-tonne mini excavator and a
  22-tonne tracked excavator, each with its published breakout forces, pump
  flows, and relief pressures — and the breakout forces aren't typed in, they
  *emerge* from bore diameters, relief valves, and linkage geometry.
- A fixed 60 Hz deterministic simulation — record a dig, replay the disaster.
- Fully procedural: every mesh, material, glyph, and sound generated in code.
  The download is small; the holes are large.
- Written in F#. Yes, the excavator game is functional-first. The dirt is the
  only thing allowed to be filthy.

- Loose soil the machine touches is **tens of thousands of colliding grains**:
  the bucket, stick, boom, tracks and dozer blade all push it. It piles up,
  spills round the ends, fills the bowl, pours out, pushes back, and gets rolled
  into ruts. Left alone it settles into the terrain, every kilogram accounted for.

Also: **gamepad support** — dual sticks for the implement (ISO or SAE), triggers
and bumpers per track, Y/Triangle for the machine menu, L3 for a look-around
camera, and F2 for a raw input overlay when a pad misbehaves.

And: dirt that behaves like dirt — tip the bucket and a granular stream
pours out, stacks into a cone, and avalanches when the pile gets too steep;
crumbs tumble off the cutting edge while you dig and spray from the tracks
while you drive. Plus trench walls that collapse when you cut them too steep
in the wrong soil, tracks that compact loose spoil into ruts, dual-stick
ISO/SAE controls (keyboard or gamepad), a diesel that labors when the pumps
do, and a save format that accounts for every kilogram before it lets you
quit.

## Status

A 64×64 m job site — a gravel yard, a staked foundation pit to dig out,
stockpiles to load from, a knoll, a flooded gravel pit, a creek, spruce and
boulders — over grass, sand, gravel and clay strata. Playable and built in
the open. macOS, Windows, and Linux.
`just run` starts it; F1 toggles a free camera with a terrain-sculpting
brush; F5/F9 save and load; `--packets` runs the older loose-soil model;
`--scene push` (or `dig-close`, `blade`, `runover`, `sweep`) plays a scripted stage, and `--capture <dir>` records it; `--machine 320` brings the big iron; `--demo` runs a scripted dig loop.

Developer things live in [`SPEC.md`](SPEC.md) (the phased plan) and
[`docs/research/`](docs/research/) (the engineering research behind the soil
and hydraulics models). `just --list` shows the build commands.

## Physical fidelity

The physics is measured, not vibed. `just experiments` runs a headless
scenario suite (hydraulic flow sharing, lifting capacity, digging resistance,
track traction, mass conservation, determinism, per-tick cost) and writes CSV,
SVG figures and a manifest to `experiments/out`. `just baseline` publishes the
curated snapshot into [`docs/physics-baseline/`](docs/physics-baseline/).

[`docs/physics-fidelity.md`](docs/physics-fidelity.md) is the audit behind it:
what each subsystem actually models, every equation and constant with its
provenance, where force/mass/energy is created or lost, and the phased plan —
with acceptance tests — for making the machine–soil coupling real.

