# Physics baseline snapshot

**Generated — do not edit.** Re-run `just baseline` to refresh it.

This directory holds the evidence behind the numbers in
[`docs/physics-fidelity.md`](../physics-fidelity.md):

- `*/plots/*.svg` — one figure per plot spec, drawn from the recorded samples.
- `*/summary.json` — purpose, assumptions, per-tick cost and every check with
  its expected value in words.
- `analytic/*/*.csv` — the closed-form sweeps: FEE versus published N-factors,
  N-factor table, repose/cohesive limits, spec-sheet contact areas.
- `manifest.json`, `summary.json` — build, host, rig data, hashes.

Per-tick samples are deliberately **not** committed: they are large and
reproducible. Run `just experiments` and look in `experiments/out/`.

Generated from commit `0dce410` on 2026-11-30T07:40:44Z by `just baseline`.
