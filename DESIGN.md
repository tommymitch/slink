# Slink design notes

Slink is a data-oriented mass-spring "scanned synthesis" engine.
This file records the design decisions; `ToDo.md` tracks the work.

## Decisions (agreed 2026-11-22)

| Topic | Decision |
|---|---|
| Physics rate | A parameter, not a constant. Design for ≥ 1 kHz and **try audio rate** (one physics step per sample) without committing to it yet. |
| Integrator | Selectable. The reference model's "Heun" blend is algebraically symplectic Euler with a fixed step of 0.5 (`v' = (1+3f)/4·v + ½a`, `x' = x + ½v'`), so there is one integrator with two time modes: **legacy** (fixed step per physics step, so mesh speed scales with physics rate) and **time-scaled** (step, damping and filter amounts scaled with the rate, so the mesh moves at the same real-world speed at any rate). They are identical at 60 Hz. |
| Precision | `float` throughout the physics core. Positions are stored as **displacement from the rest shape**, not absolute coordinates (stage 2): a quiet vibration near 0 keeps full float resolution, where near 0.5 it fell below it and never settled. |
| Polyphony | Not yet. Keep `State` separate from `Topology` so voices can share one mesh later. |
| Mesh shapes | Spider-cross 50×15 first (the reference model's default). Other and new shapes later. |
| Rest shape | Meshes are settled to force balance at build time (`settleRestShape()`) and measured from that shape, so they sit perfectly still until excited. `balanceRestShape()` then makes the settled shape an exact equilibrium of `step()` in float arithmetic for the free lumps (zero force at zero displacement); constrained lumps keep their real rest force, which pulls them in when they are freed (`EdgeMode::free`). `heldRestForce` balances them too, standing in for the pins (`EdgeMode::floating`). Smoothing acts on displacement from rest. `RestShape::built` reproduces the reference model, which starts out of balance. |
| Stability guard | The spring constant is clamped to an empirical limit `m * c / dt^2`, which depends on smoothing, time mode and physics rate (`maxStableSpringConstant()`). The time-scaled limit shrinks at high rates because damping and smoothing per step shrink. The user-facing value is kept; the editor shows when the guard is limiting it. Below the default smoothing it also adds slight friction between neighbouring lumps (`neighbourDamping`), without which hard hits near the limit gain energy and never settle. |
| Homing | A critically damped spring to home (force, in the integrate loop), not the reference model's position blend, which left a non-decaying velocity. The loop is compiled with and without it, so it is free when off. Smoothing is still a position blend (see ToDo stage 1c). |
| Future | A 3D sphere, scanned over its surface while it spins (see ToDo backlog). Keep the core's vector maths easy to extend from 2D to 3D. |

## Structure

```
Slink/
  core/       SlinkCore — plain C++20, no JUCE. Topology, State, Params, step(), mesh builders, scan path.
  plugin/     JUCE plugin wrapping SlinkCore.
  bench/      slink_bench — times engines against the audio-callback budget.
  refmodel/   Local-only (git-ignored) reference model: the stage 0 performance and behaviour baseline.
```

## Core data layout

- **`Vec2`** (`{x, y}`, plain struct): positions, velocities and forces are stored interleaved, so fetching a neighbour is one 8-byte load. A 3D mesh would use a padded `{x, y, z, w}` the same way.
- **`Topology`** is the fixed layout, built once by a mesh builder and then read-only:
  - `rest` positions; per-axis free/constrained defaults; the scan path as lump indices.
  - spring lists split into zero-rest-length (linear, no `sqrt`) and non-zero-rest-length springs, plus CSR neighbour lists. In the 50×15 spider-cross, 2100 of the 2850 springs are linear. These are used to build, settle and draw the mesh.
  - **neighbour rows** for `step()`: every lump has the same number of slots (`uint16` indices, non-linear neighbours first, then linear; unused slots point at the lump itself, where they add no force). The spider-cross has 2 + 6 slots per lump.
  - rest-shape terms per slot / lump (`nlSlotRest`, `nlSlotDelta`, `restForce`, `smoothBias`), rebuilt by `updateRestTables()` when `rest` changes.
- **`State`** is per voice and changes every step: `disp` (displacement from rest), `vel`, `homeDisp`, constraint masks, and scratch `force`/`next`. `position (topology, state, i)` gives the absolute position.
- **`Params`** is a small POD struct of scalars (k, inverse mass, friction, homing, smoothing, wall bounce, gravity, integrator).

`step(topology, state, params)` is three flat loops over lumps:

1. **gather springs**: each lump sums its own spring forces from its row. No two lumps write the same force, so there are no scatter conflicts, and rows of the spider-cross's width are unrolled at compile time (a generic path handles other widths).
2. **integrate** (symplectic Euler, gravity, homing, walls) from `disp` into `next`: no gathers, so it vectorises.
3. **smooth**: gathers each lump's neighbour average from `next` and writes the result back to `disp` (swaps the buffers when smoothing is off). Below the default smoothing, a fourth pass (**dampNeighbours**) gathers neighbour velocities the same way.

Stage 1 scattered each spring's force onto both ends and smoothed through variable-length CSR loops; the gather form is 1.5x faster (stage 2, `ToDo.md`).

## Scan reading

`ScanReader` captures the scan path into a table after each physics step, and crossfades from the previous table. It reads at 4x the sample rate with cubic interpolation, then decimates through a linear-phase low-pass at Nyquist. The filter's transition band is centred on Nyquist, so what still aliases lands above ~20 kHz at 48 kHz (~18 kHz at 44.1 kHz). Latency is 16 samples at every sample rate; the plugin reports it to the host.

## Threading (plugin)

- Physics runs **on the audio thread** inside `processBlock`, at the chosen physics rate.
- GUI → audio: lock-free FIFO of commands (hit, grab, drag, release, reset, topology swap).
- Audio → GUI: positions published as a snapshot for drawing. The GUI never touches live state.
- Parameters are read from `AudioProcessorValueTreeState` in `processBlock`, so automation and presets work with the editor closed.
- Timing comes from the sample rate passed to `prepareToPlay`, never from a constant.

## Reference-model bugs this design must not repeat

- MIDI iteration stalled on non-note-on events, dropping later notes. Note-offs were ignored.
- Parameters only reached the mesh through slider callbacks, so they did nothing with the editor closed.
- GUI and audio threads both mutated the mesh without synchronisation.
- `SAMPLE_RATE` was hard-coded at 44.1 kHz.
- `hit()` hard-coded lump indices 350–399 as "the scan path".
- Zero-rest-length springs computed `0 / length`, which is NaN if two lumps coincide.
