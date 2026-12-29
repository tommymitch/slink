# Slink ToDo

Work in small stages. **Run the benchmark at the end of every stage** and record the result here (see *Benchmarking* below).
Design decisions live in `DESIGN.md`.

## Stages

### Stage 0: project + benchmark baseline ✅
- [x] New `Slink/` CMake project (JUCE 8 via `JUCE_DIR`)
- [x] Local-only reference model in `refmodel/` (git-ignored) as the stage 0 baseline
- [x] `slink_bench`: times `process()` per block against the callback budget and appends to `bench/results.csv`
- [x] Baseline run of the reference model (`stage0-refmodel-baseline`)

### Stage 1: SlinkCore (data-oriented physics), behaviour parity ✅
- [x] `core/` library, no JUCE: `Topology`, `State`, `Params`, `step()`, `Voice`
- [x] Spider-cross 50×15 builder (identical layout, constraints and scan path to the reference model)
- [x] Linear (zero-rest-length) and non-linear springs in separate arrays
- [x] Integrator option. The reference model's "Heun" blend turned out to be exactly symplectic Euler with a fixed step of 0.5, so there is one integrator with two time modes: **legacy** (fixed step: mesh speed scales with physics rate) and **time-scaled** (step, damping and filters scaled with the rate: same mesh speed at any rate)
- [x] Homing filter, smoothing (averaging) filter, walls, gravity, drift (springs off)
- [x] Excitation: `hitNoise()` on the real scan path (all 50 lumps; the reference model missed one). A note no longer turns homing off as a side effect.
- [x] Scan path reader (displacement mode) with old → new table crossfade over one physics frame
- [x] Output: 20 Hz Butterworth high-pass computed for the actual sample rate (was hard-coded for 44.1 kHz)
- [x] Unit tests (`slink_core_tests`, run with `ctest`): layout, pinned lumps, audio-rate stability (both modes), modes identical at 60 Hz, determinism, NaN guard, drift
- [x] `slink-core` and `slink-core-ts` engines in the benchmark
- [x] Parity test (local only): topology identical; gentle hit matches at 79 dB signal-to-error over 10 s; normal hit is chaotic (the reference model diverges from its own float-rounded start at the same rate), loudness within 0.35 dB
- [x] Benchmark and record: **~4.2× faster; audio rate now real-time** (42% mean, 54% max at 64-sample blocks)
- [x] `slink-core` is the committed baseline from here on
- [x] **Start at true rest (option b):** the built spider-cross isn't in force balance (the zero-length diagonals pull the rings in), so it used to breathe for ~5 minutes and settle ~20% smaller. Now `settleRestShape()` solves the equilibrium at build time (double precision, ~200 steps, ~3 ms), and the scan measures displacement from that settled shape: a silent mesh until hit, and a new, brighter timbre (the scan reads |vibration| rather than mostly radial motion). Smoothing now acts on displacement from rest, so it no longer disturbs a mesh at rest. `RestShape::built` keeps the reference-model behaviour (used by the parity test).
- [ ] Retire the local `refmodel/` (keep until you're happy with the sound in stage 1b)

### Stage 1b: bare-bones listening plugin
So each later stage can be judged by ear as well as by benchmark numbers.
- [x] `plugin/` JUCE target: Standalone + VST3, synth, MIDI in, mono/stereo out
- [x] Plays SlinkCore directly on the audio thread; generic editor + status line + on-screen keyboard
- [x] APVTS parameters: physics rate (60 Hz to 16 kHz, or audio rate), time mode, spring, mass, damping (= 1 - friction), smoothing, velocity sensitivity, output gain (default +12 dB; a typical note peaks around -22 dBFS raw)
- [x] Correct MIDI handling: sample-accurate, all events, last-note priority (note-off falls back to the previous held pitch without a new hit; otherwise the mesh rings on), All Sound Off / Reset All Controllers reset the mesh
- [x] **Stability guard:** `maxStableSpringConstant()` clamps k to `m * c / dt^2`; the editor shows when it is limiting. Measured limits by bisection (repeated max-velocity hits, m = 1) on `(k/m)*dt^2`: legacy about 0.3 with heavy damping and lower with light damping; time-scaled falls as the rate rises (0.32 at 60 Hz, 0.16 at 1 kHz, 0.044 at 48 kHz). With no smoothing, lightly damped meshes slowly gain energy above about 0.1. So c = 0.1 to 0.2 (by smoothing 0 to 0.01), times `min(1, (60/rate)^0.4)` in time-scaled mode. Validated on 720 cases: both modes, 30 Hz to 48 kHz, k up to 1e7, m 0.1 to 10, smoothing 0 to 0.1, light and heavy damping. Guard tests are in `slink_core_tests`. The default k = 0.8 sits exactly at the legacy limit.
- [x] Spring compression cap (`Params::minCompression`) kept as an option, off by default. It didn't help stability and it changes the sound.
- [x] Build instructions in README
- [x] Basic mesh view (pulled forward): lock-free triple-buffer position snapshot published once per block, drawn per display refresh with plain JUCE graphics. Scan ring highlighted; display-only exaggeration control (default 4x)
- [ ] Listen: compare against the reference model by ear, then retire `refmodel/`

### Stage 1c: expose reference-model features
- [x] Homing ("still"), now a continuous control. **Changed:** homing is a critically damped spring to home (a force) rather than the reference model's position blend. The blend left a constant velocity that never decayed wherever springs or gravity held a lump away from home: it was heard in speed scan mode and kicked the mesh when homing was switched off. It is now also identical in both time modes at every rate.
- [x] Drift (springs off)
- [x] Gravity (downwards, amount). The reference model's gravity button did nothing: the line that set the gravity vector was commented out.
- [x] Edges: **Pinned**, **Free** (unpins the rim and hub, so the mesh collapses) or **Floating** (unpins them but keeps the pins' pull, so the mesh keeps its shape). Re-pinning puts them back at rest (the jump back excites the mesh). Kept across reset. A radio group in the editor.
- [x] Reset mesh button (editor -> audio thread; now through the command queue)
- [x] Excitation: noise (scan ring, as before), sine (whole-mesh spatial harmonic with x/y harmonic numbers; additive, where the reference model set positions absolutely) or strike (raised-cosine bump at a point). Level-matched to noise (sine x0.8, strike x2).
- [x] Scan mode: displacement, speed, spring stretch, y position. Level-matched to displacement with noise hits (x0.25, x0.42, x0.47). Sine excitation read as spring stretch stays ~25 dB quieter: a smooth shape barely stretches the ring.
- [x] Stability: 960-case sweep (both modes, 60 Hz/1 kHz/48 kHz, k 0.8 and max, smoothing 0/0.01, gravity, homing, free/pinned, all excitations). All pinned cases decay under heavy damping. Free-edge cases are bounded (energy ratio <= 1.23, nothing diverges) but don't fully decay, see next item.
- [ ] **Smoothing is still a position blend**, the same flaw homing had. When a mesh is held away from its rest shape (freed edges collapsing it into a knot, or gravity sag), smoothing fights the springs and leaves a small constant velocity: ~3e-5 with gravity (about -100 dB in speed mode, inaudible), larger in a collapsed free mesh. Fix: make smoothing a force (a Laplacian damper), which changes the parity sound, so decide by ear.
- [ ] Free edges collapse the spider-cross: its spokes and diagonals are zero-rest-length springs, so without the rim pinned they pull everything to the centre. Consider rest-length spokes for free-edge meshes, or treat this as part of the new-shapes work. (The Floating edge mode avoids the collapse. A `minCompression` cap of 0.3 was tried on the collapsed mesh and dropped: it often keeps churning after notes, or settles into a droning off-centre knot.)
- [x] **Mesh gained energy with smoothing at 0** (all edge modes, pinned too, after hard hits near the k limit). Not caused by crushed springs: `minCompression` made no difference, lower k did. Fixed with a little friction between neighbouring lumps (`StepParams::neighbourDamping`, 0.005 per step at the k limit), which fades out by the default smoothing, so the default sound is unchanged. Maximum-velocity hits at 1 kHz now fall to 1% of their energy in 4-10 s (8 hits per case); 0.003 left 2 free-edge hits in 8 ringing for ever.
- [ ] **Hard hits can still ring on at the default k = 0.8 and smoothing 0.01** (legacy, 1 kHz, maximum velocity and sensitivity): Free never settles (0 of 8 hits within 60 s; the same at smoothing 0.006 at the k limit), Pinned only sometimes (4 of 8), Floating does (10-23 s). Neighbour damping of 0.01 settled the one Free hit tried, 0.003 didn't. It would change the default sound, so decide by ear.
- [ ] Not exposed: speed (just 1/sqrt(mass)), syrup (a friction preset), asymmetry (needs per-lump/per-spring arrays and a worst-case guard), the remaining touch modes and custom scan paths (stage 4; the command queue they needed is in).

### Stage 2: optimise
- [x] **Benchmark at high priority:** blocks now run back-to-back on a user-interactive QoS thread (performance core, full clock), which removed the OS outliers (audio-rate max 107% → 31% for the same stage 1 code). `--paced` runs like a host instead: a real-time (Mach time-constraint) thread, one block per block period. Paced load says more about power management than code: macOS clocks the core down between blocks until the thread is ~75% busy, so stage 1 and stage 2 code both read ~73-75% paced at 64 samples, though stage 2 costs 1.5x less (busy-waiting instead of sleeping gives the back-to-back figure). Use `--paced` to check for missed deadlines (max < 100%), the default to compare code. Paced runs are labelled `<label>-paced` in `results.csv`. (A time-constraint thread that runs flat out is throttled hard, so it is only used paced.)
- [x] **Profile:** per-phase timing of `step()` (stage 1): linear springs 37%, smoothing 33%, non-linear springs 23%, integrate 6%. The scatter-adds and the variable-length CSR smoothing loop dominated.
- [x] **Gather layout** (replaces "spring ordering" and "SIMD by graph colouring"): each lump gathers its own forces from a fixed-width neighbour row (`uint16` indices, non-linear slots first, unused slots point at the lump itself), with interleaved `Vec2` state (one load per neighbour). Three loops: gather springs → integrate (vectorises) → smooth (gather + apply). Plain C++: no intrinsics, no compiler extensions (vector types were no faster). Prototypes, same process, interleaved: column tables 1.36x; interleaved xy + row 2.0x; + displacement storage 1.75x. Per-lump data is ~6 KB, all in L1, so lump/spring ordering doesn't matter.
- [x] **Goal met: audio-rate physics at 64-sample blocks, max 31.6%** (mean 25.1%, p99 27.6%; stage 1: 42.4% / 48.6% / 54-122%).
- [x] **Float precision floor fixed:** positions are stored as displacement from rest (`State::disp`), so small motion keeps full float resolution. `balanceRestShape()` makes the settled shape an exact float equilibrium (it was ~4e-8 off after rounding to float). Residual after a hit at audio rate: time-scaled decays exponentially with no floor seen (< 1e-12 at 20 s; was a limit cycle at speed ~6.5e-5); legacy settles to speed ~1e-8, displacement ~4e-9 (about -170 dB), the rounding floor of the per-spring force. An exact "change from rest" spring formula removed even that, but cost 70% of the step time (long divide/sqrt chain per spring), so it was dropped. Test: `settles below the float floor`.
- [x] Gather step checked against a double-precision scatter reference (spider-cross settled and built, and a grid mesh that takes the generic row-width path; homing, gravity, smoothing on) and the local parity test (gentle hit now 90 dB signal-to-error, was 79 dB).
- [ ] Possible further gains if needed: the smoothing pass (~30% of the step) could be folded into the spring gather if smoothing becomes a force (stage 1c item), since both read the same neighbours; `minCompression` could be compiled out when off.

### Stage 3: Slink plugin (builds on the 1b target) ✅
- [x] Physics rate derived from the host sample rate (fixed rates, or "audio rate" = the host's rate)
- [x] Parameters through APVTS, applied in `processBlock` (work with the editor closed)
- [x] Parameters: physics rate, integrator, spring, mass, friction, smoothing, homing ("still"), drift, gravity, velocity sensitivity (speed left out, see stage 1c)
- [x] Correct MIDI handling: iterate all events sample-accurately, note-off with last-note priority, all-sound-off resets
- [x] GUI → audio command FIFO: `plugin/Source/CommandQueue.h` (grab, drag, release, reset; lock-free, fixed size, drags dropped when it's half full so grab/release always fit). The audio → GUI position snapshot is `plugin/Source/MeshSnapshot.h`
- [x] Output protection: a soft clipper after the gain (`slink/SoftClip.h`), untouched below 0.7, never past full scale. Normal notes at the default gain peak around 0.4.
- [x] Benchmark the real `processBlock`: engines `plugin`, `plugin-ts` and `plugin-heavy` in `slink_bench` (stereo, MIDI, parameters, gain, clipper, mesh snapshot; no editor open). The plugin adds about 3 µs or less per 64-sample block to the physics (audio rate: 26.5% against 26.3%). `plugin-heavy` turns on every optional pass (homing, gravity, force field, smoothing and neighbour damping together) with a knob and the touch moving every block: about 1.45x the default cost, 38% mean and 47% max. The Intel build under Rosetta, as in Live 10, costs about 1.4x native: 37% mean and 51% max by default, 54% and 69% for `plugin-heavy`.
- [x] Missed deadlines (`--paced`, audio rate): none in the Intel runs. Native `plugin-heavy` at 512 samples had one 129% block in one run; it did not recur in four more runs with the Mac kept awake (max 51%), so probably the system rather than the plugin. At 64 samples paced runs peak at 91-96%, mostly CPU clock-down (see stage 2), so there is little room for other plugins at audio rate: 4 kHz peaks at 43% by default, 63% heavy (Intel).
- [x] Validate with pluginval: 1.0.4 passes at strictness 5 and 10 (VST3). Steinberg's own VST3 validator, which pluginval can call, has not been run.

### Stage 4: editor and interaction
- [x] Mesh view drawn from the snapshot (plain JUCE graphics; the GPU renderer is in the backlog)
- [x] Touch: grab and drag. Click near the mesh to grab a patch (radius = "Grab size", raised-cosine falloff) and drag it; releasing plucks the mesh, a fast drag flings it. Grabbed lumps are held kinematically (masks only: constraints and homes are untouched), the drag is smoothed over 5 ms so block-rate updates don't click, and release hands over the drag velocity. Drags are divided by the view exaggeration, so the grabbed lump stays under the mouse. Tested in both time modes at 60 Hz, 1 kHz and 48 kHz; no cost when not grabbing.
- [x] Touch mode selector: Grab / Push / Pull, sharing the touch size. Push / pull is a radial force field (raised-cosine falloff, per unit mass like gravity) that is on while the mouse is down and follows a drag, so you can stir the mesh. Its centre is softened so the field's own stiffness stays inside the integrator's stable range (only limits strong pulls at low physics rates / legacy mode). Strength 0.001-1 (default 0.1): pull at 0.3 is about as loud as a full-velocity note, push about 5x quieter. Stability: 960-case sweep (both modes, 30 Hz-48 kHz, k 0.8 and guard max, m 0.1/1, strength to 3, radius 0.005-0.2, stirred for 1 s then released): all finite and all decay under heavy damping down to the float floor (stage 2 item).
- [ ] Touch modes still to do: stick/unstick (pin lumps where they are), paint a spatial harmonic
- [x] Toggles: gravity, drift (as parameters); edges as a three-way radio group
- [ ] Animate toggle (pause the display), if still wanted

## Backlog (later, not scheduled)
- [ ] **Save touch settings?** Touch mode, size and strength (and the view exaggeration) are display-only editor controls and reset when the editor reopens. Revisit whether they should be saved plugin state.
- [ ] **Scan offset as a timbre control?** With the old built-shape home, a static offset made the scan read mostly radial motion (smoother sound). Re-introducing an adjustable offset could give a continuous control between that and the settled shape's rectified sound.
- [ ] **Hit strength vs chaos:** normal hits (up to ~0.13 displacement on a 0.033 ring spacing) drive the mesh into a chaotic regime. Consider making the excitation shape and strength a parameter, and decide whether chaos is a feature.
- [ ] **3D sphere:** a mass-spring sphere, scanned along a path on its surface while the sphere spins. Needs 3D state (`z, vz`), a sphere builder, and a scan path that moves relative to the rotating body.
- [ ] **High-performance graphics** (to discuss): GPU-rendered mesh view, either a JUCE OpenGL component or a WebGL front end (JUCE WebBrowserComponent). Should draw from the lock-free position snapshot and scale to larger meshes and the 3D sphere.
- [ ] Polyphony: several `State`s sharing one `Topology`
- [ ] New mesh shapes, plus ports of the legacy ones (square-cross, line, grounded line, triangle, holed spider, droplet with pressure)
- [ ] Other scan modes: speed, spring force, y-position
- [x] **Anti-aliased scan reading:** the table is read at 4x the sample rate with cubic interpolation, then filtered and decimated (129-tap linear phase, 16 samples of latency, reported to the host). Non-harmonic energy below 20 kHz on a still mesh, C4 / C5 / C6 / C7: raw -33 / -24 / -12 / -3 dB, now -91 / -82 / -65 / -44 dB, for ~2 µs per 64-sample block. Least effective in legacy mode at audio rate (about -36 to -39 dB), where the mesh itself moves very fast. `ScanReader::setAntiAliased (false)` gives the raw reading (used by the parity test).
- [ ] Windows build check

## Benchmarking

```sh
cmake -B build                                    # Release by default
cmake --build build --target slink_bench
build/bench/slink_bench_artefacts/Release/slink_bench --label "stageN-what-changed"
```

Engines: `slink-core`, `slink-core-ts` (physics only), `plugin`, `plugin-ts`, `plugin-heavy` (the real `processBlock`); `--list` describes them. Intel builds add `-x86_64` to the label.
Keep the Mac awake during `--paced` runs (`caffeinate -i build/bench/...`): sleep shows up as a missed deadline.

Options: `--engines`, `--rates 60,1000,4000,48000`, `--blocks 64,128,256,512`, `--seconds`, `--paced`, `--no-csv`, `--list`.

By default blocks run back-to-back on a high-priority thread, which measures what the code costs. `--paced` runs like a host's audio thread (real-time, one block per block period); its load mostly reflects CPU clock-down between blocks, so use it to check for missed deadlines rather than to compare code.
Every run appends to `bench/results.csv` with a timestamp, label and git commit.

**Load** is the callback time as a percentage of the real-time budget (block size ÷ sample rate; 1333 µs for 64 samples at 48 kHz).
The **max** column matters most, because one late block is an audible dropout. In a real host other plugins share the budget, so aim for a max well under 50%.

### Results log (48 kHz, Apple M2 Max)

| Stage | Engine | Physics rate | Block | Mean | p99 | Max | Notes |
|---|---|---|---|---|---|---|---|
| 0 | refmodel | 60 Hz | 64 | 0.4% | 4.7% | 12.0% | Physics runs in bursts: blocks containing an update spike |
| 0 | refmodel | 1 kHz | 64 | 3.7% | 5.9% | 6.8% | |
| 0 | refmodel | 4 kHz | 64 | 14.7% | 18.2% | 24.1% | |
| 0 | refmodel | 48 kHz (audio rate) | 64 | **174%** | 184% | 214% | **Not real-time.** About 36 µs per physics step; audio rate needs ≲ 10 µs |
| 1 | slink-core | 60 Hz | 64 | 0.09% | 0.8% | 1.5% | |
| 1 | slink-core | 1 kHz | 64 | 0.92% | 1.7% | 2.8% | |
| 1 | slink-core | 4 kHz | 64 | 3.6% | 5.0% | 10.2% | |
| 1 | slink-core | 48 kHz (audio rate) | 64 | **42.4%** | 47.6% | 53.6% | **Real-time.** ~8.8 µs per step (4.2× faster). Just over the 50% max goal; stage 2. Time-scaled mode costs the same |
| 1b | slink-core | 48 kHz (audio rate) | 64 | 42.3% | 48.5% | 60.0% | Guard + optional compression cap: no change in cost (max is OS jitter; time-scaled 53.6%) |
| 1c | slink-core | 48 kHz (audio rate) | 64 | 42.4% | 48.6% | 70.1% | Homing force in the integrate loop: +2% until specialised (loop compiled with/without homing); now back to stage 1 cost. Max is a single OS outlier (time-scaled 57.4%) |
| 4 | slink-core | 48 kHz (audio rate) | 64 | 41.3% | 47.6% | 121.7% | Touch grab (one branch per step when not grabbing): no change in cost. Max is OS jitter on a loaded machine (load average 5.6; time-scaled 108.9%) |
| 4 | slink-core | 48 kHz (audio rate) | 64 | 42.9% | 48.3% | 56.0% | Touch force field (another branch per step when off): within noise (load average 7) |
| 2 | slink-core | 60 Hz | 64 | 0.12% | 0.87% | 1.14% | Back-to-back on a high-priority thread from here on |
| 2 | slink-core | 1 kHz | 64 | 0.65% | 1.04% | 1.55% | |
| 2 | slink-core | 4 kHz | 64 | 2.12% | 2.65% | 3.20% | |
| 2 | slink-core | 48 kHz (audio rate) | 64 | **25.1%** | 27.6% | 31.6% | **Goal met.** Gathered neighbour rows, interleaved `Vec2`, displacement storage: ~5.2 µs per step (1.5x faster). Time-scaled the same. Stage 1 code on the same thread: 37.9% / 43.7% / 107% |
| 2 | slink-core | 48 kHz (audio rate) | 64 | 60-73% | 74-89% | 75-97% | `--paced` (host-like). Stage 1 code: 73-75% / 83-108% / 84-122%. Dominated by CPU clock-down between blocks (see stage 2) |
| 3 | plugin | 48 kHz (audio rate) | 64 | 26.5% | 29.6% | 33.8% | The real `processBlock`. `slink-core` in the same run: 26.3% / 28.9% / 31.4%. Time-scaled the same |
| 3 | plugin-heavy | 48 kHz (audio rate) | 64 | 38.1% | 42.4% | 47.1% | Every optional pass on, knob and touch moving |
| 3 | plugin | 48 kHz (audio rate) | 64 | 37.5% | 42.8% | 50.9% | Intel build under Rosetta (as in Live 10) |
| 3 | plugin-heavy | 48 kHz (audio rate) | 64 | 54.5% | 61.8% | 68.8% | Intel build under Rosetta |
