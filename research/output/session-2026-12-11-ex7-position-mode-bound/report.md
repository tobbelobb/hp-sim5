# EX7 position-mode bound: how far motor friction and cogging move a position-controlled drum

**Question.** EX7 lets firmware, the forward transform, flex compensation and Klipper leave motor friction (M4) and cogging (M6) uncompensated. Its approval waited on a position-mode error bound: the largest drum angle error that these losses cause when the motor is position-controlled, over holding torques, loads, speeds and directions, including what happens when the drive runs out of torque.

**Answer, in the simulator.** While the drive has torque to spare, the losses move a held drum by at most their torque divided by the drive's local stiffness. On this bench a moving drum moved at most 1.93 times that. That factor is measured, not derived. Torque to spare does not guarantee it on another line stiffness, load or damping (see [Scope and limits](#scope-and-limits)). In the 538 cases with torque to spare, no run skipped a detent or hit the servo's current limit, by the engine's own counters. With catalog losses on the catalog 1 N·m motor at up to 60% load, the held bound is 9–11 µm of line at the drum. The measured errors were at most 7.6 µm held and 21 µm moving. At the approved stress scales the held bound is 24–31 µm, and the measured errors were at most 17 µm held and 44 µm moving. Without torque to spare, the error is no longer small. An open-loop motor skips whole detents (3.77 mm of line each). A servo whose load plus breakaway friction exceeds its holding torque stays where it yielded for as long as the load lasts. In full HP3 and HP4 logo prints, compared step by step with lossless prints, the stress losses moved the effector by at most 21 µm on HP4 and 50 µm on HP3, with no steady offset and no missed steps.

This is simulator evidence on a one-drum bench and on full HP3 and HP4 logo prints. It bounds the simulator's own model of M4 and M6. The loss magnitudes are approved as stress-test inputs only (A4), not identified Hangprinter parameters.

## The bound

For the losses τ_d (Coulomb, Stribeck breakaway, cogging amplitude and windage at speed ω, all N·m):

- **Closed loop.** The simulator's servo is a PID with stiffness k_p = τ_h·p (N·m/rad), critically damped on the rotor. Its integrator removes the load. The bound is e ≤ τ_d / k_p.
- **Open loop.** The detent −τ_h·sin(p·Δθ) carries the net load τ_n at Δθ = asin(τ_n/τ_h)/p. The losses shift that equilibrium by at most e ≤ [asin((τ_n + τ_d)/τ_h) − asin(τ_n/τ_h)]/p. The stiffness falls as the load approaches τ_h. τ_n is the cable load plus the torque to accelerate the rotor and load, plus the back-EMF damper D·ω when lifting. The simulator averages the detent over the step's electrical sweep, so its peak is τ_h·sinc(p·ω·dt/2), 0.99 at 5 rad/s and 2 ms.
- **Authority.** Both bounds require τ_n + τ_d ≤ τ_h (open loop with the sinc). Outside that, see [Without torque to spare](#without-torque-to-spare).

Line error at the drum is R·e (R = 30 mm on every catalog machine, 20:20 gearing). Dividing by the mechanical advantage gives the error in line length between anchor and effector: HP3 and HP5 1; HP4 and HP5r 2 on A–C and 4 on the top line. That is not the effector's displacement. How four line-length errors move the effector depends on the line directions at that point in the workspace, so the [whole-machine prints](#whole-machine-prints) measure the displacement directly. For scale, one full step (1.8°) is 0.94 mm of line at the drum.

| Losses at τ_h = 1 N·m (p = 50) | τ_d at rest (N·m) | Closed-loop bound (µm of line) | Open-loop bound at 60% load (µm) |
|---|---:|---:|---:|
| Catalog fallbacks: Coulomb 0.002, stiction 0.003, cogging 0.01 | 0.015 | 9.0 | 11.3 |
| Approved stress: friction ×4 (Stribeck speed 0.25 rad/s), cogging ×2 | 0.040 | 24.0 | 30.6 |
| Beyond the approved stress: friction ×10, cogging ×5 | 0.100 | 60.0 | 79.1 |

## The bench

[`position_mode_bound.rs`](../../../src/wasm/cable_solver/tests/position_mode_bound.rs) builds one catalog motor drum (inertia 5 × 10⁻⁵ kg·m², 50 pole pairs, damping 0.011 N·m·s) paying 1 m of 20 kN EA line to a hanging mass. The load is therefore a set torque at any speed. Gravity ramps in over 1 s and the drum settles for 2 s more. The drum then moves for 2 s with a trapezoidal profile of 1 m/s² line acceleration, and holds for 3 s. Every case runs twice, with and without the losses. The error is the difference in drum angle between the two runs. This removes the load lag and line stretch that the losses do not cause.

The sweep covers open and closed loop, holding torques 0.5, 1 and 2 N·m (closed-loop stiffness 25, 50 and 100 N·m/rad), and loads of 10, 30, 60, 90 and 95% of holding torque. Drum speeds are ±0.1, 0.5, 2, 5 and 10 rad/s, lifting (+) and lowering (−). Loss sets are catalog, stress and ×10/×5, absolute N·m that do not scale with holding torque. That is 900 cases. The firmware's own limits reach 10 rad/s at the drum for 300 mm/s on a one-to-one line.

```sh
M=src/wasm/cable_solver/Cargo.toml
cargo test --manifest-path $M --test position_mode_bound      # three regression tests, ~8 s
cargo test --release --manifest-path $M --test position_mode_bound sweep -- --ignored --nocapture | grep '^{' > /tmp/sweep.jsonl   # ~30 s release
python3 research/output/session-2026-12-11-ex7-position-mode-bound/evidence/envelope.py /tmp/sweep.jsonl
```

The sweep in [`evidence/sweep.jsonl`](evidence/sweep.jsonl) ran on `12f6364b` plus the bench added in this change, in a release build (about 30 s; debug takes about 25 min). [`envelope.py`](evidence/envelope.py) checks the bound fields against the Python mirror in [`bound.py`](evidence/bound.py).

Every record also says what became of each run, with and without the losses. These fates come from the engine's counters, not from the final angle, so a detent skipped and recovered mid-move is still counted:

- **Open loop.** `Held`: the slip counter (`MISSED_STEPS`, every detent change in either direction) stayed at zero. `SlippedBack`: it skipped detents but ended in the commanded one (`CURRENT_MISSED_STEPS` = 0). `Lost`: it ended whole detents off.
- **Closed loop.** The engine's servo cannot slip by construction, so the bench counts the steps its drive spent at the current limit. `Held`: never at the limit. `SaturatedBack`: it hit the limit and ended within half a detent (1.9 mm of line) of its command. `NotRecovered`: it was still half a detent or more off at the end of the 3 s hold.

Each run also records its largest lag behind the command after settling.

## With torque to spare

The table lists the largest errors over all speeds and both directions, among loads that leave torque to spare.

| Mode | Losses | τ_h (N·m) | Cases | Runs that slipped or saturated | Largest held error (µm) | Held bound there (µm) | Largest moving error (µm) | Moving error / bound |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| open | catalog | 0.5 | 30 | 0 | 16.2 | 22.8 | 50.6 | 1.93 |
| open | catalog | 1 | 30 | 0 | 7.6 | 11.3 | 21.4 | 1.51 |
| open | catalog | 2 | 30 | 0 | 3.9 | 5.6 | 10.4 | 1.69 |
| open | stress | 0.5 | 29 | 0 | 37.5 | 48.5 | 109.6 | 1.50 |
| open | stress | 1 | 30 | 0 | 17.4 | 30.6 | 43.8 | 1.15 |
| open | stress | 2 | 30 | 0 | 7.9 | 15.1 | 24.3 | 1.47 |
| open | ×10/×5 | 0.5 | 29 | 0 | 112.0 | 122.7 | 305.1 | 1.43 |
| open | ×10/×5 | 1 | 30 | 0 | 51.9 | 60.7 | 92.8 | 0.99 |
| open | ×10/×5 | 2 | 30 | 0 | 20.5 | 30.2 | 48.1 | 1.14 |
| closed | catalog | 0.5 | 30 | 0 | 4.2 | 18.0 | 28.0 | 1.55 |
| closed | catalog | 1 | 30 | 0 | 1.9 | 9.0 | 12.6 | 1.37 |
| closed | catalog | 2 | 30 | 0 | 1.0 | 4.5 | 6.5 | 1.42 |
| closed | stress | 0.5 | 30 | 0 | 17.1 | 48.0 | 65.2 | 1.36 |
| closed | stress | 1 | 30 | 0 | 6.4 | 24.0 | 30.4 | 1.27 |
| closed | stress | 2 | 30 | 0 | 3.4 | 12.0 | 17.5 | 1.45 |
| closed | ×10/×5 | 0.5 | 30 | 0 | 51.5 | 120.0 | 160.5 | 1.34 |
| closed | ×10/×5 | 1 | 30 | 0 | 23.8 | 60.0 | 71.4 | 1.19 |
| closed | ×10/×5 | 2 | 30 | 0 | 10.9 | 30.0 | 39.0 | 1.30 |

- **Held.** Over the last second of the hold the error never exceeded the static bound: at most 0.91 of it open loop and 0.43 closed loop. Stiction holds the drum where the move left it. The servo's integrator then pulls part of the remaining error back.
- **Moving.** Cogging at p·ω shakes the drum, line and load. The error reached 1.93 times the static bound, with an open-loop 0.5 N·m drum at 60% load lifting at 2 rad/s. The regression test allows a factor of 2 for this bench. The factor is an observed envelope for this line, load and damping, not a property of the bound.
- **Slips.** None of the 1076 runs inside authority, with or without losses, skipped a detent or reached the current limit at any step.
- **Load and speed.** The open-loop bound grows as the load approaches holding torque, because the detent softens. The closed-loop bound does not depend on the load.

## Without torque to spare

362 cases did not leave torque for the load, acceleration, damper and losses together. The table pairs the fate of each case's run without losses with its run with losses.

| Mode | Without losses | With losses | Cases | Largest lag behind the command with losses (mm) | Largest final error with losses (mm) |
|---|---|---|---:|---:|---:|
| open | Lost | Lost | 94 | 20 567 | 20 567 |
| open | Held | Held | 69 | 1.2 | 0.8 |
| open | Held | Lost | 14 | 18 167 | 18 167 |
| open | Lost | Held | 5 | 1.1 | 0.7 |
| closed | SaturatedBack | SaturatedBack | 109 | 87 | 1.0 |
| closed | Held | Held | 39 | 0.1 | 0.0 |
| closed | SaturatedBack | NotRecovered | 19 | 510 | 510 |
| closed | Held | SaturatedBack | 5 | 0.3 | 0.1 |
| closed | Held | NotRecovered | 4 | 6.1 | 6.1 |
| closed | NotRecovered | SaturatedBack | 2 | 40 | 0.0 |
| closed | SaturatedBack | Held | 1 | 0.1 | 0.0 |
| closed | NotRecovered | NotRecovered | 1 | 45 | 7.0 |

Errors in the Held rows are the load's own lag in the detent or servo, not a loss effect. The paired loss error of those runs is in the held and moving fields of [`sweep.jsonl`](evidence/sweep.jsonl).

- **Open loop.** The load alone lost detents in 99 cases. The losses added 14, mostly lifting at low speed, and prevented 5, all lowering, where friction helps hold the load back. Each skip costs 2π/p rad, 3.77 mm of line at the drum. No run skipped a detent and later came back to its commanded one: every slip in the sweep was permanent, and the drum then kept slipping, by up to 20 m of line with a heavy load.
- **Closed loop.** The engine's servo cannot slip, but it can reach its current limit and fall behind. In 109 cases it did so with and without losses and came back, after lagging by up to 87 mm. The losses left 23 more runs off target that came back without them. In 22 of the 24 runs left off target with losses, the load plus the breakaway friction and cogging exceeded the holding torque. Examples are 95% load with stress losses on a 0.5 N·m motor, and 95% load with ×10/×5 losses on a 1 N·m motor. Lifting, the servo then cannot raise the load back and stays where it yielded, up to the whole commanded move (510 mm). Lowering, it usually came back: 18 such runs did. Losses that only slow an unloaded drum can thus strand a heavily loaded one. The other two runs, on 2 N·m motors at 95% load and 10 rad/s, have the torque to return and were still returning at the end of the 3 s hold, 5–7 mm off.
- **Slow returns.** `SaturatedBack` means within half a detent, not within the friction bound. Of the 116 closed-loop runs with losses that hit the limit and came back, 16 were still further off than their friction bound at the end of the hold, by up to 0.97 mm.

The three lossless closed-loop runs that end off target are 2 N·m motors at 95% load lowering at 10 rad/s, 9.2 mm off. The drive saturates while braking the load, and the drum is still returning at the end of the hold. With stress and ×10/×5 losses those cases came back; with catalog losses one ended 7.0 mm off. We did not investigate why the lossless drum returns more slowly.

## Whole-machine prints

The complete Hangprinter logo was printed on HP3 and HP4, open and closed loop, without losses, with the catalog fallbacks, at the stress scales and at ×10/×5. Windage stays at its default in every run. The first table lists the largest drive torque each motor needed as a fraction of its holding torque, the print's path accuracy against the G-code and the missed steps. The second measures what the losses themselves do to the effector.

| Machine | Mode | Losses | Peak drive / holding (A, B, C, D) | Shape RMS (µm) | Contour max (µm) | Tracking RMS (µm) | Missed steps | Score |
|---|---|---|---|---:|---:|---:|---:|---:|
| hp4 | open | none | 0.31, 0.28, 0.30, 0.08 | 15.2 | 78.9 | 142.7 | 0 | 97.97 |
| hp4 | open | catalog | 0.32, 0.29, 0.31, 0.09 | 15.4 | 78.4 | 142.0 | 0 | 97.94 |
| hp4 | open | stress | 0.33, 0.31, 0.32, 0.10 | 16.1 | 84.0 | 139.8 | 0 | 97.86 |
| hp4 | open | ×10/×5 | 0.37, 0.36, 0.37, 0.16 | 20.6 | 100.3 | 136.2 | 0 | 97.28 |
| hp4 | closed | none | 0.36, 0.32, 0.34, 0.09 | 15.9 | 99.1 | 373.1 | 0 | 97.75 |
| hp4 | closed | catalog | 0.36, 0.33, 0.35, 0.09 | 16.1 | 99.8 | 372.5 | 0 | 97.75 |
| hp4 | closed | stress | 0.38, 0.35, 0.36, 0.11 | 16.7 | 99.1 | 370.8 | 0 | 97.69 |
| hp4 | closed | ×10/×5 | 0.41, 0.39, 0.41, 0.16 | 20.5 | 100.9 | 367.4 | 0 | 97.22 |
| hp3 | open | none | 0.18, 0.16, 0.17, 0.10 | 24.0 | 94.9 | 148.5 | 0 | 96.99 |
| hp3 | open | catalog | 0.18, 0.16, 0.17, 0.11 | 24.6 | 93.9 | 147.2 | 0 | 96.91 |
| hp3 | open | stress | 0.20, 0.18, 0.18, 0.12 | 27.3 | 100.9 | 143.9 | 0 | 96.57 |
| hp3 | open | ×10/×5 | 0.24, 0.22, 0.23, 0.18 | 42.2 | 142.7 | 141.6 | 0 | 94.88 |
| hp3 | closed | none | 0.22, 0.19, 0.21, 0.12 | 27.6 | 124.9 | 374.3 | 0 | 96.44 |
| hp3 | closed | catalog | 0.22, 0.20, 0.21, 0.13 | 28.1 | 124.1 | 373.1 | 0 | 96.44 |
| hp3 | closed | stress | 0.24, 0.21, 0.22, 0.14 | 30.1 | 123.8 | 369.9 | 0 | 96.20 |
| hp3 | closed | ×10/×5 | 0.28, 0.26, 0.27, 0.19 | 43.5 | 154.0 | 364.7 | 0 | 94.69 |

- **Torque to spare.** No motor needed more than 41% of its holding torque, even at ×10/×5. Both prints therefore stay in the small-error regime of the bench, and no run missed a step.
- **Tracking.** Tracking RMS, the lag behind the commanded position, barely changed with the losses. The closed-loop servo lags more than open loop in both machines, with or without losses.

### Effector displacement caused by the losses

Every print stores the effector body's position after each 2 ms step (`--trace`). Prints of one machine and drive mode run the same commands, so each step is the same instant in every run. The displacement the losses cause is the run with losses minus the lossless run, step by step, over all 1 038 258 steps ([`logo_pairs.py`](evidence/logo_pairs.py), [`logo_pairs.jsonl`](evidence/logo_pairs.jsonl)). Nothing is fitted or removed, so a steady offset counts in full. It is also listed on its own.

| Machine | Mode | Losses | RMS (µm) | 95th percentile (µm) | Largest (µm) | Mean offset (µm) | Horizontal RMS (µm) | Vertical RMS (µm) |
|---|---|---|---:|---:|---:|---:|---:|---:|
| hp4 | open | catalog | 4.0 | 6.4 | 9.5 | 0.07 | 3.8 | 1.3 |
| hp4 | open | stress | 8.6 | 14.1 | 20.8 | 0.19 | 8.2 | 2.8 |
| hp4 | open | ×10/×5 | 21.6 | 35.2 | 52.1 | 0.47 | 20.4 | 7.0 |
| hp4 | closed | catalog | 3.3 | 5.2 | 8.3 | 0.02 | 3.0 | 1.3 |
| hp4 | closed | stress | 7.1 | 11.3 | 19.8 | 0.06 | 6.6 | 2.7 |
| hp4 | closed | ×10/×5 | 17.9 | 28.3 | 47.7 | 0.16 | 16.6 | 6.8 |
| hp3 | open | catalog | 8.9 | 13.5 | 22.3 | 0.10 | 7.4 | 5.0 |
| hp3 | open | stress | 19.1 | 29.1 | 43.9 | 0.33 | 15.8 | 10.8 |
| hp3 | open | ×10/×5 | 47.9 | 72.5 | 107.5 | 0.97 | 39.6 | 27.0 |
| hp3 | closed | catalog | 8.6 | 12.8 | 19.6 | 0.01 | 7.1 | 4.8 |
| hp3 | closed | stress | 18.6 | 28.1 | 49.5 | 0.08 | 15.2 | 10.6 |
| hp3 | closed | ×10/×5 | 45.9 | 69.3 | 117.1 | 0.20 | 38.0 | 25.7 |

- **Size.** At the approved stress scales the losses moved the effector by 7–9 µm RMS and at most 21 µm on HP4, and by 19 µm RMS and at most 50 µm on HP3. HP4's displacement is about half of HP3's, consistent with its 2:1 reeving.
- **Shape RMS hides most of it.** The rise in shape RMS (0.8–3.3 µm at stress) is much smaller than the displacement. A difference of two RMS values is not the RMS of the difference. A displacement d that does not line up with the existing path error e raises the RMS only to about √(e² + d²).
- **No hidden offset.** The mean offset over the print is under 0.4 µm at stress and under 1 µm at ×10/×5. Friction does not shift the print as a whole here, so the shape metric's offset removal hides nothing systematic.
- **Against the bench.** The bench bounds one line's length error at the drum. On HP3 at stress, the largest displacement was 44 µm open loop and 50 µm closed loop. Those are 1.8 and 2.1 times the one-line held bound at the loads these motors carried, about 24 µm. The effector combines four lines' errors through the workspace geometry, and the machine's line and load dynamics differ from the bench. So the bench's factor of 2 does not carry over to effector displacement. Machine-level checks like this one are needed for each configuration EX7 covers.

The prints used revision `12f6364b` with this change's `tests/benchmark/logo_accuracy.mjs`, which adds `--scene`, `--trace` and `peakDriveFraction`. The traced prints reproduced the first untraced prints' metrics exactly. The native addon was a release build without profile-guided optimisation:

```sh
node scripts/build_native_physics.mjs --no-pgo --output /tmp/ex7/addon/physics.node
PYTHONPATH=. .venv/bin/python research/output/session-2026-12-11-ex7-position-mode-bound/evidence/make_scenes.py /tmp/ex7/scenes
export HP_SIM5_NATIVE_ENGINE=/tmp/ex7/addon/physics.node
node tests/benchmark/logo_accuracy.mjs --machine hp4 --open-loop --scene /tmp/ex7/scenes/hp4_stress.usda --trace /tmp/traces/hp4_open_stress.bin
python3 research/output/session-2026-12-11-ex7-position-mode-bound/evidence/logo_table.py research/output/session-2026-12-11-ex7-position-mode-bound/evidence/logo.jsonl
.venv/bin/python research/output/session-2026-12-11-ex7-position-mode-bound/evidence/logo_pairs.py /tmp/traces
```

Catalog runs pass the unchanged `public/usd_scenes/{hp3,hp4}.usda`. Traces are named `{hp3,hp4}_{open,closed}_{none,catalog,stress,10x}.bin`. They are 25 MB each and are not kept; rerun the prints to regenerate them. All 16 raw outputs are in [`evidence/logo.jsonl`](evidence/logo.jsonl). On a 2-vCPU machine an HP4 print takes about 3.5 minutes and an HP3 print about 1.5 minutes.

## Scope and limits

- This bounds the simulator's model: the M4 friction law and M6 sinusoidal cogging as implemented, with the closed-loop PID and the open-loop detent. Hardware servos (ODrive, Mechaduino) have other gains and their own anticogging. Their stiffness must be substituted into the same bound.
- The factor of 2 between moving and held error is an envelope observed on this bench, not a consequence of the bound. Torque to spare does not guarantee it. Cogging at p·ω can excite the line and load, and how much depends on line stiffness, mass and damping. The bench uses a 1 m line of 20 kN EA and line damping 10 N·s. A Hangprinter's line stiffness changes a lot across its workspace with line length and reeving, so a stiffer, lighter or less damped configuration could amplify more. The EX7 envelope should carry this as a measured factor for the tested configurations, backed by machine-level checks like the logo prints, not as a general bound.
- Inertia enters the authority condition through the bench's 1 m/s² line acceleration. The firmware allows 3 m/s². Faster moves use more of the drive's torque and leave less to spare.
- The bench has one drum. On a machine, a yielding motor loads the others (`motor_load.rs` covers this coupling).
- The torque-mode force error is a separate question (`M4-M6/torque-mode-bias`) and is not addressed here.

## What would change the conclusion

A measured Hangprinter motor friction or cogging torque far above the stress scales, a hardware servo stiffness well below τ_h·p, print loads that leave less than τ_d of torque to spare, or a machine configuration where cogging resonates with the line and load more strongly than on the bench. Each would move a machine from the small-error regime into the slipping or stranded one.
