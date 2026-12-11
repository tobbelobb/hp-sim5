# EX7 position-mode bound: how far motor friction and cogging move a position-controlled drum

**Question.** EX7 lets firmware, the forward transform, flex compensation and Klipper leave motor friction (M4) and cogging (M6) uncompensated. Its approval waited on a position-mode error bound: the largest drum angle error that these losses cause when the motor is position-controlled, over holding torques, loads, speeds and directions, including what happens when the drive runs out of torque.

**Answer, in the simulator.** While the drive has torque to spare, the losses move a held drum by at most their torque divided by the drive's local stiffness. A moving drum moves at most twice that. In the 538 cases with torque to spare, none lost position. With catalog losses on the catalog 1 N·m motor at up to 60% load, the held bound is 9–11 µm of line at the drum. The measured errors were at most 7.6 µm held and 21 µm moving. At the approved stress scales the held bound is 24–31 µm, and the measured errors were at most 17 µm held and 44 µm moving. Without torque to spare, the error is no longer small. An open-loop motor skips whole detents (3.77 mm of line each). A servo whose load plus breakaway friction exceeds its holding torque stays where it yielded for as long as the load lasts.

This is simulator evidence on a one-drum bench and on full HP3 and HP4 logo prints. It bounds the simulator's own model of M4 and M6. The loss magnitudes are approved as stress-test inputs only (A4), not identified Hangprinter parameters.

## The bound

For the losses τ_d (Coulomb, Stribeck breakaway, cogging amplitude and windage at speed ω, all N·m):

- **Closed loop.** The simulator's servo is a PID with stiffness k_p = τ_h·p (N·m/rad), critically damped on the rotor. Its integrator removes the load. The bound is e ≤ τ_d / k_p.
- **Open loop.** The detent −τ_h·sin(p·Δθ) carries the net load τ_n at Δθ = asin(τ_n/τ_h)/p. The losses shift that equilibrium by at most e ≤ [asin((τ_n + τ_d)/τ_h) − asin(τ_n/τ_h)]/p. The stiffness falls as the load approaches τ_h. τ_n is the cable load plus the torque to accelerate the rotor and load, plus the back-EMF damper D·ω when lifting. The simulator averages the detent over the step's electrical sweep, so its peak is τ_h·sinc(p·ω·dt/2), 0.99 at 5 rad/s and 2 ms.
- **Authority.** Both bounds require τ_n + τ_d ≤ τ_h (open loop with the sinc). Outside that, see [Without torque to spare](#without-torque-to-spare).

Line error at the drum is R·e (R = 30 mm on every catalog machine, 20:20 gearing). At the effector it is divided by the mechanical advantage: HP3 and HP5 1; HP4 and HP5r 2 on A–C and 4 on the top line. For scale, one full step (1.8°) is 0.94 mm of line at the drum.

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
cargo test --manifest-path $M --test position_mode_bound sweep -- --ignored --nocapture | grep '^{' > /tmp/sweep.jsonl   # ~25 min debug
python3 research/output/session-2026-12-11-ex7-position-mode-bound/evidence/envelope.py /tmp/sweep.jsonl
```

The sweep in [`evidence/sweep.jsonl`](evidence/sweep.jsonl) ran on `12f6364b` plus the bench added in this change. The `bound_*` fields in that file come from an earlier draft of the open-loop bound that let the damper relieve a lowering load. [`envelope.py`](evidence/envelope.py) recomputes the bound with the final formula ([`bound.py`](evidence/bound.py)); the measured fields are unaffected.

## With torque to spare

The table lists the largest errors over all speeds and both directions, among loads that leave torque to spare.

| Mode | Losses | τ_h (N·m) | Cases | Slips | Largest held error (µm) | Held bound there (µm) | Largest moving error (µm) | Moving error / bound |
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
- **Moving.** Cogging at p·ω shakes the drum, line and load. The error reached 1.93 times the static bound, with an open-loop 0.5 N·m drum at 60% load lifting at 2 rad/s. The regression test allows a factor of 2.
- **Load and speed.** The open-loop bound grows as the load approaches holding torque, because the detent softens. The closed-loop bound does not depend on the load.

## Without torque to spare

362 cases did not leave torque for the load, acceleration, damper and losses together.

| Mode | Cases | The lossless run also ends off target | The losses alone put it off target | Largest final error with losses (mm) |
|---|---:|---:|---:|---:|
| open | 182 | 99 | 14 | 20 567 |
| closed | 180 | 3 | 23 | 510 |

- **Open loop.** The load alone skips detents in 99 cases, and the losses add 14 more. Each skip costs 2π/p rad, 3.77 mm of line at the drum. Once it slips, the drum can run away with a heavy load.
- **Closed loop.** The servo yields and normally returns. In 23 cases the load plus the breakaway friction and cogging exceeded the holding torque. Examples are 95% load with stress losses on a 0.5 N·m motor, and 95% load with ×10/×5 losses on a 1 N·m motor. The servo then cannot lift the load back and stays where it yielded, up to the whole commanded move (510 mm). Losses that only slow an unloaded drum can thus strand a heavily loaded one.

The three lossless closed-loop cases that end off target are 2 N·m motors at 95% load lowering at 10 rad/s. The drive saturates while braking the load, and the drum is still returning at the end of the 3 s hold. With losses, the same cases end within their friction bound. We did not investigate why the lossless drum returns more slowly.

## Whole-machine prints

The complete Hangprinter logo was printed on HP3 and HP4, open and closed loop, without losses, with the catalog fallbacks, at the stress scales and at ×10/×5. Windage stays at its default in every run. The table lists the largest drive torque each motor needed as a fraction of its holding torque, the print's path accuracy and the missed steps.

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
- **Accuracy.** Shape RMS is the path error after removing the print's mean offset. Stress losses raised it by 0.9 µm open loop and 0.8 µm closed loop on HP4, and by 3.3 and 2.5 µm on HP3. At ×10/×5 the rise was 5 µm on HP4 and 16–18 µm on HP3. These rises stay below the drum-side bound for the same losses: 24–31 µm at stress and 60–79 µm at ×10/×5, held, on a one-to-one line. HP4's 2:1 and 4:1 reeving divides the drum error at the effector, which fits its smaller rise.
- **Tracking.** Tracking RMS, the lag behind the commanded position, barely changed with the losses. The closed-loop servo lags more than open loop in both machines, with or without losses.

The prints used revision `12f6364b` with the working-tree changes to `tests/benchmark/logo_accuracy.mjs` that add `--scene` and `peakDriveFraction`. The native addon was a release build without profile-guided optimisation:

```sh
node scripts/build_native_physics.mjs --no-pgo --output /tmp/ex7/addon/physics.node
PYTHONPATH=. .venv/bin/python research/output/session-2026-12-11-ex7-position-mode-bound/evidence/make_scenes.py /tmp/ex7/scenes
export HP_SIM5_NATIVE_ENGINE=/tmp/ex7/addon/physics.node
node tests/benchmark/logo_accuracy.mjs --machine hp4 --open-loop --scene /tmp/ex7/scenes/hp4_stress.usda
python3 research/output/session-2026-12-11-ex7-position-mode-bound/evidence/logo_table.py research/output/session-2026-12-11-ex7-position-mode-bound/evidence/logo.jsonl
```

Catalog runs pass the unchanged `public/usd_scenes/{hp3,hp4}.usda`. All 16 raw outputs are in [`evidence/logo.jsonl`](evidence/logo.jsonl). Each print takes about four minutes on a 2-vCPU machine.

## Scope and limits

- This bounds the simulator's model: the M4 friction law and M6 sinusoidal cogging as implemented, with the closed-loop PID and the open-loop detent. Hardware servos (ODrive, Mechaduino) have other gains and their own anticogging. Their stiffness must be substituted into the same bound.
- The dynamic factor of 2 depends on how the line and load resonate with the cogging frequency p·ω. The bench uses a 1 m line of 20 kN EA and line damping 10 N·s. A stiffer, lighter or less damped machine could amplify more.
- Inertia enters the authority condition through the bench's 1 m/s² line acceleration. The firmware allows 3 m/s². Faster moves use more of the drive's torque and leave less to spare.
- The bench has one drum. On a machine, a yielding motor loads the others (`motor_load.rs` covers this coupling).
- The torque-mode force error is a separate question (`M4-M6/torque-mode-bias`) and is not addressed here.

## What would change the conclusion

A measured Hangprinter motor friction or cogging torque far above the stress scales, a hardware servo stiffness well below τ_h·p, or print loads that leave less than τ_d of torque to spare. Each would move a machine from the small-error regime into the slipping or stranded one.
