# A single cable solver for the native and Wasm engines

The solver now gathers the predicted route once, solves for cable tensions and applies one combined displacement to each body and shaft. It stops after one projected sweep when the rows already balance. Mechanically independent groups are solved separately in large scenes. Groups of up to 64 coupled rows get a dense active-set correction. Larger connected groups and singular active blocks continue sequential refinement within a bounded budget. The native addon and the browser build use the same Rust code. The public numerical strategy selector has been removed.

## Physical checks

- **Slack and release.** A mass moving at 2 m/s first takes up slack with zero force. On crossing into stretch, tension matches the sum of the elastic force and damping on the newly stretched length. Reversing the velocity releases the line. The test covers a spring with damping and a pure damper.
- **Motor limits.** Two lines each exerting 0.30 N·m in opposite directions keep a shaft still, even with a 0.05 N·m drive. A sustained overload on an open-loop rotor skips detents. A saturated servo under load retains its bearing losses. The motor limit applies to the drive after summing all cable loads. For an open-loop rotor the holding limit bounds its electromagnetic torque. The speed damper is separate. This interpretation remains open for maintainer review under A18.
- **Energy.** For a vertical chain of two masses, sum kinetic energy, gravitational potential and the integral of each cable's tensile force. With unit rest length and stretch *d*, the elastic energy is EA × (*d* − log1p(*d*)). The hardest case has masses 0.01 and 5 kg, axial stiffnesses 20 MN and 20 kN, and zero damping. At 2 ms over 4,500 steps the old solver gained up to 0.105981 J above release energy, with a single-step rise of 0.007936 J. The new solver had no increase to 1 nJ in any of the three tested mass and stiffness combinations. Adding 65 independent masses to this chain exposed a 0.000456 J single-step gain when the dense limit was global. Applying the limit to mechanically connected groups restores the same passive energy test with the extra masses. Final tensions matched the supported weights within 0.002 N. A separate routed-chain stress test covers an extreme mass ratio and a span that contracts all the way to its fixed guide.
- **Spool rotation.** Four one-step recordings preserve the original host input, material and friction history. They come from heavy HP3 steps 260, 2400 and 14910 and standard HP4 logo step 2440 on revision `f54188f`. Reversing path registration left the encoder angles identical at stored precision and changed tension by at most 2.85 × 10⁻¹⁴ N. On HP3 step 14910 the shaft moved −0.00694 rad at −0.952 N·m with a 1.0 N·m limit. The earlier solver slipped 0.069 rad on an intermediate estimate. The two historical answers at startup differed by 0.1°. The tests establish independence of correction order in the new formulation. They do not identify the individual contributions to that old difference.

The Rust suite passed 92 tests with one profiling replay ignored. All 617 Jest tests and 11 stability checks passed. The existing one-substep HP5r held-pose test still records creep of 0.359 mm in 0.5 s. Its four-substep check passed.

The [tests](../../../src/wasm/cable_solver/tests/coupled_solve.rs) include the recorded states. The [historical reproduction](../session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/evidence/reproduce_counterexamples.sh) runs at the old revision. The step uses a linearized route. No timestep-independent accuracy or general passivity bound follows from these tests.

## DaRUS verification

All eight DaRUS-4614 CircPath runs passed the existing acceptance tests against the FARO tracker, with reflector RMS errors from 24.00 to 31.96 mm. PlaneA RMS was 16.028 mm with measured encoders and 25.515 mm with firmware commands, versus 16.028 and 25.525 mm on the baseline. The trajectory agreement was preserved. Cable-force RMS error remained 172–173 N. In the blind sag test the simulated drop was 1.85 mm, while the two tracker comparisons gave 3.69 and 4.40 mm. The independent Rust tests using DaRUS-3600, 4614 and 5171 passed.

## Measured speed

Both native addons used production profile-guided builds on the same i7-12700K, pinned to CPU 4 under concurrent calibration load. Each entry is the median of three 30,000-step recordings after 5,000 warmup steps. The first pair times physics inside Node. The second pair includes host replay and observations. Each run uses the same command or event stream. Wall times exclude process startup and scene loading.

| Machine and recording | Physics before → after (µs/step) | Replay wall before → after (s) |
|---|---:|---:|
| HP3 logo | 32.25 → 29.77 | 1.097 → 1.035 |
| HP4 logo | 117.18 → 65.82 | 3.654 → 2.123 |
| HP5 logo | 34.73 → 33.36 | 1.168 → 1.129 |
| HP3 calibration | 88.43 → 21.98 | 2.673 → 0.679 |
| HP4 calibration | 155.99 → 52.01 | 4.711 → 1.595 |
| HP5 calibration | 115.97 → 24.33 | 3.499 → 0.751 |

Instrumentation on 10,000 baseline steps put attachment updates at about 7, 24 and 9 µs/step on HP3, HP4 and HP5. HP4 body synchronization took another 10 µs/step. The implementation uses algebraic circle tangents, reuses the attachment plane and skips frame transformations when the frame is unchanged. The solver sums body corrections before synchronizing poses. Motor retries reuse snapshot buffers. The timings above measure these changes together.

## Full autocalibration

All five simulations ran the normal full-auto procedure against RRF and applied the resulting calibration. Accuracy is the maximum absolute error of an anchor coordinate against the scene truth. Each HP5 run accepted 80 extra-sensor measurements from 100 points. Times are for the complete calibration with five jobs started in parallel.

| Machine | Stopping reason | Sweeps | Points | Anchor error (mm) | Wall (s) |
|---|---|---:|---:|---:|---:|
| HP3 | stable-estimate | 6 | 120 | 0.39 | 167 |
| HP4 | stable-estimate | 7 | 140 | 1.33 | 315 |
| HP5 | good-fit | 5 | 100 | 0.64 | 188 |
| HP3 with hysteresis and stick-slip | stable-estimate | 16 | 311 | 5.96 | 767 |
| Reduced-pulley HP5 with hysteresis and stick-slip | good-fit | 5 | 100 | 3.51 | 382 |

The earlier default solver recorded 0.39, 0.44 and 0.52 mm on nominal HP3, HP4 and HP5. The new HP4 fit crossed 1 mm. On HP3 with hysteresis and stick-slip, the earlier default reached 3.43 mm in six sweeps. The new solver took 16 sweeps and the largest error was in anchor D's height. Its last fitted step moved only 0.36 mm. This illustrates the difference between a stable estimate and accurate anchors on disturbed hardware models. These single runs establish completion and expose the accuracy tradeoff. The paired replay timings above measure speed under matched inputs. [Earlier calibration results](../session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/evidence/autocal_closed_loop_table.md)

## Reproduction

Run from the repository root with the usual native and Wasm build toolchains and the reference fixtures installed. The replay benchmark takes two production addons and the logo and calibration traces described in its header.

```sh
cargo test --locked --release --manifest-path src/wasm/cable_solver/Cargo.toml
node scripts/reference_data/measure_iso9283.mjs /tmp/iso9283.json --wasm-source committed
taskset -c 4 bash scripts/bench_coupled_solve.sh /tmp/cable-bench "$BASELINE_ADDON" "$CANDIDATE_ADDON" 3
.venv/bin/python scripts/compare_autocal_solvers.py --out /tmp/cable-autocal --baseline "$BASELINE_ADDON" --candidate "$CANDIDATE_ADDON" --only candidate --machines hangprinter_3 hangprinter_4 hangprinter_5 hangprinter_5_pulley_reduced_hyst_stickslip hangprinter_3_hyst_stickslip
```

The timing baseline was the default solver from `f54188f029f123d46fd254870597147ab6e87926`. The candidate native SHA-256 was `4917c699e1222a14e382494de6ef2a84ccb2f259d14f28dbf540382e9270b9ad` and the measured Wasm SHA-256 was `8392cb5f2fc226dc6ca7d314ce16dc6705f3d63e1c2d9f850774017cdc13e241`.
