# A single cable solver for the native and Wasm engines

The solver now gathers the predicted route once, solves for cable tensions and applies one combined displacement to each body and shaft. It stops after one projected sweep when the rows already balance. Mechanically independent groups are solved separately in large scenes. Groups of up to 64 coupled rows get a dense active-set correction. Larger connected groups and singular active blocks continue sequential refinement within a bounded budget. The native addon and the browser build use the same Rust code. The public numerical strategy selector has been removed.

## Physical checks

- **Slack and release.** A mass moving at 2 m/s first takes up slack with zero force. On crossing into stretch, tension matches the sum of the elastic force and damping on the newly stretched length. Reversing the velocity releases the line. The test covers a spring with damping and a pure damper.
- **Motor limits.** Two lines each exerting 0.30 N·m in opposite directions keep a shaft still, even with a 0.05 N·m drive. A sustained overload on an open-loop rotor skips detents. A saturated servo under load retains its bearing losses. The motor limit applies to the drive after summing all cable loads. For an open-loop rotor the holding limit bounds its electromagnetic torque. The speed damper is separate. This interpretation remains open for maintainer review under A18.
- **Energy.** For a vertical chain of two masses, sum kinetic energy, gravitational potential and the integral of each cable's tensile force. With unit rest length and stretch *d*, the elastic energy is EA × (*d* − log1p(*d*)). The hardest case has masses 0.01 and 5 kg, axial stiffnesses 20 MN and 20 kN, and zero damping. At 2 ms over 4,500 steps the old solver gained up to 0.105981 J above release energy, with a single-step rise of 0.007936 J. The new solver had no increase to 1 nJ in any of the three tested mass and stiffness combinations. Adding 65 independent masses to this chain exposed a 0.000456 J single-step gain when the dense limit was global. Applying the limit to mechanically connected groups restores the same passive energy test with the extra masses. Final tensions matched the supported weights within 0.002 N. A separate routed-chain stress test covers an extreme mass ratio and a span that contracts all the way to its fixed guide.
- **Spool rotation.** Four one-step recordings preserve the original host input, material and friction history. They come from heavy HP3 steps 260, 2400 and 14910 and standard HP4 logo step 2440 on revision `f54188f`. Reversing path registration left the encoder angles identical at stored precision and changed tension by at most 2.85 × 10⁻¹⁴ N. On HP3 step 14910 the shaft moved −0.00694 rad at −0.952 N·m with a 1.0 N·m limit. The earlier solver slipped 0.069 rad on an intermediate estimate. The two historical answers at startup differed by 0.1°. The tests establish independence of correction order in the new formulation. They do not identify the individual contributions to that old difference.

At the initial unification, the Rust suite passed 92 tests with one profiling replay ignored. All 617 Jest tests and 11 stability checks passed. The existing one-substep HP5r held-pose test still records creep of 0.359 mm in 0.5 s. Its four-substep check passed.

The [tests](../../../src/wasm/cable_solver/tests/coupled_solve.rs) include the recorded states. The [historical reproduction](../session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/evidence/reproduce_counterexamples.sh) runs at the old revision. The step uses a linearized route. No timestep-independent accuracy or general passivity bound follows from these tests.

## DaRUS verification

All eight DaRUS-4614 CircPath runs passed the existing acceptance tests against the FARO tracker, with reflector RMS errors from 24.00 to 31.96 mm. PlaneA RMS was 16.028 mm with measured encoders and 25.515 mm with firmware commands, versus 16.028 and 25.525 mm on the baseline. The trajectory agreement was preserved. Cable-force RMS error remained 172–173 N. In the blind sag test the simulated drop was 1.85 mm, while the two tracker comparisons gave 3.69 and 4.40 mm. The independent Rust tests using DaRUS-3600, 4614 and 5171 passed.

## Speed gained by unifying the solver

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

The maintainer independently reported a browser HP5r calibration with 18 kN line stiffness, 35% hysteresis and stick-slip. It accepted after five retained sweeps, with 0.0363 mm range RMS and 2.465 mm estimated anchor uncertainty. This run supplies a browser result. Its uncertainty estimate is a different quantity from the errors against known simulated anchors in the table.

The HP5r firmware round-trip test exposed a sampling problem. At a fixed torque, the shaft encoder varied by 0.45–0.54° over a second in the native run. One reading at the end of each hold could reverse the observed direction of a small load change. The test now compares the mean of 20 readings over the final second at each of 0.25, 0.35, 0.45 and 0.25 N·m. The measured native angles were −0.466, −0.717, −0.803 and −0.411°. The Wasm angles were −0.463, −0.590, −0.852 and −0.468°. Both showed a resolved response to each increase and recovery on unloading. The source of the within-hold motion remains open.

## When a step can be accepted

A 1 m inextensible cable cannot span two fixed anchors 1.01 m apart. Revision `b010f57b` advanced this case and reported zero force. It also accepted a manufactured finite matrix correction with 1.49 × 10⁻⁸ m of residual at a requested tolerance of 10⁻¹² m, and another where arithmetic overflowed on an unloaded row. These are reproduced defects.

The engine now checks each loaded or slack row against the motion from its final impulses. Projection, rounded division and reaching the sweep limit cannot bypass that check. An unsatisfied solve or non-finite step returns an error and restores the starting state. Tests cover an unbalanced chain of 65 moving masses, the two fixed anchors, and finite inputs that overflow. Both JavaScript hosts reject a bad step, preserve their exposed state and accept a corrected retry.

A sliding line on a worn pulley must also meet the existing tension-drop tolerance. In the HP4 worn-bearing print, one update of the tension ratios left a 0.08819 N drop where the bearing law called for 0.09067 N. This exceeded its 1% tolerance even after repeated passes. The refiner now follows the change of slope between bearing-limited and traction-limited loads while preserving the weighted tension sum. It reports failure if the remaining imbalance exceeds the budget.

## How much motion one frozen route can represent

**A rope pulling on a turning arm.** A fixed anchor pulls the tip of a 100 mm arm with a frictionless pivot. The free span starts at 250 mm with 40 N tension. Both direction and leverage change as the arm turns. We integrated the independent angular equation from tension and moment arm in 10 µs steps, and compared the simulator over 20 ms. We also measured the error in freezing the direction within each correction by recomputing the exact final span on the circular arc.

**A mass swinging sideways.** In zero gravity a 1 kg mass can orbit at 4 m/s on a 0.5 m radius with constant 32 N rope tension. The reference is the exact circular orbit. We measured the worst position and force errors during 100 ms.

| Step | Turning arm tip error (mm) | Arm force error against actual span (N) | Orbit position error (mm) | Orbit tension error (N) |
|---|---:|---:|---:|---:|
| 4 ms | 8.19 | 0.409 | 4.66 | 4.04 |
| 2 ms | 4.59 | 0.135 | 2.37 | 2.27 |
| 1 ms | 2.43 | 0.038 | 1.20 | 1.27 |
| 0.5 ms | 1.23 | 0.010 | 0.60 | 0.71 |

At 2 ms the arm turned at most 0.034 rad per step. Freezing the route accounted for at most 4.47 µm of span error within a correction, falling to 0.35 µm at 1 ms. The geometric bound used in the test is ½(a + a²/Lmin) × δθ², where *a* is the arm length, *Lmin* a lower bound on free span and *δθ* the angular correction from the predicted pose. The larger tip and orbit errors in the table include time integration over the whole motion. These are measured bounds for the stated loads and speeds. Shorter spans, larger turns, and changing contact topology remain outside that evidence.

## Cost of checking every accepted step

We compared the fixes with the previous PR head (`b010f57b`) on the same CPU core. Each entry is the median wall time of five replays of the same 30,000 recorded steps after 5,000 warmup steps. The largest increase was 2.68% on the HP4 logo print. Physics time alone rose by at most 1.14 µs per step across the six workloads.

| Machine | Logo before → after (ms) | Calibration before → after (ms) |
|---|---:|---:|
| HP3 | 885.45 → 884.35 | 590.60 → 602.33 |
| HP4 | 1917.23 → 1968.64 | 1517.23 → 1535.32 |
| HP5 | 1057.39 → 1070.57 | 706.15 → 709.73 |

With the fixes, the reflector RMS values matched the previous PR head on all ten DaRUS CircPath and PlaneA replays. The solver also completed 150,000 recorded steps from the disturbed HP5r calibration. The final Rust suite passed 97 tests, with one profiling replay ignored. All 617 Jest tests and 11 stability checks passed.

For these five-repeat timings the corrected native addon SHA-256 was `863fa500a39a4a142a5b83d87523897561c21c1d329621d6de0060b5f25657e4`. The Wasm binary used for the final DaRUS replay was `043eea45f3f65e8826476b8312879fdd13df473d3df8c9c25f68de0110a654cd`.

## Reproduction

Run from the repository root with the usual native and Wasm build toolchains and the reference fixtures installed. The replay benchmark takes two production addons and the logo and calibration traces described in its header.

```sh
cargo test --locked --release --manifest-path src/wasm/cable_solver/Cargo.toml
node scripts/reference_data/measure_iso9283.mjs /tmp/iso9283.json --wasm-source committed
taskset -c 4 bash scripts/bench_coupled_solve.sh /tmp/cable-bench "$BASELINE_ADDON" "$CANDIDATE_ADDON" 5
.venv/bin/python scripts/compare_autocal_solvers.py --out /tmp/cable-autocal --baseline "$BASELINE_ADDON" --candidate "$CANDIDATE_ADDON" --only candidate --machines hangprinter_3 hangprinter_4 hangprinter_5 hangprinter_5_pulley_reduced_hyst_stickslip hangprinter_3_hyst_stickslip
```

For the initial unification timings, the baseline was the default solver from `f54188f029f123d46fd254870597147ab6e87926`. The candidate native SHA-256 was `4917c699e1222a14e382494de6ef2a84ccb2f259d14f28dbf540382e9270b9ad` and the measured Wasm SHA-256 was `8392cb5f2fc226dc6ca7d314ce16dc6705f3d63e1c2d9f850774017cdc13e241`.
