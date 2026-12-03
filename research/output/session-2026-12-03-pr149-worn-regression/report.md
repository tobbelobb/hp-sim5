# PR #149 worn-bearing calibration regression

HP5r, seed 1, matched pairs, EA 18,000 N and 0.002 N·m per worn bearing. Headless native runs use a 2 ms step, one substep, 20 cable iterations and layering off.

The first tuning change is at `b886e978` (bearing tension transmission). The regressed rough-sweep trajectory begins at `df23021e` (cogging), and the subsequent probe's force assumptions explain the large EA error. Both physics corrections pass their isolated checks.

## Engine bisection

The same `0f233659` collector and seed-1 scene were run with each native build through the first force-tuning checkpoint. The third edge-ramp sample and the final force-tuning travel both first change at `b886e978` (B1 on-step band refinement). The cogging correction at `df23021e` accounts for a smaller second change and is the first commit with the exact current tuning signature. The servo and checkpoint commits leave these readings unchanged.

| Native engine | Third edge-ramp travel (°) | Final d_max (°) | Force tuning end (sim s) |
| --- | ---: | ---: | ---: |
| `ed618ea9` | 105.900 | 3512.880 | 106.77 |
| `b886e978` | 103.480 | 3512.970 | 105.77 |
| `510dec98` | 103.480 | 3512.970 | 105.77 |
| `df23021e` | 103.100 | 3512.960 | 105.77 |
| `d9895a99` | 103.100 | 3512.960 | 105.77 |
| `c79e6da1` | 103.100 | 3512.960 | 105.77 |
| `dcb3dc8f` | 103.100 | 3512.960 | 105.77 |
| `0f233659` | 103.100 | 3512.960 | 105.77 |

All versions select the same force edge, 8.3668 N. The acceptance archives identify 3512.880° with the old engine and 3512.960° with the newer one. The subsequent size tuning gives a stronger discriminator. Maximum travel is 494.497 mm on the old archive, 494.481 mm at both `b886e978` and `510dec98`, and 503.822 mm starting at `df23021e`. The latter signature first appears with the exact swept mean alone, which also gives 503.822 mm. Applying only the fixed-point bisection gives 511.085 mm.

Restoring the pre-`b886e978` band solve in the current head still gives a 511.074 mm range, a four-sweep rough bootstrap, and a single-step first D probe (22.37 → 32.60 → 22.37 N). Thus the worn-bearing correction is unnecessary for the regressed probe schedule.

The first three rough sweeps at `df23021e` match all 576 finite length entries in the newer acceptance archive exactly. At `b886e978` those lengths differ from the old archive by 0.031 mm RMS and from the newer archive by about 5.8 mm RMS. The fourth rough-sweep check at `b886e978` still has a 1,385 mm difference between optimizer restarts and requires the same fifth sweep as the old archive. The newer archive's fourth-sweep restart difference is 0.00035 mm. The standalone `df23021e` run stopped during the fourth sweep with a bridge fetch failure, so the late probe comparison uses the archived and counterfactual runs.

The probe restores base force with a motor-mode command. The existing Rust checkpoint test also resumes a slipping worn chain bit-for-bit. The diagnostic signatures predate version-2 checkpointing and the servo redo makes no change to the force or size tune at `510dec98`.

## Physical check

B1 predicts a bearing-limited drop of τ/r while slipping and an inequality at rest. In the Rust three-sheave test, a 0.4 mm step after the wheels were already slipping gives drops of 0.38656–0.38660 N against a 0.19802 N band on `ed618ea9`. The current engine reports 0.19802 N on all three wheels. The old solve used the preceding step's ratio, so nearly doubling the tension nearly doubled the drop. The current solve refines that ratio using the current tensions. [B1 implementation map](../../../PHYSICS_implementation_map.md#bearings-and-line-guides)

The cogging change computes the exact swept mean even at tiny angle increments and bisects the fixed point if iteration stalls. In the Rust undriven light-rotor fixture, the previous solve raises energy from 0.5 µJ to 5.684 mJ in one step. The current engine passes the test for nonincreasing energy at every step. The fixture establishes the bug in the old cogging solve. It uses stronger cogging and lighter inertia than the HP5r spools.

A second test starts the actual HP5r scene near the archived D-sensor probe pose with identical motor commands across builds. At the second 2 ms step of the loading transition, the four signed D-wheel drops on the old engine are 0.2986–0.3209 N. At `b886e978` and at head they are all 0.3077 N, matching 0.002/0.0065 N. In the Rust jump fixture, material travels toward the tighter side across all three wheels. Summing the end-of-step drop times the transported length gives 119 µJ removed by the current solve and 228 µJ by the old one. The existing steady-travel HP5r benchmark also passes. The known held-effector one-substep case remains an expected failure. That case can exceed the static band when the solver hits its state-pass limit, so these checks bound the claim to the tested steps.

| First D loading step at the controlled pose | `ed618ea9` | `b886e978` | `0f233659` | Head, 16 state and ratio passes |
| --- | ---: | ---: | ---: | ---: |
| Commanded axis force step (N) | 10.212 | 10.212 | 10.212 | 10.212 |
| Realised spool step, scaled by the 2:1 reeving (N) | 9.049 | 9.238 | 9.196 | 9.219 |
| Realised sum of D platform strand tensions (N) | 7.211 | 7.293 | 7.275 | 7.274 |
| EA using commanded force in the probe equation (kN) | 26.355 | 26.221 | 26.287 | 26.251 |
| EA using realised platform force in that equation (kN) | 18.610 | 18.726 | 18.727 | 18.698 |

For each D cable, dividing the change in `sum(T * span_length)` by the change in active elongation gives 17.76–17.84 kN on head. The measured platform step has lost 1.02 N between command and spool and a further 1.92 N through the sheaves. A same-direction continuation gives 4.061 N commanded, 3.984 N at the spool and 3.564 N at the platform. This isolates a load-history and force-realisation error large enough to explain the observed EA bias. The small differences across engines under the same commands point to the live collection path as the amplifier.

Replaying the newer archive's exact command schedule through its first D probe reproduces the logged encoders with a maximum error of 2.3 × 10⁻¹³°. At the first loading step the platform receives 7.456 N of the commanded 10.212 N. Substituting that force in the probe equation at the true pose moves this one-step estimate from 25.17 to 18.38 kN. Replaying that same schedule on the older engine and on `b886e978` moves D by 2.155° on both, versus 2.049° on current head. The older two trajectories have a different starting pose from the archive and agree closely with each other at the probe.

## Probe and fit

The fifth rough sweep lowers the equal-strain force target for all refined measurements. Running the planner at true anchors on the old configurations gives 4.900 N per strand with four sweeps and 3.131 N after the fifth. The newer run accepts four rough sweeps and keeps the higher 4.900 N target. This changes the first D probe's base force from 13.63 N to 22.39 N. The safe cap of 31.45–32.61 N leaves two loading steps in the old run and one in the newer one. The `b886e978` live prefix keeps the 3.131 N target and has a first D cycle of 13.63 → 27.27 → 31.45 → 13.63 N, matching the old archive to two decimals. Eight of the old run's 12 primary cycles have continuation steps. Zero of the newer run's 14 primary cycles have one.

At true anchors, the first refined sweep estimates EA at 20.45 kN on the old archive, 20.46 kN at `b886e978`, 22.63 kN on the newer archive and 22.69 kN on head with the old B1 solve restored. On the final datasets these values are 20.44 kN (old) and 23.96 kN (new). Restricting the old probes to the first step yields 20.71 kN, and using only the eight continuations yields 19.44 kN.

The reported 0.404 apparent transient fraction comes from one of 20 primary loading steps in the old archive. The median over all 20 is zero. Live calibration uses the settled estimator, and switching to the transient estimator in replay changes EA by 4.5 N (old) and 0 N (new). The live fit uses the settled endpoints independently of that diagnostic.

The B1 band correction should stay. Autocal's probe assumes the change in commanded force reaches the platform and that the held lines share tension increments according to a uniform-span stiffness model. Worn sheaves can hold prior differences, reverse across the Coulomb band, or slip at its edge. Antiphase averaging addresses cogging and leaves that loading history intact. On the newer sweeps the matched-pair estimate at true anchors and true EA is 0.3073 N, close to the 0.3077 N injected. The earlier refit reported a −1.22 mm top-Z error at true EA. An independent refit here initialized at the true anchors with EA and Δ both fixed to truth gives −2.06 mm. Both results put the geometry outside the 1.15 mm target and make probe correction alone insufficient. [Earlier acceptance and true-EA refit](../session-2026-12-03-pr149-autocal-fixes/REPORT.md#acceptance-hp5r-seed-1---matched-pairs)

## Acceptance and proposed fix

| Archived seed-1 run | Top Z error (mm) | Worst anchor (mm) | Δ (N) | EA (N) | EA error |
| --- | ---: | ---: | ---: | ---: | ---: |
| `rvfix-worn-seed1`, engine `ed618ea9` | +0.496 | 0.698 | 0.3751 | 20,438 | +13.5% |
| `pr149fix-worn-seed1`, engine `dcb3dc8f` | −4.314 | 4.314 | 0.4102 | 23,976 | +33.2% |
| `pr149fix-clean-seed1`, engine `dcb3dc8f` | +0.486 | 0.486 | 0.0007 | 17,566 | −2.4% |

1. On a fixed recorded pose, log sensor and held-axis realised forces and encoder histories in simulation. Use this instrumentation to learn how much of the mismatch survives correction for motor force and each sheave's tension transfer. Keep simulator truth out of the production estimator.
2. Within the existing safety cap, collect a preload step and two resolved same-direction increments before unloading. Choose increments from the available force headroom instead of multiplying the base by 2 and 3. Reject or separately model reversed and unresolved transfers. Estimate EA from continued slip, fit force-realisation and bearing-loss terms, and carry the sensitivity of the held lines to those terms into the estimate.
3. Refit the same sweeps with that EA and with per-span bearing states or bounded tension offsets on recently reversed and held spans. Compare against the true-EA floor of −1.22 mm top Z and 1.59 mm worst anchor. Then rerun worn and clean acceptance with `|top Z| ≤ 1.15 mm`, including another pose or seed so the probe change cannot simply fit the original schedule.

## Reproduction and evidence

The bisection output is in local `output/experiments/pr149-worn-bisect/`. The native artifacts record hashes of their Rust sources in their `physics.node.json` sidecars. To reproduce a point without changing the collector, use `git archive REV scripts/build_native_physics.mjs src/wasm/cable_solver` to extract just the engine into a temporary directory, run its build script with `--no-pgo`, and set `HP_SIM5_NATIVE_ENGINE` to that addon's path. Run [the acceptance script](../session-2026-12-01-timeseries-compliance-sysid/run_experiment.py) with `--base-machine hangprinter_5_pulley_reduced --seed 1 --stiffness-scale 0.9 --bearing-friction 0.002 --autocal-arg=--matched-pairs`. Stop after `sweeps.json.force-tuning.json` is written.

Use `HP_SIM5_NATIVE_ENGINE=/path/to/physics.node node research/output/session-2026-12-03-pr149-worn-regression/probe.mjs /path/to/scene.usda` for the controlled physical probe. Compare the first two settled levels with `autocal.compliance._step_terms` at the sampled pose and true anchors. Platform force is the sum of joints 1 and 5 on each of the two lower D paths, using zero-based indices. The wound sensor displacement uses the nominal mm/degree and the same winding factor as the compliance estimator.

The worn archives have byte-identical scene inputs (SHA-256 `94c5bf7a183bbc6150cd90f30f671ca2884f5322c669f286ced17e4eb3493cc5`). They were recovered from sibling worktrees and copied to the maintainer's local checkout, `output/experiments/pr149-worn-archives/<run>.<file>` (git-ignored). They are not in durable shared storage: access needs that machine, and nothing has been pushed to `gdrive://hp-sim5-artifacts`. If the copies are lost, regenerate them with the recipe above and compare against these hashes.

| Run | File | Bytes | SHA-256 |
| --- | --- | --- | --- |
| `rvfix-worn-seed1` | `sweeps.json` | 1949925 | `b783dc9597092bffe277bab14686bc03f17d284e85a637c35a631af64a20b213` |
| `pr149fix-worn-seed1` | `sweeps.json` | 2048542 | `317cfd65dadc2e9ebe275b61c0112ea8caf840e5771bd08156936d168915ca0e` |
| `pr149fix-clean-seed1` | `sweeps.json` | 1958959 | `0745a59fdd562e77df3be0afedc363708c18ef4399ad038eae4e91bceadf9db2` |
| `pr149fix-worn-seed1` | `sweeps.headless/events.jsonl` | 183932433 | `c891d85096283ed80dbce938e6541ed72100cb5ddaa4921d61ec6229c1a06402` |
| `probe-b886e978` | `sweeps.equal_strain_1.json` | 633800 | `a3b240365f93591427c0dd616e633d9682d91e898d5caa89e074b5132bb3d779` |
| `probe-head-old-b1` | `sweeps.equal_strain_1.json` | 541209 | `fb7b7fc65772ebde2f5b1ec7fe0f5dd2caa62656939bc7cfb88540377bc9a400` |

Verification on the current tree passed `cargo test` (70 passed, one ignored), 38 compliance and sheave-friction pytest cases, 46 Jest settling and force-tuning cases, and three HP5r sheave benchmark cases (one existing TODO). The native and WASM builds succeeded. The rebuilt WASM is byte-identical to the checked-in artifact.
