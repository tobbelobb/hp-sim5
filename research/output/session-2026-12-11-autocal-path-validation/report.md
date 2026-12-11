# Checking refined anchor estimates on unused bootstrap measurements

On held-out HP4 seed 107, the new policy finished in ten sweeps at 1.49 mm maximum coordinate error. The matched control used fifteen sweeps and finished at 5.56 mm. On held-out HP3 seed 103 the corresponding errors were 4.21 and 5.73 mm. These simulations include both the acquisition choices and the parameters actually read back from firmware.

The calibration can check its answer against observations it already paid to collect. It measures the rough bootstrap paths under constant force, checks observability, then remeasures them with computed force profiles. Only the profiled data train the refined fit. The rough paths share an encoder origin with the training data and have different loads. They supply a check on whether adding a trajectory improved the geometry's ability to explain another set of measurements.

## What changed

- Each admitted point fit predicts the already recorded rough paths using its anchors, home offsets, accepted flex parameters, encoder readings and command history. Only the effector position at each point is solved again. The score for a path is its median range inconsistency in mm, normalized for the number of spare measured ranges. Each path gets equal weight. This tests geometry under the recorded load model. Phase-dependent nuisance terms from fitting the refined observations are excluded from this check.
- Two successive acquisitions must predict those paths worse than an earlier trusted active fit. The paired mean increase must exceed both one standard error across paths and the existing 0.02 mm range-error floor. These are engineering thresholds. Four correlated paths cannot establish a confidence interval for anchor accuracy. Among earlier fits with comparable predictions, the smallest sweep jackknife wins, with ties going to the newest. The entire fit and its firmware commands stay together. When an accepted redundant range is present on at least half the refined points, the existing redundant-range policy decides when to stop. Those points carry a separate check on the pose under the actual refinement loads.
- On four-line machines using a single force profile, information gain orders candidates within two groups. Held pairs already two or more sweeps ahead of the least observed candidate pair get second priority. Force-profile feasibility and workspace checks still apply to every candidate. A different held pair changes which winches move and which see torque control.
- The planner runs after fit selection, only for the next physical acquisition or an explicitly requested configuration. Both the fit and the planner retain their separate entry points. Rough-data and refined-prefix fingerprints bind new recordings across replay. The existing verified parameter readback and save path handles final application.
- All normal winding calculations exclude force streams marked as simulator state. Typed hardware readings, firmware estimates and command proxies retain their station and priority. The stored simulator snapshots remain available for explicit instrumented analysis.

## Recorded paths

Both policies received identical fits of successive prefixes from the HP3 CI archives. The PR includes compressed copies of the measured inputs and fit settings that can be replayed without CI access. The first prefix was the profiled bootstrap. Every later prefix got a fresh cold fit with the archived fit options. Live calibration also tries warm fits. Ground truth entered the scorer after fitting. Error is the maximum absolute anchor-coordinate error in the canonical machine frame.

| Recording or injected fault | Previous policy, collected / applied sweeps | New policy, collected / applied sweeps | Previous error (mm) | New error (mm) |
| --- | ---: | ---: | ---: | ---: |
| Older HP3 stress recording | 6 / 6 | 6 / 6 | 3.00 | 3.00 |
| Post-merge HP3 stress recording | 12 / 12 | 10 / 6 | 3.03 | 2.72 |
| Same recording, +1.5 mm after two active sweeps | 14 / 7 | 8 / 6 | 15.75 | 2.72 |
| Same recording, −1 mm after three active sweeps | 12 / 12 | 12 / 12 | 6.86 | 6.86 |

The perturbation shifts the torque-controlled line's measured range for every subsequent point, including both sweep orientations. The winding trace and the force commands retain their recorded values. This models a persistent range-channel discrepancy at the estimator input. It does not simulate a physical encoder slipping and all the resulting changes to collection. The positive-offset case influenced the distinction between evidence of degradation and eligibility for application. The delayed negative offset was held out. Its predictions failed to trigger the check. The natural recording's lowest-error prefix was at seven sweeps (1.70 mm), which neither policy selected. [Prefix results](evidence/replay_results.json) · [Input hashes](evidence/recording_inputs.json)

## Closed-loop calibration

Both arms ran the complete headless controller, local RRF and the native physics solver from a fresh machine state for each case. The control is the #200 merge with only the simulator-force exclusion. This comparison measures the strategy on equal information. Published #200 results used different winding inputs. The published post-merge stress trajectory ended at 5.738 mm after 16 sweeps. Changing the winding inputs alone can change the trajectory and the final answer. [Original investigation](../session-2026-12-11-hp3-stress-regression/report.md)

Each pair used the same scene, firmware and solver binary. The four-line runs have no redundant range channels and follow the same decision rule before and after the HP5 coverage change. The firmware started with its catalog settings even when the scene's anchors and stiffness had changed. The calibration used the normal firmware and encoder interfaces. After termination the evaluator compared M669 readback with scene truth. Physical time is simulated elapsed time including tuning, bootstrap and acquisition. Sweep counts are retained refined and active groups and exclude the separate rough pass. [Paired measurements](evidence/closed_loop_results.json)

| Machine and condition | Error (mm), control → new | Physical time (s), control → new | Sweeps, control → new | New stop |
| --- | ---: | ---: | ---: | --- |
| HP3 nominal | 0.28 → 0.28 | 2985 → 2985 | 6 → 6 | stable-estimate |
| HP3 published stress | 3.06 → 2.68 | 4704 → 3372 | 12 → 7 | stable-estimate |
| HP5r published stress | 2.19 → 2.19 | 2480 → 2480 | 5 → 5 | good-fit |
| HP3 seed 17 | 0.70 → 0.67 | 4164 → 3664 | 10 → 8 | stable-estimate |
| HP4 seed 29 | 2.39 → 1.64 | 4183 → 3624 | 10 → 8 | bootstrap-validation |
| HP5r seed 53 | 0.88 → 0.88 | 2715 → 2715 | 5 → 5 | good-fit |
| HP3 seed 103 | 5.73 → 4.21 | 4616 → 3910 | 13 → 9 | bootstrap-validation |
| HP4 seed 107 | 5.56 → 1.49 | 5317 → 4243 | 15 → 10 | bootstrap-validation |
| HP5r seed 109 | 1.69 → 1.69 | 3631 → 3631 | 9 → 9 | stable-estimate |
| HP5r seed 127 | 0.49 → 0.49 | 2252 → 2252 | 5 → 5 | good-fit |

All ten calibrations in each arm completed and saved verified firmware parameters. Five cases improved in both accuracy and physical time, and five matched the control. Across the ten cases, median maximum coordinate error fell from 1.94 to 1.57 mm and the worst case from 5.73 to 4.21 mm. Total simulated physical time fell from 37,046 to 32,874 s (11.3%). There were no failed applications in either arm from which to estimate a reduction in failure rate.

The published stress cases use fourfold shaft friction, 35% hysteresis and 90 s recovery, with the original benchmark's seeded geometry and 0.9 stiffness multiplier. The first variations used independent HP3/HP4/HP5r seeds 17/29/53, 2.5× friction and 22% hysteresis. A second held-out set used seeds 103/107/109, 3× friction, 1.4× cogging and 28% hysteresis after freezing the decision rule. The first policy also rolled back on HP5r seed 109 despite the extra range on 79% of refined points. This saved one sweep but worsened error from 1.69 to 2.63 mm. That negative result prompted reuse of the existing 50% redundant-range coverage threshold. The final HP5r runs include a fresh confirmation seed, 127, with 1.65× friction, 1.25× cogging, 15% hysteresis and 0.001 N·m bearing friction. Each variation drew stiffness and anchor displacements independently of the firmware. [Scenario definitions](evidence/closed_loop.py)

Replaying the bound HP5r seed-53 recording through the offline CLI reconstructed the same five-sweep stop and byte-identical M669 command.

## Full PR against the default calibration

We ran fresh closed-loop calibrations on unmodified main (`94e1c9fb`) and on the rebased PR (`3b9b996d`). Both started from the catalog firmware and used identical native solver, firmware, initial baked scene and firmware configuration hashes per case. The middle column in each group gives the earlier matched control, which restricts the old strategy to hardware-visible winding inputs. The first and last values measure the complete default-behavior change. [Firmware readbacks and paired measurements](evidence/default_comparison.json)

| Case | Max error (mm), main / matched / PR | Retained sweeps, main / matched / PR | Simulated physical time (s), main / matched / PR |
| --- | ---: | ---: | ---: |
| HP3 nominal | 0.39 / 0.28 / 0.28 | 6 / 6 / 6 | 2986 / 2985 / 2985 |
| HP3 published stress | 5.96 / 3.06 / 2.68 | 16 / 12 / 7 | 5726 / 4704 / 3372 |
| HP5r published stress | 2.87 / 2.19 / 2.19 | 6 / 5 / 5 | 2718 / 2480 / 2480 |

On HP3 stress, restricting the winding inputs took error from 5.96 to 3.06 mm and sweeps from 16 to 12. The acquisition and stopping changes brought these to 2.68 mm and seven sweeps. On nominal HP3 and stressed HP5r, the matched control reproduced the full PR’s final error, sweep count and physical time.

All six fresh runs completed and persisted verified firmware parameters. Each standard case ran once per arm. These results measure the combined changes on the specified trajectories. The ten-case matched experiment above isolates the strategy on equal inputs.

## Computational cost

Two offline iterations on the same recorded profiled bootstrap produced the identical M669 command across three fresh processes per arm. The control ranked candidate trajectories three times per replay, with median planning and total CPU times of 5.68 s and 17.11 s. The new path skipped all three searches and used 11.35 s total at the median (34% less). Process CPU time includes fitting and jackknife work. Concurrent simulation wall times depend on host load. [Measurements](evidence/planning_cost.json)

## Numerical scoring failures

A physical-residual regression uses three known poses with exact, unloaded line ranges. A 2 mm discrepancy on one path changes only that path's score. Separate tests induce stretch arithmetic failure, a singular pose solve and an invalid recorded force. Only the invalid recording raises an error to the caller. In an offline full-auto replay of HP4 seed 29, injecting a singular solve into every rough-path evaluation left four iterations unscored. The ordinary policy selected iteration four, returned success and emitted its M669 summary. [Regression tests](../../../autocal/tests/test_bootstrap_validation.py)

## Scope and limitations

The dry-friction update in #200 can reverse a shaft and add energy near rest. Here it supplies a repeatable artificial disturbance that changes acquisition paths. The simulator still uses that update. Its amplitude and frequency do not establish properties of real mechanical friction.

These comparisons cover simulated machines and a small set of deterministic trajectories. Shared error in the refined and rough measurements can remain invisible, as the delayed offset illustrates. The validation paths share hardware, encoder origin and trajectories with training. The rough anchor estimate also determines the force profiles used during refinement. The policy requires a checked rough pass, an eligible point fit and an earlier active fit with usable jackknife uncertainty. Older unpaired recordings use the existing history policy. All runs began with the normal startup sequence. Off-origin starts and hardware failure rates, absolute force calibration and physical safety margins need separate evidence. [Reproduction](reproduce.md)
