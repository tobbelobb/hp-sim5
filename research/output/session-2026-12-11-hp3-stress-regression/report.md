# HP3 stress calibration after the unified cable solver

The first four refined measurement sweeps changed enough to reset autocal's stopping counter after the fifth sweep. After the sixth sweep, the unified solver's calibration was already 0.34 mm closer to the simulated anchor positions than the old solver's. It kept collecting, and the final fit was 2.55 mm farther from the truth. Swapping the first new sweep between revisions reproduced the stopping difference from the four-sweep dataset alone.

The dashboard now shows six cases in calibration speed and accuracy. The four speed plots include sweep count and retain missing readings for cases that never reached the 2 mm target. The aggregate COPacabana plots also retain revisions when a constituent run was recorded but the first run in the group was missing.

## Original CI comparison

```bash
artifact_root=/tmp/hp196-ci
for entry in 2f337256:48608087524 a6d10e83:48659499172; do
  gh run download "${entry#*:}" -R tobbelobb/hp-sim5 \
    -p 'benchmark-hangprinter_3*' -p 'benchmark-hangprinter_5_pulley_reduced_hyst_stickslip*' \
    -D "$artifact_root/${entry%:*}"
done
gh run download 48661163578 -R tobbelobb/hp-sim5 \
  -p 'benchmark-hangprinter_3_hyst_stickslip*' -D "$artifact_root/d60e4cdb"
.venv/bin/python research/output/session-2026-12-11-hp3-stress-regression/evidence/compare_ci.py "$artifact_root"
```

[Before #196 CI](https://github.com/tobbelobb/hp-sim5/actions/runs/48608087524), [after #196 CI](https://github.com/tobbelobb/hp-sim5/actions/runs/48659499172) and [repeat CI](https://github.com/tobbelobb/hp-sim5/actions/runs/48661163578).

| Case | Git revision | Max anchor error (mm) | Split-fit precision (mm) | Sweeps | Simulated time (s) | Wall time (s) | Stop |
|---|---|---:|---:|---:|---:|---:|---|
| HP3 stress | `2f337256` | 3.188 | 0.391 | 6 | 2985.264 | 422.5 | stable-estimate |
| HP3 stress | `a6d10e83` | 5.738 | 1.095 | 16 | 5721.258 | 723.7 | stable-estimate |
| HP3 stress | `d60e4cdb` | 5.738 | 1.095 | 16 | 5721.258 | 948.3 | stable-estimate |
| HP3 | `2f337256` | 0.390 | 1.005 | 6 | 2992.170 | 439.5 | stable-estimate |
| HP3 | `a6d10e83` | 0.390 | 1.042 | 6 | 2985.010 | 191.3 | stable-estimate |
| HP5r stress | `2f337256` | 3.610 | 1.607 | 5 | 2382.392 | 2096.2 | good-fit |
| HP5r stress | `a6d10e83` | 3.360 | 1.794 | 5 | 2480.478 | 341.8 | good-fit |

The HP3 stress manifests match on the authored and baked scenes, firmware config and sampling settings, including a 2 ms step and one substep. The published rows match on benchmark settings, scorer hash, dependency versions and execution fingerprint. The three RRF binaries have different hashes despite no RRF source changes in #196. The two later native solver binaries have identical hashes. Their fitted trajectory and final metrics match while their wall times differ. CI saved acquisition logs and point snapshots. Consecutive motor states within a physics step are unavailable.

The first logged motion differs in the sensor force tuning ramp at 0.5669 N. The old run moved 1.48° and the new moved 1.77°. Both stalled there, picked the same force levels, and selected a nearly identical sweep extent, 477.040 versus 477.032 mm. At the first rough point the commanded drive target was identical at −721.912 mm. Both read −721.917 mm on the drive, but the sensor read 543.187 versus 543.234 mm. These differences precede any anchor fit. Both runs passed the same rough-bootstrap checks after the fourth sweep and used the same four sweep configurations to collect 80 points for the first active fit.

| Retained sweeps | Old range RMS (mm) | New range RMS (mm) | Old maximum fit change (mm) | New maximum fit change (mm) | Old stable streak | New stable streak | New ripple term |
|---|---:|---:|---:|---:|---:|---:|---|
| 4 | 0.0290 | 0.0108 |  |  | 0 | 0 | 50 cycles/turn |
| 5 | 0.0289 | 0.0306 | 0.3655 | 2.0955 | 1 | 0 | Absent |
| 6 | 0.0329 | 0.0319 | 0.5512 | 0.7567 | 2 | 1 | Absent |
| 7 |  | 0.0418 |  | 1.8741 |  | 0 | Absent |
| 16 |  | 0.0739 |  | 0.2913 |  | 2 | Absent |

The first geometry divergence is in the fit of those 80 refined-bootstrap points. The old fit uses a shared stretch correction and the new fit adds a 50-cycle motor ripple. Anchor B's fitted x differs by 2.51 mm. The first active sweeps use the same held and moving axes, targets within 0.016 mm and 18 points each. One of the new run's four compliance probes aborts when held anchor D drifts by 0.07 mm. The fifth-sweep fit then drops the ripple and moves B x by 2.096 mm. The old fit's shared stretch model moves at most 0.366 mm. With its first two changes under 1 mm it stops at six sweeps. The new run goes through 10 additional sweeps. At six sweeps, the new fit is more accurate than the old fit (2.850 versus 3.192 mm maximum coordinate error before firmware rounding). It improves to 2.054 mm at eight sweeps, then worsens to 5.738 mm at 16 as the D height error grows. The extra sweeps account for the entire increase in final error. Section fits were compared in the benchmark convention frame against the scene generated from each historical Git blob, and the regenerated scenes matched the CI manifest hashes. Range RMS grows as the model excludes a periodic effect known to exist. The RMS trend establishes a growing mismatch to the collected ranges. More evidence is required to attribute the later anchor drift to a specific unmodeled force or cable effect.

The HP3 stress force snapshots provide an independent motor-phase check. At each torque-mode point, multiply the sum of proximal strand tensions by the scene's 0.030 m drum radius and add the signed electromagnetic drive torque. Fit the resulting shaft torque balance against an intercept and a sine/cosine pair at 50 cycles per turn. The old solver's 80 refined-bootstrap points give A/B/C amplitudes of 11.54, 9.31 and 9.64 mN·m and R² of 0.888, 0.741 and 0.756. The unified solver gives 10.74, 10.40 and 9.67 mN·m and R² of 0.869, 0.866 and 0.841. The approximately 10 mN·m term remains visible across the unified solver's 310 fitted points even though the range fit stops selecting it. These are diagnostic associations from sampled force and encoder outputs, which are taken at nearby simulation times. Bearing losses and angular inertia also enter this balance. The result supports a real 50-cycle torque disturbance on both revisions. Full-trajectory physical accuracy needs independent evidence.

Ordinary HP3 first selected the ripple at six sweeps on both revisions. The resulting anchor steps stayed below 0.5 mm. Neither HP5r stress run selected the ripple. Both had extra-sensor coverage sufficient to use the good-fit criterion and met it at four and five sweeps. The fifth-sweep movements were 1.981 and 1.231 mm, both above the normal 1 mm stability threshold but within the separate HP5 good-fit step bound. The extra measurements and the separate acceptance rule let HP5r finish in five sweeps on both revisions.

## What carried the stopping divergence

We refitted the original firmware and encoder data with the same current fitter. It reproduced the logged anchors through six sweeps within 0.00002 mm. In the crossed fits, we retained each run's own winding history for its points and compliance measurements.

| Source of first four sweeps | Old fifth sweep, largest change (mm) | New fifth sweep, largest change (mm) |
|---|---:|---:|
| Before #196 | 0.3655 | 0.5009 |
| After #196 | 2.3224 | 2.0955 |

The 1 mm limit makes the four-sweep data decisive in both crossed replays. Exchanging just the third or fourth bootstrap sweep into the older data is enough to miss the first stability step. The held targets agree within 0.009 mm, but three sub-sweeps locate the pullout endpoint about 3.76 mm farther along the driven line. The idle sensor advances about 28° farther before stalling with the same pullout command. That is close to four motor cogging periods. The acquired intervals are therefore different before the estimator sees its first data. The archives preserve the encoder and force readings around these endpoints, with no consecutive physics steps there to identify which torques led to the different stopping positions.

Forcing or disabling the cogging harmonic, freezing the probe stiffness, supplying the actual elastic rope stiffness, and using last-sample simulator loads all leave the first active fit outside the stability limit. Raw encoder samples give the same stopping outcome as the window mean. The actual motor ripple is present on both solvers. The held-out geometry and range fit stops finding it predictive as it sees new paths. [Crossed replays and ablations](evidence/prefix_replay.md)

## Why the first physics fix failed

The unified solver changes how simultaneous cables move the body and shaft in each step. It removes intermediate corrections that could cause false motor slip and substantially reduces the work per step. The published energy and motor-limit tests give independent reasons to retain it. [Verification of #196](../session-2026-12-10-unified-cable-solver/report.md)

Both revisions can apply so much dry friction at a shaft's previous speed that it reverses and speeds up. In a matched constant-torque hold, the HP3 shaft oscillation fell from 0.665° to 0.438° after #196. The HP5r maximum increased from 0.126° to 0.577° even though it still stopped at five sweeps. These opposite movements rule out the magnitude of the first-hold oscillation as the sole explanation for the extra HP3 sweeps. The 2 ms solver with end-speed drag and the original solver at about 2 µs both reduced the HP3 first-hold oscillation below 0.001°. With end-speed drag on both revisions, their maximum mean shaft-angle difference was 0.0000092° in this hold. [Matched torque replay and passive-rotor test](evidence/torque-hold.md)

The prototype changes only when the simulator evaluates the existing friction law. At the old 2 ms step it removes the artificial motion, changing when the winches start to move in the calibration force ramp. On HP3 stress, the detected starting force went from 0.567 to 1.556 N. The full run then retained nine sweeps, rejected two more for insufficient coupled motion and failed when restoring an 8.03 N compliance probe left a held drum 2.604° from its target. The limit was 1.5°. This is a genuine passive-drag correction on the isolated rotor and a failed calibration fix. The patch is included as experiment evidence.

## Full calibration controls on one host

All eight runs used the same RRF executable, Node 24.14.1 and Python 3.12.3. The four HP3 stress runs share the same baked scene hash. The two checkouts differ in comments in the authored scene. The native controls used production profile-guided builds and the prototypes used plain release builds. The runs used separate logical CPUs on the same host and sometimes overlapped. Reported wall time is elapsed computer time for each run. These full-run times include the fitter and reflect the different amount of calibration work. For a fixed 23,056-step command replay, the medians on one CPU were 4.458 s before #196, 1.267 s with the unified solver and 1.307 s with the drag prototype. These are replay timings under concurrent local load.

Accuracy is the largest absolute anchor-coordinate error after applying calibration. Precision is the largest coordinate disagreement between fits of alternating sample points. Failed runs show elapsed time and retained sweeps up to failure.

| Local case | Solver and drag update | Accuracy (mm) | Precision (mm) | Sweeps | Simulated time (s) | Wall time (s) | Stop |
|---|---|---:|---:|---:|---:|---:|---|
| HP3 stress | `2f337256`, explicit | 3.428 | 0.252 | 6 | 2990.784 | 288.8 | stable-estimate |
| HP3 stress | `2f337256`, end-speed prototype | — | — | 9 | 4235.868 | 398.6 | collection failed |
| HP3 stress | `d47d3d08`, explicit | 5.958 | 1.100 | 16 | 5725.598 | 806.3 | stable-estimate |
| HP3 stress | `d47d3d08`, end-speed prototype | — | — | 9 | 4135.238 | 234.0 | collection failed |
| HP3 | `d47d3d08`, explicit | 0.390 | 1.041 | 6 | 2985.510 | 174.8 | stable-estimate |
| HP3 | `d47d3d08`, end-speed prototype | 0.730 | 0.605 | 9 | 3517.952 | 322.2 | stable-estimate |
| HP5r stress | `d47d3d08`, explicit | 2.871 | 0.705 | 6 | 2717.600 | 425.4 | good-fit |
| HP5r stress | `d47d3d08`, end-speed prototype | 7.564 | 1.227 | 11 | 3056.970 | 624.5 | good-fit |

The pre-merge solver also loses its six-sweep result when the drag stops adding energy. At the same detected starting force of 1.556 N, it retains nine sweeps and fails restoring an 8.18 N compliance probe when held shaft D drifts 2.625°. This demonstrates that the old six-sweep result is sensitive to the erroneous drag update. The full runs differ somewhat from CI despite reproducing the 6-to-16 HP3 stress jump. In particular, HP5r takes one additional sweep on the unmodified unified solver in the local environment. The reason for those CI-to-local differences remains unverified.

[Gap A21](../../../PHYSICS_implementation_map.md#a21) tracks the numerical drag defect demonstrated by the isolated rotor test. [Gap A22](../../../PHYSICS_implementation_map.md#a22) tracks the bootstrap pullout divergence and the later deterioration in anchor accuracy. The crossed datasets identify which acquisition changes drove the first missed stop. Matched traces at physics-step resolution are still needed to explain the pullout endpoints and the later bias. The role of the drag defect in either outcome remains unresolved. The failed full calibrations are the basis for rejecting the end-speed prototype as a release change. [Open acquisition milestone](../../../physics/work_packages/M8-X3.md#hp3-stress-calibration)

The dashboard was rendered from both published history branches and checked at 1,260 px and 390 px with Chrome. All four speed charts displayed both stress cases, the legend toggle worked by pointer and keyboard, and HP3 stress showed 6 and 16 sweeps at the archived revisions. Verification covered 125 Python tests across dashboard generation, history, HP5r fit, stretch and compliance, 97 passing Rust tests with one profiling case ignored, and 37 native, Wasm and replay checks in Node. The end-speed prototype passed 21 targeted Rust motor tests.

## Rerun the isolated and full comparisons

For the rotor and matched-command hold, build the revision-specific addons and generate the benchmark scenes using [the hold instructions](evidence/torque-hold.md). For the full calibration, use the historical comparison driver and the same prebuilt RRF firmware across addons. The driver starts the normal headless firmware procedure with the benchmark's patience and physics step budget, verifies that calibration applied its parameters, and calls the same scorer as CI.

```bash
.venv/bin/python scripts/build_test_artifacts.py rrf native
mkdir -p output
git show a6d10e83:scripts/compare_autocal_solvers.py > output/hp3-regression-compare.py
.venv/bin/python output/hp3-regression-compare.py \
  --out output/hp3-regression-compare --parallel 3 \
  --baseline src/wasm/cable_solver/target/native/physics.node \
  --candidate "$HOLD_DIR/after-implicit.node" \
  --machines hangprinter_3_hyst_stickslip hangprinter_3 hangprinter_5_pulley_reduced_hyst_stickslip
```

For the older full-auto procedure, use a detached worktree at `2f337256`. Put the same driver under that worktree's `output` directory. Resolve its `.venv`, `node_modules` and `RRF/build/rrf_simulator` to the same installed dependencies and RRF executable. Run the same command with only `hangprinter_3_hyst_stickslip` and the `before.node` and `before-implicit.node` addons. The old procedure sets the catalogued 20 cable iterations. The experiment exits nonzero when a failure prevents applying calibration and retains the logs and partial data.

To render the dashboard from both published history branches, run `scripts/physics_publish.sh preview output/dashboard-preview` and open `output/dashboard-preview/dashboard.html`. The renderer tests run with `.venv/bin/python -m pytest -q tests/python/test_physics_dashboard.py`.
