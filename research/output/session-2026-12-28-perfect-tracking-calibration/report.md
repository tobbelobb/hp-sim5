# Why five first-print calibrations stopped with perfect tracking

**[Follow-up with the fix and Colab reruns](followup.md)** · Holding the encoder when torque mode ends brought the first-print result to five of seven.

The seven regression fixtures in [PR #311](https://github.com/tobbelobb/hp-sim5/pull/311) produced two accepted calibrations. Both printed within tolerance. Five stopped before a print was attempted. The separate 32/32 blind result measures variations on HP4 only.

**The five rejections need different responses.** One machine has a fitting cycle, two have localized measurement discrepancies, and two stress fixtures have large geometry errors. The eight-path budget tells us when collection stopped. It does not explain the underlying failures. Keep the validation limits in place.

## What changed

I matched the saved Colab runs from revisions `3f2ffd35` and `138235ef` by fixture. Each pair has identical authored and initially baked scene hashes, firmware configuration, native physics binary, 2 ms tick and one physics step per tick. The earlier finite-servo calibration accepted six cases, the later perfect-servo calibration accepted two. The RRF host binary also changed between revisions for the print survey. The optional survey and the earlier print feedforward experiment both run after calibration. I used the earlier data for comparison only.

In [the motor model](../../../src/wasm/cable_solver/src/engine/motor.rs#L276), perfect tracking prescribes rotor position and bypasses the finite torque drive response. Cable mechanics, shaft friction, cogging and load dynamics still operate in torque mode. Autocal switches between holding position and pulling at commanded force. The measured sweep intervals, force tuning and later path choices can therefore change even with small position errors. In the five failed recordings the largest absolute difference between a driving encoder mean and its setpoint was under 0.032 mm. This bounds the observed drive error at those samples, not the errors in other lines, force, tension or effector position.

[Joint validation](../../../autocal/design.py#L215) checks the worst predicted path error against 0.15 mm. The fitter [estimates the effect of omitting each whole path](../../../autocal/closure_fit.py#L180) using the linearized fit and then takes the median residual norm on that path. The path shift limit is 2 mm. These are calibration measurements, distinct from print tolerances. The anchor errors below are maximum absolute coordinate differences from simulated truth in the [print convention](../../../autocal/tools/imperfect_machine.py#L202). Truth enters only the evaluation.

### Does an unlucky starting estimate explain the difference?

I exchanged the two rough geometries on every matched pair, preserving each run’s own observations and history. On the four fixtures that reached joint fitting, the outcomes followed the recording in both directions. For example, HP5 predicted 0.494 mm with either starting geometry on the perfect-servo recording, and about 0.106 mm with either start on the earlier recording. For the HP3 stress fixture, restarting its rough solve from the earlier successful estimate reproduced the same 257 mm error. A new starting estimate alone is unlikely to fix these recordings. The test cannot undo any influence the original estimate had on the paths chosen during collection.

## Findings by fixture

### HP3

Attempt 4 failed to collect enough coupled measurements. The last converged fit used four rough and five profiled paths. Its worst prediction was 0.342 mm on rough path 3, its omission shift was 3.55 mm and its largest anchor coordinate error was 6.87 mm. Attempts 7 and 8 then hit the solver iteration limit.

The [hard outlier rule](../../../autocal/closure_fit.py#L150) drops individually large residuals but restores the whole path when at least half the points look bad. On profile 6 (attempt 7) the first four points of eight sit near that boundary. In the final iterations the number removed cycles through two, three and zero. The same points destabilize the final fit. Increasing the cap from 55 to 220 did not converge. Keeping continuous robust weights without the hard rejection converged on all seven profiles but still failed inliers, shift and prediction (0.249 mm). Freezing the rejection mask also failed. Stabilizing this rule alone would leave unreliable geometry.

### HP5

All six fit checks from three through eight profiles identified profile 1 as the worst path. The final 0.494 mm prediction was the only failed criterion. The first direction's four in-fit residuals were 0.86–1.14 mm. The reverse four were below 0.07 mm. Omitting only the first direction in a diagnostic refit brought the worst prediction to 0.111 mm. Omitting the reverse direction instead raised it to 1.052 mm.

Omitting the whole path passed at 0.107 mm, yet the maximum anchor coordinate error worsened from 1.01 to 1.43 mm. Reacquire both directions at this location before assuming that one is disposable.

### Slideprinter

Rough path 2 remained near 0.400 mm with three through eight profiles. Its first direction had residuals of 0.76–0.83 mm and its reverse direction stayed below 0.04 mm. Profile 7 also failed the path limit. Removing rough path 2 alone left 0.192 mm. Removing both brought the worst prediction to 0.047 mm, while the maximum anchor coordinate error increased from 0.33 to 0.55 mm. The model found plausible geometry, but two path measurements remain inconsistent. This planar fixture never reached a print. Bed probing plays no role.

The HP5 and Slideprinter discrepancies both occurred with winch 0 driving and winch 2 sensing. Other paths used that same pair successfully. In the archived perfect-tracking runs, the first direction’s median residual on those two paths was 1.013 and 0.787 mm respectively. Every other path with that pair on those two machines was below 0.06 mm in that direction. This narrows the next experiment to the same pair under different preceding moves, fixed lengths and force histories. It does not implicate the driver address itself.

### HP3 with hysteresis and stick-slip

Five of nine additional rough attempts produced too few coupled points. The seven usable rough paths reached full rank and both initial guesses converged. The [bootstrap checks](../../../autocal/rough_bootstrap.py#L219) still correctly stopped the run. Estimated uncertainty was 74.33 mm against 25 mm and robust residual scale was 0.921 mm against 0.5 mm. Even the lowest observed uncertainty was 58.14 mm. The final rough anchor error was 257 mm. The fit was already wrong by over 400 mm on the initial three paths. No joint fit was attempted.

### Reduced-pulley HP5 with hysteresis and stick-slip

The earlier finite-servo run also rejected this fixture. It missed only the geometry uncertainty requirement (1.54 mm against 1 mm) with 0.075 mm worst prediction. With perfect tracking the rough estimate passed its internal checks despite 47.40 mm of anchor error. Attempts 6 and 7 had no measured interval inside the planned force profile. The remaining six profiles produced 40% inliers, a 30.87 mm omission shift, 2.776 mm worst prediction, a physically implausible −0.318 extension multiplier and 51.39 mm of anchor error. All ten path predictions exceeded the limit. No single path removal rescued the fit. Investigate the initial geometry and force range before extending collection.

## Integration step experiment

On a fresh Colab CPU VM, I reused the original perfect-tracking source bundle, RRF binary and solver. I requested two physics updates per 2 ms firmware tick with perfect tracking, keeping the seed, budget, scenes and limits fixed. I included HP4 as a passing control and repeated Slideprinter at the original setting. These calibration-only runs do not change the original print score.

| Fixture | One step at 2 ms | Two steps at 1 ms each |
| --- | --- | --- |
| HP3 | Final two fits did not converge | Converged, then rejected with 0.346 mm prediction error and 3.83 mm shift |
| HP5 | Rejected at 0.494 mm | Accepted after three profiled paths at 0.081 mm |
| Slideprinter | Rejected at 0.400 mm | Rejected at 0.416 mm with the planar override described below |
| HP3 stress | Rough uncertainty 74.33 mm | Rejected at 47.05 mm after ten usable rough paths |
| Reduced-pulley HP5 stress | Rejected at 2.776 mm | Cable solver failed during rough collection |
| HP4 control | Accepted at 0.041 mm | Accepted at 0.024 mm |

Only HP5 among the five recovered. The finer-step HP5 estimate had 0.95 mm maximum anchor coordinate error. Standard HP3 still had 3.83 mm maximum coordinate error. No additional print was attempted. The HP4 control is the single regression fixture, separate from the 32 blind machines.

### A simulator error can look like a calibration rejection

On the last additional rough attempt at 836.046 simulated seconds, the finer-step reduced-pulley stress run stopped with `Failed to collect sweeps: Cable constraints did not converge`. Its last completed check estimated 41.04 mm uncertainty from ten rough paths. [The bootstrap exception handler](../../../autocal/autocal.py#L813) classifies a collector subprocess failure by the last readiness flag. [The print benchmark](../../../autocal/tools/first_print.py#L259) then treats `unreliable-rough-bootstrap` as a completed rejection. I recorded this run separately as a solver failure and retained the original manifest label in the summary. All five original stops were verified directly against their logs. None had this collector error.

Propagate the numerical failure separately, preserve the trace and leave that run eligible for investigation or retry. A collector process error should not automatically become a physical calibration rejection.

### What changed on HP5

HP5 changed during the initial force ramp, before the first rough fit. Autocal selected an edge force of 2.178 N instead of 3.049 N and later selected different measurement paths. The original profile 1 was never repeated under identical commands. This comparison tests sensitivity of the entire adaptive procedure. It cannot establish which integration step more accurately represents hardware.

### The Slideprinter setting did not take effect

[Simulation scheduling](../../../hp-sim-3d/app/simulationSystems.js#L19) requires both a rigid body and a cable path for multiple substeps. The planar Slideprinter has three paths and zero rigid bodies. Direct inspection of all seven baked worlds showed an effective count of one for Slideprinter and two for each Hangprinter when requesting two. The manifest [reports the resource value](../../../scripts/autocal_headless.mjs#L147), while [the batch loop](../../../scripts/autocal_headless.mjs#L186) uses the system’s effective count. Both the explicit repeat and the unmodified two-substep request reproduced the original Slideprinter encoder angles, read times and force commands exactly.

For a separate diagnostic I removed only the rigid-body requirement in an isolated copy on Colab. The resulting collection time and angles changed. Rough path 2 was again worst, with a 0.416 mm prediction. Its first-direction residuals reached 0.665–0.710 mm while its reverse residuals stayed below 0.09 mm. Three of the eight profiled attempts were unmeasurable. There was no change to the repository’s simulation behavior. Record both requested and effective substeps before using the manifest for convergence comparisons.

## Interpretation and follow-up

1. On HP5 and Slideprinter, repeat the suspect paths in both orders with matched approach history. Keep replacement observations separate. Test whether the discrepancy follows a position, the direction or the preceding load change.
2. On HP3, keep the half-path safeguard when testing a stable outlier rule. Use the two nonconvergent recordings as regression cases and require independent validation after convergence.
3. On the stress fixtures, compare measured pullout ranges and actual holds against profile support from the very first rough paths. Separate hysteresis from friction in controlled scenes. The [older HP3 study](../session-2026-12-11-hp3-stress-regression/report.md) used a different solver and stopping rule. Its oscillation result does not establish a cause here. [Prior load history experiments](../session-2026-12-13-joint-history/report.md) also found that improving a closure score can worsen actual geometry.

The offline omissions retained the original winding history, geometry seed and remaining observations. They isolate influence within an existing recording. They cannot forecast a fresh adaptive collection or justify removing measurements after inspecting the outcome. The ideal-run comparison does not isolate a particular driver, contact law or friction mechanism. None of these tests validates hardware.

## Evidence and reproduction

[Summary by fixture and run](summary-metrics.json) · [Run identities and settings](provenance.json). Restore the selected raw evidence using the [research backup instructions](../../README.md#keep-the-evidence). The paired datasets contain the ordinary observation files, logs, manifests and scene reference coordinates. The additional runs are calibration-only. No solver settings or thresholds were changed in production.

From the repository root at revision `976891a6` after restoring the evidence, run the following. The two diagnostic solver variants in `damping.py` are confined to the replay process.

```sh
study=research/output/session-2026-12-28-perfect-tracking-calibration
export OUT="$PWD/$study/evidence"
export OLD="$OUT/OLD" NEW="$OUT/NEW" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for tool in inspect_fit deeper damping cross_seed summarize
do
  PYTHONPATH="$PWD" .venv/bin/python "$OUT/$tool.py"
done
```

Run `node "$OUT/effective.mjs" "$NEW"` on the restored baked scenes to verify the scheduler’s substep count. Use the native solver build corresponding to the recorded hash. The isolated `planar.py` records the hash of the altered scheduler in its result. The archived `diagnose.py` uses the original portable Colab checkout at `138235ef`, its RRF host and native solver. It calls the benchmark fixture preparation and headless collector with perfect tracking. The original CLI budget and 1 mm precision are unchanged. The two stress fixtures use seed 1. Other regression cases are fixed machines. Use a fresh Colab working directory for a new run.
