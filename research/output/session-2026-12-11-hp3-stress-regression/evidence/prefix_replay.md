# Refit the same HP3 measurements

For historical reproduction, use the fitter and runner at `12f6364b`. Subsequent calibration versions exclude the simulator force streams that the historical winding replay used. [Hardware-visible input comparison](../../session-2026-12-11-autocal-path-validation/report.md)


The fitter at `d47d3d08` reproduces the selected pre-merge and post-merge anchors through sweep six within 0.00002 mm. Fitting each archived prefix takes seconds and needs no simulator. The precision reported in the published history comes from separate split fits. The maximum absolute coordinate shift in this table is the stopping policy's input.

| Four bootstrap sweeps | First active sweep | Largest coordinate shift, mm | Range RMS after five sweeps, mm |
|---|---|---:|---:|
| Before #196 | Before #196 | 0.3655 | 0.02894 |
| Before #196 | After #196 | 0.5009 | 0.02883 |
| After #196 | Before #196 | 2.3224 | 0.03025 |
| After #196 | After #196 | 2.0955 | 0.03056 |

Both crossovers replay each motor's winding history from its own original run, for sweep points and compliance measurements. The firmware geometry, flex parameters, encoder gearing and force tuning match. The older bootstrap stays within the 1 mm limit with either first active sweep. The newer bootstrap exceeds it with either one. With ripple disabled the newer bootstrap still exceeds it by moving an anchor coordinate 1.6012 mm with the older fifth sweep and 1.7195 mm with the newer one. The sixth fit moves 0.5512 mm in the old run and 0.7567 mm in the new run. Only the old run has two small changes in a row.

The final accuracy difference has yet to appear at this point. Scoring the unrounded anchors after four, five and six sweeps gives 3.3775, 3.7430 and 3.1918 mm in the old run and 3.3905, 3.4205 and 2.8498 mm in the new run. The new run's worst coordinate error rises to 5.738 mm by the time it stops at sweep 16.

Replacing a single bootstrap sweep separates the samples by their effect on the first stop decision. Each row keeps the destination run's original fifth sweep.

| Bootstrap sweep exchanged | Largest 4→5 shift after inserting new sweep into old bootstrap, mm | Largest 4→5 shift after inserting old sweep into new bootstrap, mm |
|---|---:|---:|
| 1 | 0.2937 | 1.6393 |
| 2 | 0.3399 | 2.1776 |
| 3 | 1.4502 | 1.9801 |
| 4 | 1.6713 | 1.0532 |

Either of the last two post-merge bootstrap sweeps is enough to miss the first stability step in the old trajectory. The newer bootstrap still misses its first stability step after any single replacement. These two sweeps share the old fixed targets to within 0.009 mm, but the measured upper travel endpoint increases by 4.27 and 9.34 mm. Their force schedules therefore sample different workspace points before the first active sweep.

The bootstrap's pullout stage finds the loaded travel endpoint before intersecting it with the force profile and laying out measurement points. The active motor pulled at 3.049 N and the idle motor at 0.028 N in all four comparisons. Both revisions retained all 20 points in each sweep and recorded no slip recovery.

| Bootstrap sub-sweep | Old → new pulled endpoint after switching to position hold, mm | Old → new idle line payout during pullout, mm | Old → new duration to the retained pullout capture, s |
|---|---:|---:|---:|
| Third, drive A and sense B | −746.421 → −746.421 | 675.615 → 675.647 | 45.0 → 45.5 |
| Third, drive B and sense A | −776.581 → −780.351 | 701.947 → 717.027 | 44.5 → 48.0 |
| Fourth, drive A and sense C | −335.512 → −339.271 | 573.828 → 588.698 | 36.0 → 37.5 |
| Fourth, drive C and sense A | −369.441 → −373.200 | 603.887 → 618.993 | 35.0 → 36.0 |

In the three changed sub-sweeps the driven shaft turns about another 6.4° and the idle shaft about 28.4–28.8° by the time the collector reads the endpoint. The idle rotation spans about four of the motor's 7.2° cogging periods. The shorter fixed-preparation endpoints agree within 0.016 mm on the same sub-sweeps. This locates the measurement-grid change before force profile clipping, spool-reserve tests and the compliance probes at the end of the sub-sweep. The trace coalesces nearly identical encoder reads. The saved reads leave the exact quiet-window decision and the torque or cable state that selected the landing angle unresolved. The saved points are tens of millimetres apart. One motor cogging cycle is about 3.77 mm of payout. Use `compare_ci.py` to print the original force and angle trace summary.

## Competing explanations on the post-merge data

| Offline fitter change | Largest 4→5 shift, mm | Why this was tested |
|---|---:|---|
| Default | 2.0955 | Reproduces the missed stability step |
| Suppress the ripple correction | 1.7195 | Isolate the ripple model switch |
| Supply the physical harmonic of 50 cycles per turn when detection rejects it | 1.8354 | Test consistent frequency selection with the existing fit safeguards |
| Hold the four-sweep effective stiffness of 14,651 N | 2.1066 | Remove stiffness changes due to newly collected probes |
| Hold effective stiffness and suppress ripple | 1.7320 | Combine both previous interventions |
| Supply the scene's elastic rope stiffness of 18,000 N as the span estimate | 2.0986 | Separate the spread of estimated stiffness values from the shift |
| Use the simulated sensor's summed carrying-leg forces at the last encoder read | 1.6114 | Remove the requested torque-to-tension approximation for that motor |
| Use simulated proximal and distal loads for all axes at the last encoder read | 1.8018 | Remove the equilibrium load estimate and allow separate guy and span loads |
| Use the raw settled encoder readings | 1.9496 | Check if averaging the readings creates the difference |

The two observed-load fits use simulator diagnostics for load inputs, keep the production winding replay and turn off VarPro to avoid counting the same ripple twice. The forces come from the end of the sample window, while the range input is the encoder mean. Both observed-load fits exceed the 1 mm stability limit. These experiments measure the first fit changes on fixed acquisitions. Later sweep selection needs a closed-loop test.

At four sweeps the post-merge detector sees strong support for 50 cycles per turn and reduces range RMS from 0.02919 to 0.01080 mm. That is the motor's configured physical cogging period. At five and six sweeps all leave-one-sweep-out training folds still pick period 50. The held-out sum-of-squares gains fall from 98.6% to 4.6% and −49.5%. The held-out score includes predicting geometry at a different workspace arc. For example, at six sweeps holding out the fifth sweep increases RMS from 0.0238 to 0.0554 mm on applying the combined correction. The detector's decision can change while the periodic torque is still present. Removing only its influence leaves a shift larger than the existing stability limit.

## Reproduce

Use the benchmark artifacts for [before #196](https://github.com/tobbelobb/hp-sim5/actions/runs/48608087524) and [after #196](https://github.com/tobbelobb/hp-sim5/actions/runs/48659499172). Pass each artifact's `diagnostics/*` directory containing `sweeps.json`, `sweeps.refining_bootstrap.json` and `sweeps.full_auto_log.jsonl`. From the repository root, set `old` and `new` to those directories and run these commands.

```bash
export PYTHONPATH="$PWD"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export XLA_FLAGS='--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1'
replay=research/output/session-2026-12-11-hp3-stress-regression/evidence/replay_prefixes.py
.venv/bin/python "$replay" "$old" --modes default
.venv/bin/python "$replay" "$new"
.venv/bin/python "$replay" "$old" --cross-with "$new" --modes default ripple-off
.venv/bin/python "$replay" "$new" --cross-with "$old" --modes default ripple-off
for sweep in 1 2 3 4; do
  .venv/bin/python "$replay" "$old" --cross-with "$new" --swap-bootstrap "$sweep" --modes default
  .venv/bin/python "$replay" "$new" --cross-with "$old" --swap-bootstrap "$sweep" --modes default
done
```
