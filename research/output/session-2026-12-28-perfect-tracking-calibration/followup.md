# What changed when RRF held the current encoder position

**Update, 29 December 2026.** [The repeated-hold rerun](../session-2026-12-29-repeated-holds/report.md) extends the encoder hold to every position command. The results below describe the earlier transition-only implementation.

[The original investigation](report.md) found large closure errors in just one direction of two paths. We traced them to the **return from the preceding sweep**. The drive was holding a stale target after the shaft turned in torque mode.

## From return motion to a biased measurement

[RRF](../../../RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp#L2279) reads the encoder and sends that position before enabling position control. The abbreviated CAN capture represents the transition as a zero-torque row without a position. The simulator used the target from before torque control. With perfect tracking that produced up to half a turn of immediate motion. On HP5, A moved from +459.6 to +377.0 mm between two encoder requests 28 ms apart. On Slideprinter, B moved from −144.8 to −226.1 mm over the same interval. Both happened before returning to the origin.

These returns generated high simulated strand loads. [The spool model](../../../src/wasm/cable_solver/src/engine/spool.rs#L48) keeps the unstretched material wound at each load. Returning an encoder to zero therefore need not restore the original material balance. At the next suspect path we compared strand A's initial minus current stored rest length with the 30 mm radius times the encoder change. Both machines had a large discrepancy while driving A. After unwinding the affected turns it was small. The encoder can be on target throughout the sweep even with this discrepancy.

| Machine and path | A material discrepancy while driving A | While driving C | After fix, both directions |
| --- | ---: | ---: | ---: |
| HP5 profile 1 | 1.978–1.980 mm | 0.015 mm | ≤0.017 mm |
| Slideprinter rough 2 | 1.182–1.204 mm | ≤0.011 mm | ≤0.033 mm |

We repeated each suspect path with C driving first. The same fixed targets and pre-sweep history still produced the jumps. C driving first paid out A before the A-driven measurements. Both calibrations then passed. This is a history effect. A different order can hide it without preventing it.

The [RRF decoder](../../../integrations/rrf/rrfCanPlayer.js) now supplies the step reference immediately before the current bucket. The [simulator](../../../hp-sim-3d/app/hangprinter_runtime.js) pairs it with the live multi-turn encoder when torque control ends. Same-tick steps still count. This leaves firmware, explicit CAN position commands, servo dynamics and the inputs available to Autocal unchanged.

## Calibration checks on Colab

The table gives the worst median path prediction in mm. Each run used the standard eight-attempt budget and 0.15 mm limit. The two-substep trials are separate adaptive collections. Later path choices and exact sample positions can differ.

| Machine | Original | Original with order reversed | Fixed | Fixed, two substeps |
| --- | ---: | ---: | ---: | ---: |
| HP5 | 0.4944 | 0.1077 | 0.0444 | 0.0350 |
| Slideprinter | 0.4000 | 0.0430 | 0.0335 | 0.0245 |

The largest sampled proximal strand loads across the collections fell from 472 to 5.2 N on HP5 and from 635 to 4.2 N on Slideprinter. These readings were taken at encoder requests in diagnostic runs. They are neither continuous peak measurements nor estimates of hardware loads. Separate clean runs scored the prints. No force sample, simulated pose or material quantity entered the estimator.

The calibration Slideprinter now has one rigid body with the existing 150 g carriage as its only member. Its three lines still terminate at the carriage centre, and the table supports its weight. The public three-spool scene also references its actual effector. Manifests now distinguish requested and effective substeps. Both two-substep repeats recorded two effective steps.

## HP3 convergence and classification

When at least half the points in a path exceed the rejection threshold, that path now keeps its continuous robust weights through the remaining iterations of this solve. The original two cycling fits converged with worst predictions of 0.254 and 0.249 mm. Both still failed the inlier, omission shift and prediction checks. A fresh HP3 collection with the corrected handoff passed at 0.0691 mm.

A collector process exit at any stage now yields `bootstrap-collection-failed`, a retryable infrastructure failure. This includes the earlier cable-constraint failure. A completed calibration that exhausts its measurement budget still counts as a rejection.

## What the smaller residuals tell us

Anchor accuracy is a separate check using the known simulated layout and the print coordinate convention. The maximum absolute anchor coordinate error decreased from 1.014 to 0.490 mm on HP5. It **increased from 0.334 to 0.652 mm on Slideprinter** despite the improvement in predicted path error. Reversing the original Slideprinter order also passed validation with 1.087 mm of anchor error. These are individual fixtures. The calibration gate tests consistency and uncertainty, while the print is the functional check.

## From calibration to print

The first end-to-end rerun exposed a second issue. A rigid carriage made Slideprinter eligible for three-dimensional bed contact. The print runner enabled it, even though the fixture is supported by a table. Starting from Z = 0, the contact model pushed it up exactly 10 mm on the first step. The reported job configuration said contact was off. The trace showed it was on.

The [runner](../../../scripts/first_print.mjs) now installs nozzle contact only on the Hangprinters. [Scoring](../../../autocal/tools/first_print.py) checks the contact mode actually present in the trace. All seven machines were run again from scratch. All five accepted machines produced identical physical checkpoints to the previous run. The four Hangprinter print traces were byte-for-byte identical. The Slideprinter stayed at Z = 0 throughout. The planar score measures motion and extrusion without a bed survey, homing search or bead model.

| Regression fixture | Original | Corrected | Path p95 (mm) | First-layer Z p95 (mm) |
| --- | --- | --- | ---: | ---: |
| HP3 | Rejected | Passed | 0.424 | 0.041 |
| HP4 | Passed | Passed | 0.266 | 0.009 |
| HP5 | Rejected | Passed | 0.083 | 0.039 |
| Reduced-pulley HP5 | Passed | Passed | 0.197 | 0.007 |
| HP3 stress | Rejected | Rejected | — | — |
| Reduced-pulley HP5 stress | Rejected | Rejected | — | — |
| Slideprinter | Rejected | Passed | 0.061 | Planar |

Five of seven passed from calibration through printing, up from two of seven. No accepted calibration produced a failed print. A rejection ends the run before printing. All five jobs used the existing path, first-layer, dimension, deposition continuity and progress checks.

The original eight HP4 cases passed all eight calibrated prints and all eight calibrated dry runs. The jobs on initial settings failed homing in three cases and missed tolerances in five. The median of the eight calibrated print path p95 values was 0.345 mm, with a worst case of 0.897 mm.

All 32 repeat HP4 jobs also passed. Their worst path p95 was 0.735 mm. We checked the downloads against the Colab archive hashes, verified perfect tracking in the calibration checkpoints and job traces, and rescored all 95 completed traces across the three populations (1,237,889 extrusion events). Six initial-setting homing failures had no completed trace to score.

### Which change recovered the three calibrations?

We repeated standard HP3, HP5 and Slideprinter with the encoder hold fix while reverting the fitter, scene loader and Slideprinter calibration scene. All three passed. Their encoder samples, collection times and worst predictions matched the corrected one-step runs. The handoff fix alone was sufficient on these fixtures. The robust fitting change addresses the separate cycle in the original HP3 recordings. It did not turn those recordings into successes.

### The two remaining rejections

Both stress fixtures now fail only the geometry uncertainty requirement (1 mm). The table shows the largest estimated anchor coordinate standard deviation in mm. Each diagnostic starts a new adaptive calibration with the same seed, shifted anchors, stiffness and spool parameters. The friction change removes the extra shaft friction and modified stiction speed, plus the added sheave bearing friction on reduced-pulley HP5.

| Stress fixture | Full stress | Without hysteresis | Without extra friction | Without either |
| --- | ---: | ---: | ---: | ---: |
| HP3 | 1.0205 | 1.0754 | 0.9569 | 0.8820 |
| Reduced-pulley HP5 | 1.5529 | 1.4871 | 0.5706 | 0.5831 |

Removing extra friction restored validation on both machines. Removing hysteresis alone did not. This comparison changes the path choices as well as the measurements. It does not isolate a particular bearing or quantify real winch friction. Maximum absolute coordinate errors in the scored stress fits were 1.78 and 1.27 mm respectively, down from about 257 and 51 mm in the original investigation.

We also allowed up to 16 attempts on each unchanged stress fixture and verified that the original measurement prefixes matched. HP3 passed on attempt 9 at 0.9998 mm and printed within tolerance (path p95 0.413 mm, layer p95 0.0695 mm). Reduced-pulley HP5 reached 1.3045 mm after 16 attempts and remained rejected. These diagnostics are outside the seven scored runs. Keep the eight-attempt budget for comparisons. The next experiment should test which friction source limits useful travel and which path best constrains the least certain anchor coordinate.

## Reproduction and limits

The HP4 comparison used revision `cee6d136` and the final regression used `adbf3453`. Both used perfect tracking, one physics step per 2 ms collection tick and the existing print settings. Both reused the same portable native solver and RRF host as the original comparison. The first seven machines use 150 mm jobs. The original eight HP4 cases include print and dry runs with all four settings. The additional 32 HP4 cases repeat the earlier random draws for calibrated prints only. No new blind population is claimed. None of these simulations measures physical hardware.

The archived fit summary includes maximum absolute coordinate errors before G-code rounding. The [first-print results](print-results.csv) retain the original case order. Restore the [saved evidence](../../README.md#keep-the-evidence) for raw diagnostic samples, console output, run plans and scripts. In `evidence/handoff` extract `diagnosis.tar.gz` into `diagnosis`, `fixed.tar.gz` into `fixed` and `controls.tar.gz` into `controls`. Run `compare.py` there with the repository Python to reproduce the sampled material differences. The column pairs are point closure error and A material discrepancy, both in mm.

In the original order experiment, `diagnosis/2x-*` labels the second arm (reversed sub-sweeps). Its folder prefix and `done.json` counter are arm identifiers. Both arms ran at one substep as recorded in their arguments and headless manifests. In `fixed` the prefix instead denotes actual substeps. The diagnostic runner used a separate instrumented copy of the headless service. Its checkout identifier describes the base bundle before the instrumentation and overlays. The final scored runs used a clean source overlay without logging hooks.

For the printed cases, extract `corrected.tgz`, `blind-complete.tgz` and `fresh.tgz` under `evidence/handoff/evidence`. Run `summarize_followup.py` and `results.py` with the repository root on the Python import path. The earlier `regression-complete.tgz` contains the unintended Slideprinter contact. Keep it separate from `corrected.tgz` as both contain `fp/regression`. The full audit also used the original HP4 plans, scenes and jobs for pairing. The archive includes checksums, audit output and the original scripts.
