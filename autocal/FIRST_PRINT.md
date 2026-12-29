# Calibration to first print

How often does one ordinary calibration produce a usable first print? Start with
a single HP4 simulation in a fresh directory, from a [prepared checkout](../scripts/setup_checkout.sh).

```sh
.venv/bin/python -m autocal.tools.first_print output/first-print-hp4
```

Open `summary.json` in the output directory. The command exits zero when every
calibrated job passes in each requested mode and no control has an infrastructure
error. A control can legitimately fail homing or miss a target. Use
`--resume` with the same output directory to reuse the saved plan, completed
cases, successful calibrations and finished control runs. Interrupted calibration
directories are retained alongside their retries. Resume checks the Git revision
and source hashes. Keep the simulator binaries and checkout paths available.

## Choose a population

* **Smoke** runs a 40 mm square. On the four base Hangprinters, seed 42 changes
  low anchor heights by up to 12 mm, top anchor offset by up to 8 mm and rope
  stiffness by up to 5%. Select another fixture with `--machine`.
* **Regression** uses a 150 mm square on the seven existing Autocal cases,
  including the two friction and hysteresis cases and the planar fixture.
* **Blind** draws new machines and sizes before collection. Each draw uses
  independent low anchor offsets within ±30 mm, a top offset up to 50 mm,
  rope stiffness within ±20% and a square width from 70 to 240 mm. Use
  `--seed` from the saved plan to reproduce a cohort. Use fresh seeds for
  held-out evaluation. Compare revisions on the same saved seeds and limits.

Use [Colab](../human_docs/simulation-infrastructure.md) for cohorts and matched
controls. The supplied [batch specification](first_print_colab.json) runs eight
blind HP4 draws in one experiment. The portable runner supplies the firmware
and native physics binaries.

```sh
.venv/bin/python scripts/hp_sim5_run.py batch autocal/first_print_colab.json \
  --backend colab --workers 1 --output output/first-print-batch.json
```

For the regression suite, replace the arguments after `{scratch}/first-print`
in a copy of the specification with `"--tier", "regression"`. Default mode
`print` sends extrusion commands. `--mode dry` runs the same path without
extrusion. `--mode both` measures both from the same checkpoint.

## What one case measures

The standalone benchmark selects **perfect servo tracking** for collection,
homing, the optional bed survey, dry runs and prints. This isolates geometry
and calibration from motor tracking lag. The physics solver prescribes rotor
motion and torque in this mode. Cable dynamics, friction, contact and nozzle
motion remain simulated. A passing print makes no claim about achievable
current, torque or tracking on hardware.

1. Run standard headless joint Autocal with the usual observation limits and
   acceptance checks. Keep truth and scoring outside the estimator. A rejected
   calibration ends the attempt. Save the native solver state after collection
   and require an empty command queue.
2. Restart RRF with the captured configuration and load the saved override
   with M501. Check M669 anchor coordinates and the M666 reply. Restore the
   physical state, including motor and winding history. Enable print contact
   and use the encoder drive link with 16 physics substeps per 2 ms tick.
3. Run G28 on the Hangprinters. The three-line Slideprinter fixture uses
   G92 at the returned encoder origin because the search requires four lines.
   It measures planar carriage motion and extrusion only. It has no rigid tool
   contact, bead model or vertical excursion. Report this case separately
   when assessing homing or material performance.
4. On Hangprinters, measure the bed after homing and load compensation
   before the first stroke. Use `--no-bed-alignment` in a fresh run to omit
   the whole survey. The same choice applies to every arm and both modes.
5. Trace a square at two speeds, both diagonals, opposite-handed circles,
   repeated returns to center and a faster reversal at 25 mm height. A 300 ms
   dwell separates strokes. The scorer matches motion groups in order and
   compares the physical tip against each finite line or semicircle in scene
   coordinates. No fitting, rotation or translation is applied to the trace.
   The 0.6 mm first layer is a simulator target. This G-code is a simulator
   fixture and has no hardware safety or material qualification.
6. Check every stroke's filament amount, the placement of extrusion events,
   and settled endpoints 120 ms after motion. Geometric error measures distance
   to the intended stroke. Progress error compares each event's XYZ with
   the intended point at that fraction of the stroke's total filament.
   The deposition gap is the largest 3D distance between consecutive
   extrusion events within a stroke, including the distances to the measured
   start and end of motion. Travel between strokes is excluded. Both checks
   apply only to prints. Dimensions use endpoint distances, including circle
   diameters. Simulated bead height and contact force are diagnostics.
   These measurements cannot establish adhesion or final cooled-part quality.

The optional `--controls` compares the accepted settings with three alternatives
from the identical post-collection state. `initial` boots the original settings
without M501. `exact-anchors` replaces only anchor coordinates, expressed in
Autocal's print convention with the last anchor over the origin for 3D machines.
`exact-config` also supplies the scene's common rope EA and the fixed-radius
flattening parameter where specified. Every arm uses the same perfect
tracking and retains the scene's cable friction and hysteresis settings.
The paired statistic is calibrated path p95 minus control
path p95 in mm. Negative values favor calibration. Check pair counts because
a failed search yields no geometric score.

## Bed survey

The anchor convention can tilt the commanded XY plane relative to the bed.
This benchmark assumes a flat bed at scene Z = 0 and an ideal non-contact
sensor at the nozzle. At commanded Z = 8 mm the firmware visits the centre,
four corners at X and Y = ±80 mm and the centre again. At each stop the
simulator samples clearance after 150 ms and rounds it to 0.01 mm. These
six measurements are available only after calibration and homing. They are
never added to Autocal observations or used to change the saved anchors.

At the M375 request the host fits a plane to commanded Z minus measured
clearance against commanded X and Y. A positive correction raises the tool.
RRF interpolates this plane from a 2 × 2 height map spanning ±250 mm, so
larger jobs extrapolate beyond the probe sites. M374 saves the map for
comparison with the supplied values. Each completed survey retains
`sim-probe.csv`, `applied.csv` and the readings, steps, fitted coefficients
and residuals in `trace.json` under `bed_alignment`.

The scorer excludes the survey and return moves from print errors and
includes their duration in the time to print. It evaluates the physical
nozzle against the original target. First-layer p95 is the 95th percentile
of absolute Z error over the 2 ms motion samples of intended deposition
strokes, also in dry mode. It is independent of the deposited dimensions.
Real hardware would need a calibrated probe and a validated probing procedure.
Sensor offsets, drift, bed warp and probe repeatability are untested here.

## Where each operation runs

* RRF plans motion and extrusion, runs homing and applies the height map.
  The host-only `--simulate-bed-probe` option registers a virtual file
  provider so M375 waits for the simulated survey before reading the map.
  Ordinary firmware sessions read files normally.
* During collection the [RRF player](../integrations/rrf/README.md#torque-changes)
  reproduces the firmware's encoder hold on every `M569.4 T0`, even when
  the drive is already in position mode. Replaying a
  previous target instead can tension the cable during the return to origin
  and change the amount of material wound on a spool for the next sweep.
* [The drive link](../integrations/shared/driveLink.mjs) translates timed
  firmware commands into simulation steps and answers encoder requests.
  It forwards step targets without controller corrections. The
  [physics engine](../src/wasm/cable_solver/src/engine/motor.rs) owns
  actuator response. Extrusion uses immediate filament delivery at the
  nozzle. Pressure advance and hot-end flow are outside this fixture.
* [The benchmark](../scripts/first_print.mjs) selects the tracking mode
  and simulates a separate sensor. The [plane fit](../scripts/bed_plane.mjs)
  uses commanded positions and measured gaps. A hardware run would need
  equivalent probing and host or firmware support to produce the map.
* [The scorer](tools/print_artifact.py) uses the simulated physical trace.
  Exact-geometry controls use known layout data in their own jobs only.

## Reading the evidence

* `plan.json` fixes inputs, seeds, limits, servo tracking, modes and controls.
  `first-print.json` records `calibration_tracking` from the saved checkpoint
  and `servo_tracking` for homing and printing. Each case retains
  the dataset, logs, original scene and firmware, checkpoint, and a compact
  `result.json`. Its `first-print.json` contains per-stroke errors and verdicts.
  Each mode and control has its own job, firmware log and `trace.json`. Samples
  contain seconds, XYZ in mm, motion flag, E in mm and bed force in N. Deposits
  contain step, filament length and nozzle XYZ. Beads contain step, landed XYZ
  and height. Loads contain seconds and the minimum and maximum distal tension.
* `summary.json` gives each mode's passes divided by all attempted calibrations.
  False success is a failed readback, failed home, failed probe, incomplete job or tolerance
  miss divided by accepted calibrations with an observed outcome. Unscored
  accepted runs and infrastructure errors remain visible. Time to first print
  includes simulated calibration, homing, motion and settling. It excludes
  compilation, real heater warmup and operator time. Wall time is separate.
* A collector exit, including a failure of the cable constraints to converge,
  is recorded as `bootstrap-collection-failed` even during later refinement.
  The benchmark reports an infrastructure error and retains the interrupted
  folder on retry. Inspect `sweeps.full_auto.log` for the cause. The headless
  manifest reports the requested `physicsSubsteps` and the scheduler's
  `effectivePhysicsSubsteps` separately.
* A finite survey clearance at or below zero produces `probing-failed`.
  The trace keeps the readings and resume preserves this outcome. Invalid
  samples, incomplete survey data and missing map confirmation remain
  infrastructure errors and can be retried.
* Provisional limits are 1 mm path p95, 2 mm peak path, settled endpoint or
  deposition error, 1 mm maximum dimension error for both settled and deposited
  endpoints, and 0.3 mm first-layer height p95. Override with `--path-p95-mm`,
  `--path-peak-mm`, `--dimension-mm` and `--layer-p95-mm` before a run.
  Peak progress error has its own 2 mm limit (`--progress-peak-mm`). The
  0.5 mm gap limit (`--deposition-gap-mm`) allows about three 2 ms steps
  at the fastest depositing speed of 80 mm/s.
  Treat the limits as engineering targets pending hardware measurements.
* CI requests a 150 mm print for HP4 and the selected stress fixtures on
  branch pushes and for every selected case on the default branch. These
  jobs keep the ordinary Autocal benchmark's original motor settings for
  historical comparability. They share the binaries and perform a separate
  calibration with perfect tracking for the print test. This avoids
  switching the actuator model on an existing checkpoint. The step
  summary, benchmark artifact and history row keep the result separate from
  calibration timing and success. Infrastructure errors fail the job. Print
  quality is reported for review while the thresholds are provisional.

## What counts as a completed stress benchmark

**Both stress fixtures still need to calibrate successfully within eight
attempts.** Improving the measurements and reaching that goal is separate
work. Production still requires at most 1 mm estimated uncertainty and all
other validation checks. A successful exit must pass the existing application,
persistence and readback assertions, including the HP5r extra-sensor checks.

For the two finite-servo fixtures below, CI can also verify that Autocal
correctly refused a fit. The verifier requires eight completed acquisition
attempts, a finite fit covering the last measurement, and geometry
uncertainty as the sole failed check. Missing evidence, simulation errors,
an attempted write or a saved override fail CI. A rejected fit must stay
within all three regression ceilings in the table.

| Fixture | Uncertainty (mm) | Prediction error (mm) | Coordinate error (mm) |
| --- | ---: | ---: | ---: |
| `hangprinter_3_hyst_stickslip` | 1.09 | 0.061 | 0.67 |
| `hangprinter_5_pulley_reduced_hyst_stickslip` | 1.70 | 0.089 | 0.92 |

These ceilings leave about 4% for uncertainty and 9–10% for the two errors
above the [29 December finite-servo measurements](../research/output/session-2026-12-29-repeated-holds/report.md).
They would catch the worse HP3 result from the middle-half sweep experiment.
Uncertainty is the largest estimated anchor coordinate standard deviation.
Prediction error is the worst median cable error on an omitted path.
Only the independent scorer uses simulator truth to measure the largest
absolute anchor coordinate error in the common anchor frame.

History records `rejected` with `rejected_fit_mm` and keeps these fits out
of successful calibration medians. Dashboard gaps distinguish rejections
from execution failures. The separate perfect-tracking calibration still
runs. Only its own acceptance permits the print. A print result cannot
turn the finite-servo rejection into a success.
