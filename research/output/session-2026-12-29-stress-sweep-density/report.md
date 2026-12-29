# Can both stress fixtures calibrate in eight attempts?

Yes. In Colab simulations on the merge of [#313](https://github.com/tobbelobb/hp-sim5/pull/313), requesting **ten settled points per direction** with `--sweep-points 10` (equivalently `--dense-sweeps` in the Autocal CLI) let both finite-servo fixtures pass validation, apply M669 and save the calibration. The planner, estimator, eight-attempt budget, 1 mm uncertainty limit and all other acceptance checks stayed unchanged. The production default remains four.

## Finite-servo results

Each pair of rows uses the same simulated machine. Times are simulated minutes including startup. The final column compares the maximum absolute anchor coordinate error against hidden simulator truth in the print convention. For rejected fits this is a retrospective measurement of the unapplied estimate.

| Fixture | Points per direction | Outcome | Attempts | Recorded points | Minutes | Uncertainty (mm) | Prediction error (mm) | Coordinate error (mm) |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| HP3 | 4 | Rejected | 8 | 96 | 28.0 | 1.049 | 0.056 | 0.612 |
| HP3 | 10 | Saved | 3 | 124 | 18.1 | 0.934 | 0.084 | 0.963 |
| HP5 reduced pulley | 4 | Rejected | 8 | 88 | 16.7 | 1.635 | 0.081 | 0.844 |
| HP5 reduced pulley | 10 | Saved | 7 | 218 | 20.2 | 0.950 | 0.081 | 1.320 |

The budget counts attempted profiled paths after the rough bootstrap. The collector can discard points and entire paths. Ten points cost HP5 about 3.5 extra minutes while HP3 finished about ten minutes earlier.

## What changed

The four-point fits failed only the geometry uncertainty check. Denser sweeps provide more settled observations along each path. On HP5 the [extra cable range check](../../../autocal/control/behaviors/sweep_data_collection.mjs) needs two consecutive resolved steps in the same direction. Each traversal therefore starts with two ineligible points. HP5 supplied 44 usable extra ranges from 88 recorded points at four, and 174 from 218 at ten. All physical checks remained active.

These are live adaptive runs. Changing density also changes elapsed time, the rough estimate and later path choices. The comparison cannot isolate those effects or establish how much independent information adjacent measurements carry under hysteresis.

| Requested points per direction | HP3 finite | HP3 perfect | HP5 reduced finite | HP5 reduced perfect |
| ---: | ---: | ---: | ---: | ---: |
| 4 | Reject | Reject | Reject | Reject |
| 5 | 7 | — | Reject | — |
| 6 | 7 | — | Reject | — |
| 8 | 6 | Reject | Reject | Reject |
| 10 | 3 | 5 | 7 | 7 |
| 12 | 3 | 6 | 6 | 6 |
| 14 | — | — | 5 | 5 |
| 16 | — | — | 8 | 6 |

Numbers give the attempt on which calibration was saved. Reject means all eight attempts were used and no fit was applied. A dash means untested. Ten was the smallest common success among the settings tried. At eight points perfect-tracking HP3 reached 0.871 mm uncertainty, but omitting one path moved the fit by 2.913 mm against the 2 mm limit. At ten points finite HP3 came close to another limit, with 2.977 mm uncertainty after omission against 3 mm.

**Lower estimated uncertainty did not establish better geometry.** Both finite ten-point results had larger coordinate errors than the rejected four-point estimates. Finite HP3 even accepted a six-point fit with 2.273 mm error. On perfect HP5, increasing density from ten to sixteen raised actual error from 1.834 to 2.864 mm while estimated uncertainty fell from 0.977 to 0.928 mm. The uncertainty check measures sensitivity conditional on the model. Bias can remain.

## Independent first prints

Every accepted perfect-tracking calibration started a 150 mm job from its own saved state with fresh firmware, readback, encoder homing, bed alignment and normal print limits. The finite-servo runs ended after calibration.

- HP3 passed at both ten and twelve points. At ten points the trace contained 16,907 extrusion events, with 0.464 mm p95 path error and 0.053 mm maximum dimension error.
- Reduced-pulley HP5 passed calibration at ten, twelve, fourteen and sixteen points. All four stopped during homing before probing or extrusion. Final physical heights were 16.2–17.5 mm above the bed. These are failed first prints.

To test whether fitted anchor error explained HP5's stop, I replayed the same ten-point checkpoint with three independent controls. The controls used the same saved physical state and changed only the firmware settings. No truth entered the estimator or validation logic.

| HP5 firmware settings | Result |
| --- | --- |
| Saved calibration | Homing stopped at Z = 17.06 mm |
| Exact anchors in the firmware convention | Same stop at Z = 15.45 mm |
| Exact anchors, intrinsic stiffness and spool contraction | Same stop at Z = 15.43 mm |
| Initial configuration | Homing reported success at Z = 22.53 mm. The print failed with 4.147 mm p95 path error. |

The calibrated trace descends to about 16.5 mm, reverses slightly and slows without bed contact. RRF's [landing check](../../../RRF/ReprapFirmware/src/Movement/Kinematics/hangprinter_homing.h#L675) reports an obstruction when it sees two quiet ticks above its expected bed region. An inaccurate fit is unnecessary to reproduce the stop. This does not establish why descent stalls. The next diagnostic is to compare requested and delivered line forces, encoder-inferred height and actual descent through that interval, varying bearing friction and cable hysteresis separately. Keep the obstruction check in place.

## Recommendation and limits

Use ten points as a reproducible option for these fixtures. Retain the four-point regression as a separate check. Before changing defaults, compare four and ten on fresh stress draws with a fixed time budget as well as a fixed attempt budget. Track false acceptances, prediction error, independent geometry error and print success. Test whether uncertainty remains predictive when holding out whole traversals. These two fixed seed-1 simulations cannot establish a fleet success rate or hardware performance.

## Reproduction and evidence

The [earlier four-point results](../session-2026-12-29-repeated-holds/report.md) supply four baseline records. I ran 20 additional calibrations on Colab. I checked scene, firmware, native physics and truth identities against those baselines, verified archive hashes and final readbacks, and rescored all three completed prints from the traces, including the initial-settings control. [All metrics](summary-metrics.json) include failed checks and the post-calibration controls. [Provenance](provenance.json) records revisions, runtime, commands and input hashes. The [evidence receipt](raw-evidence.json) covers the plans, scripts, archives and audit.

To reproduce the finite comparison on a provisioned simulation worker, run this from the repository root in a fresh output directory. Keeping the generated stress scene is essential. The base machine alone omits the perturbations.

```sh
.venv/bin/python - <<'PY'
from autocal.tools.benchmark_history import ROOT, prepare_benchmark_scene, run_autocal

for name in ("hangprinter_3_hyst_stickslip", "hangprinter_5_pulley_reduced_hyst_stickslip"):
    folder = ROOT / "output" / "stress-ten" / name
    folder.mkdir(parents=True)
    model, scene, _ = prepare_benchmark_scene(name, folder, ROOT)
    code = run_autocal(model, folder / "sweeps.json", ROOT, folder / "calibration.log",
                       timeout_s=3000, scene=scene, extra_args=("--sweep-points", "10"))
    print(name, code)
PY
```
