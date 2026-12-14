# Raw motion limits and eight unseen Autocal geometries

The committed collector at `c9d774ce` repeated all six [reference runs](../session-2026-12-13-autocal-tempo/report.md) in 5,202.692 simulated seconds. Their times and saved coordinate errors matched the earlier selections. The new standstill checks preserved the 55.4% saving against the original controls.

On eight **new** geometries, the controller completed and saved settings eight times. Seven saved calibrations met the independent 2 mm target. Against [#209](https://github.com/tobbelobb/hp-sim5/pull/209), seven errors increased. The median rose from 0.544 to 0.931 mm. Stressed reeved HP5 missed the target at 2.078 mm. The reference set understates the accuracy cost.

## Which limits apply before calibration?

[Move::IsRawMotorMove](../../../RRF/ReprapFirmware/src/Movement/Move.cpp#L1155) classifies H2 as raw even while unhomed. [Move](../../../RRF/ReprapFirmware/src/Movement/Move.cpp#L786) sends it through the ordinary planner without motor mapping. [DDA](../../../RRF/ReprapFirmware/src/Movement/DDA.cpp#L365) uses each drive's step scale to form the displacement vector. It [limits acceleration](../../../RRF/ReprapFirmware/src/Movement/DDA.cpp#L552) and [limits feed](../../../RRF/ReprapFirmware/src/Movement/DDA.cpp#L594) using the absolute components of the unit direction. Each moving axis bounds the whole path speed by its own M203 value divided by its component. M201 works the same way for acceleration. The additional kinematic limit requires motor mapping. M204 travel acceleration depends on the XY motion classification and cannot be relied on here.

The [active settings](evidence/limits.txt) came from M203, M201 and M92 on the host build of the repository's firmware after each machine configuration ran. These queries are for verification only.

| Visible drives | Speed limit (mm/min) | Acceleration limit (mm/s²) | Largest default request per drive (mm/min) |
| --- | ---: | ---: | ---: |
| X, Y, Z | 18,000 | 3,000 | 6,000 |
| U and, on HP5, V | 6,000 | 1,000 | 6,000 |

All four configurations explicitly set X, Y and Z. U and V inherit firmware defaults. Positioning requests at most 1,400 mm/min on four-line machines and 2,400 on five-line machines. Corrections and recovery request at most 1,400. The [coordinated return](../../../autocal/control/primitives/uncalibrated_actions.mjs#L752) scales the path feed so the largest component requests 6,000. A larger F value on a diagonal is expected.

The [firmware regression](../../../tests/python/test_rrf_raw_motion_limits.py) starts each configuration unhomed. It lowers X to 30 mm/s and 200 mm/s² and the upper drive to 10 mm/s and 40 mm/s². The test integrates CAN step and ramp records. A single X move reached 30 mm/s. On the 120 mm by −60 mm return the shorter drive limited X to 20 mm/s and 80 mm/s². It reached −10 mm/s itself. Both ramps respected the limits on all four machines, including the different step scales on reeved drives.

Lower machine limits can make the requested feed a poor estimate of completion time. The [collector](../../../autocal/control/primitives/encoder_utils.mjs#L292) still advances its clock and now requires [M400](../../../RRF/ReprapFirmware/src/GCodes/GCodes2.cpp#L3244) after raw RRF moves before checking encoders or changing modes. The firmware remains the single authority for configured speed and acceleration. No extra setting or estimator input is needed.

This verifies the commanded motion. Raw moves bypass Cartesian workspace and reachability checks. A configured distance per second means different drum speeds with different gearing and reeving. Limits have to describe the actual drive at that scale. They cannot establish cable tension, step tracking or a safe workspace. M569.4 torque-mode pullout is outside the G1 feed limit. No physical machines were tested.

## Paired validation

The [geometry generator](run.py) fixes eight seeds from the previous PR head, `0x3dfd3a86 + 0…7`. The machines in order are HP3, HP4, HP5 and reeved HP5. Each has two independent geometries. Lower anchors move by up to 150 mm in each horizontal coordinate and 30 mm vertically. The top moves up to 50 mm off plumb and 180 mm vertically. The first draw keeps the stock material. The second varies stiffness by up to 20% and adds motor friction, cogging and delayed recovery, with bearing friction on the reeved machines. No scene hash occurs in the earlier timing study. No holdout result was used to change collection, fitting or stopping.

Each comparison uses identical scene, firmware and native physics binaries. Elapsed time counts 2 ms physics steps from setup through permanent application. The scorer compares the permanent M669 readback with the scene reference after frame alignment. Error is the largest absolute coordinate difference. Split is the largest difference between fits to alternating points in each sweep. Only the scorer sees the reference. Each setting ran once per scene, so this measures variation across machines and leaves repeatability open.

### Original timing target

The original controls took 14,963.904 seconds. The new collector took 7,240.558 seconds, saving 51.6% overall. Six cases halved their times individually. Both HP3 runs took longer than half. Considering only the seven pairs that met the accuracy target on both versions, time fell from 13,433.532 to 6,533.562 seconds, a 51.4% reduction. That comparison excludes the worst new result.

| Fresh geometry | Before #209 (s) | New (s) | Saved | Error before / new (mm) |
| --- | ---: | ---: | ---: | ---: |
| HP3 | 1875.5 | 975.5 | 48.0% | 0.420 / 0.709 |
| HP3 stress | 2322.3 | 1308.4 | 43.7% | 0.926 / 1.015 |
| HP4 | 2174.0 | 1036.2 | 52.3% | 0.631 / 1.186 |
| HP4 stress | 2052.1 | 923.1 | 55.0% | 0.871 / 1.295 |
| HP5 | 1642.0 | 743.0 | 54.8% | 0.563 / 0.565 |
| HP5 stress | 1612.3 | 784.0 | 51.4% | 1.924 / 0.601 |
| Reeved HP5 | 1755.3 | 763.4 | 56.5% | 0.388 / 0.848 |
| Reeved HP5 stress | 1530.4 | 707.0 | 53.8% | 0.548 / 2.078 |

### Incremental change from #209

| Fresh geometry | #209 (s) | New (s) | Saved vs #209 | Error #209 / new (mm) | Split #209 / new (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 1760.3 | 975.5 | 44.6% | 0.380 / 0.709 | 0.257 / 0.539 |
| HP3 stress | 2159.3 | 1308.4 | 39.4% | 0.816 / 1.015 | 0.381 / 0.945 |
| HP4 | 2050.9 | 1036.2 | 49.5% | 0.581 / 1.186 | 0.289 / 1.246 |
| HP4 stress | 1907.8 | 923.1 | 51.6% | 0.801 / 1.295 | 0.940 / 1.058 |
| HP5 | 1540.2 | 743.0 | 51.8% | 0.853 / 0.565 | 1.614 / 0.619 |
| HP5 stress | 1518.2 | 784.0 | 48.4% | 0.425 / 0.601 | 0.630 / 0.604 |
| Reeved HP5 | 1645.3 | 763.4 | 53.6% | 0.368 / 0.848 | 0.240 / 1.070 |
| Reeved HP5 stress | 1573.0 | 707.0 | 55.1% | 0.508 / 2.078 | 0.206 / 0.941 |

Total time fell from 14,155.038 to 7,240.558 seconds against #209, saving 48.8%. Four of eight runs halved that time individually. This total includes the out-of-tolerance write. It describes throughput, not eight accurate calibrations. The new collector used 456 points, down from 540. The median split rose from 0.335 to 0.943 mm.

The longest new run was stressed HP3. Four initial sweeps left the estimated maximum anchor uncertainty at 25.16 mm. Two more attempts failed the coupling check and cost 242 simulated seconds together. A shorter excursion on the next attempt yielded the fifth usable path and reduced the estimate to 22.81 mm. Both collectors retained 64 points on this case. A smaller point budget alone would not have avoided the lost travel.

## Investigating the larger errors

The largest new error on both HP4 geometries and stressed reeved HP5 was the Y coordinate of anchor A. The [signed split fits](evidence/splits.jsonl) show why agreement cannot guarantee accuracy. Even and odd points on stressed reeved HP5 put A too far in the positive Y direction by 1.364 and 2.304 mm. The corresponding #209 errors were +0.417 and +0.587 mm. On HP4 the new errors were +1.342 and +1.089 mm, and on stressed HP4 they were +1.255 and +0.541 mm. These splits share paths, load history and starting estimates.

The stressed reeved HP5 control failed its first omission check at 2.06 mm and added a fourth profiled path. The earlier fit already placed A within 0.64 mm in Y, so the extra path alone cannot explain the difference. The new run used 56 poses against 96, had no slip or rejected sweep, and stopped after three profiled paths. The largest shift on omitting a path was 1.53 mm. The largest predicted path error was 0.091 mm. Both passed despite the error in the saved coordinates. The two HP4 runs also changed which paths were sampled. On the first HP4, only one of three new profiles shortened the top line, compared with all three in the control. Its maximum omission shift grew from 0.36 to 1.26 mm.

We reran the stressed reeved case twice, changing one input each time. All three new runs selected the same seven fixed targets.

| Diagnostic | Points | Time (s) | A in Y (mm) | Top in Z (mm) | Largest error (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| New default | 56 | 707.0 | +2.078 | +1.129 | 2.078 |
| Feed capped at 1,400 mm/min | 56 | 1,082.8 | +0.778 | −0.181 | 0.778 |
| Six positions per direction | 84 | 756.8 | +1.518 | +1.939 | 1.939 |

Slowing the machine improved the worst error by 1.30 mm. It also cost 375.8 seconds. Even with the same held targets and point count, the ends of the sampled drive intervals moved by up to 12.7 mm. The timing change affects both the load history and where observations land. This experiment cannot separate those effects. Collecting 50% more points reduced the worst error by just 0.14 mm and moved it to the upper anchor. The evidence does not support a general fix based on point count alone.

A second speed check on the first HP4 reduced error from 1.186 to 0.661 mm. Both runs retained 56 poses and the three profiled targets differed by at most 0.051 mm. The slower run took 1,394.2 seconds, up from 1,036.2. These two slow runs were selected after scoring. They establish sensitivity to the motion schedule on those machines. They do not estimate the effect across a fresh population. The defaults stayed fixed.

## Reproduction and evidence

The [results](evidence/readbacks.jsonl) cover the full comparison and diagnostics. The [archive](evidence/runs.tar.xz) includes sweep data, truth files, logs, manifests and scene inputs for the fresh geometries. The six reference scenes use the catalog or the benchmark scenario generator. The portable bundle was captured at `3dfd3a86`. Its manifest retains that revision across source overlays. The [remote Git blob IDs](evidence/blobs.json) verify the 100 production Python and JavaScript module files under Autocal in each workspace. The firmware and engine hashes in each paired comparison match. The [original study](../session-2026-12-13-autocal-tempo/report.md) used a separately built firmware binary.

Use the [portable native environment](../../../human_docs/simulation-infrastructure.md) with the [launcher](run.py) and [trial helper](../session-2026-12-12-autocal-design/trial.py). Run from the repository root with the corresponding Autocal production sources. Each row uses its batch name, case name and recorded argument list. For example, on the new version run the following command with a fresh output directory.

```sh
study=research/output/session-2026-12-14-autocal-holdout
PYTHONPATH=. .venv/bin/python "$study/run.py" new stress3
```

- `original` uses `afb32c69`, before #209. `base` uses `46c711cc` after #209.
- `new` uses `c9d774ce` for the eight fresh cases and six reference repeats. No feed or point count was specified.
- `slower` and `denser` use that same commit with one diagnostic change per run. These are excluded from the comparisons.

The first scene export wrote NumPy scalars as expressions and failed before the physics clock started. Converting the offsets to plain numbers fixed the export. All seeds stayed unchanged.

To check the saved evidence, run the [audit](../session-2026-12-13-autocal-machine-time/audit.py) in the analysis environment. It verifies simulated time, permanent writes and the independent scores. The [split diagnostic](split.py) retains the sign of the individual errors for the three largest new errors.

```sh
study=research/output/session-2026-12-14-autocal-holdout
(cd "$study/evidence" && sha256sum -c sha256.txt)
out=$(mktemp -d)
tar -xJf "$study/evidence/runs.tar.xz" -C "$out"
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1
.venv/bin/python research/output/session-2026-12-13-autocal-machine-time/audit.py "$out"/*
.venv/bin/python "$study/split.py" "$out"/{base,new}/{stress3,geometry1,stress1}
.venv/bin/python -m pytest -q tests/python/test_rrf_raw_motion_limits.py
node_modules/.bin/jest --runInBand autocal/control/tests/behaviors/joint_reversal.test.mjs autocal/control/tests/primitives/encoder_utils.test.mjs
```
