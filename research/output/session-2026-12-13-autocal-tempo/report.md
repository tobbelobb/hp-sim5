# Full Autocal in less than half the simulated time

All six machines passed joint validation and saved their anchors. Together they used 5,202.7 simulated seconds, down from 11,668.1 before [#209](https://github.com/tobbelobb/hp-sim5/pull/209). That saves 55.4% or 107.8 minutes. It also saves 52.4% against the [merged defaults](../session-2026-12-13-autocal-machine-time/report.md) measured in the earlier study. The half-time target uses the original controls.

The largest coordinate error across the six machines fell from 1.74 to 1.38 mm. Errors rose on the four stock machines and fell on both stress cases. The median rose from 0.59 to 0.70 mm. All were below the benchmark's 2 mm threshold. These runs do not establish safe hardware speeds or hardware accuracy.

## Paired measurements

Each row compares a fresh control at `afb32c69` with the new default, using the same scene, native engine and RRF binary on Colab. The clock counts fixed 2 ms physics steps from setup through permanent application. Time includes tuning, travel, settling, rejected acquisition and returns. There was no speed override. The [observation contract](../../../physics/autocal_observation.md) applies throughout. Only the scorer reads reference coordinates.

Error is the largest absolute coordinate difference between the permanent M669 readback and the independent reference after aligning their frames. Split is the largest difference between fits to alternating points. Smaller is better for both. The split misses biases shared by the two fits. These are individual simulation runs, so the results do not measure run-to-run variability.

| Machine | Before (s) | After (s) | Saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 966.3 | 56.8% | 0.552 / 0.670 | 0.866 / 0.544 |
| HP3 stress | 2241.8 | 1063.6 | 52.6% | 0.667 / 0.637 | 1.554 / 1.168 |
| HP4 | 2243.5 | 1005.5 | 55.2% | 0.590 / 1.380 | 0.388 / 0.736 |
| HP5 | 1583.7 | 736.9 | 53.5% | 0.590 / 0.680 | 0.915 / 0.370 |
| Reeved HP5 | 1691.3 | 755.5 | 55.3% | 0.470 / 0.710 | 0.206 / 1.145 |
| Reeved HP5 stress | 1673.4 | 675.0 | 59.7% | 1.744 / 0.996 | 0.999 / 0.677 |

The new procedure collected 336 points, down from 416. Every recorded point still used 16 encoder samples. All six runs needed four constant-force paths and three profiled paths. The old four-line runs needed a fifth constant-force path. The fitter, validation thresholds and permanent write checks are unchanged.

| Logged interval | Before (s) | After (s) |
| --- | ---: | ---: |
| Before the first sweep | 1,584.0 | 898.0 |
| Successful sweeps | 8,185.8 | 3,859.3 |
| Rejected sweeps and recovery | 361.9 | 0.0 |
| Other time, including returns | 1,536.4 | 445.4 |

The [log breakdown](../session-2026-12-13-autocal-machine-time/phases.py) starts each sweep at its heading and ends at collection or rejection. Timestamps are rounded. Successful sweeps account for 67% of the saving.

## How the collector spends less time

Force tuning already moves a line far enough to estimate a useful starting distance. The collector converts its largest measured encoder excursion to millimetres, then uses half of it on four-line machines and 55% on five-line machines. The older sizing move remains available when this measurement is missing. On four-line machines a half-step lift on the first path changes the measurement height while preserving a wide arc. The profiled planner limits shortening of the upper line to 50% of its fitted home distance. A tighter limit learned from rejected moves takes precedence.

A pullout finds an interval. The machine can hold the drive once the approach slows. To avoid a false peak from an isolated encoder jump, the collector takes the largest speed sustained over two adjacent intervals. It requires more than 60 mm of travel and a peak above 3 mm/s. Three consecutive polls below 16% of that peak trigger the hold, provided reverse motion stays within 0.5 mm/s. A gap of a second resets the count. The drive must still settle under preload. This ended all 84 searches in the six selected runs.

The first three sweeps keep the half-turn rewind rule. A fractional final step leaves room for more of the measured arc. On later sweeps, when the first target lacks reserve, the collector moves half a bin inward, recalculates the force and measures again. If the reserve is still short it tests coupling in both directions. No earlier point gets credit for later motion.

The collector keeps tension as the requested force increases. It still preloads on a decrease. At reversal it checks the held lines and starts from the last position. Recovery, matched pairs and compliance probes still reposition. The requested drive and coordinated return speed is 6,000 mm/min, with positioning limited to 1,400 on four-line machines and 2,400 on five-line machines. Corrections and recovery are limited to 1,400. An explicit lower feed limits all of them.

## Alternatives tested

These are different combinations of changes. Their differences cannot be attributed to one parameter in isolation.

- `scout` shortened force tuning from 15 to 8 seconds per step. The four stock machines finished quickly. Stressed HP3 exhausted its budget and stressed reeved HP5 found no usable drive interval.
- `spread` tried asymmetric startup targets, accepting earlier spare-line measurements from subsequent motion, and a 20% pullout threshold. Both HP3 runs failed to restore the drive after a coupling probe. Stressed reeved HP5 used eight profiled paths. The collector keeps the original tuning duration and spare-line acceptance rules.
- `land` limited the upper excursion and positioning speed and used a 12% threshold. All six finished in 5,548.6 seconds combined. Both stock five-line machines still exceeded their individual half-time budgets.
- `flow` used a 16% threshold, reversed in place and kept tension on rising profiles. The first confirmation version also limited corrections and recovery, handled configured buildup in the planner and retired the separate return speed. All six pilot times and permanent readbacks matched that confirmation.
- `six` increased four-line collection to six positions per direction. Stressed HP3 improved to 0.79 mm but needed 1,272 seconds, above its 1,121-second target. HP4 finished quickly but lost accuracy.
- `four` tested four positions per direction on reeved HP5. The stock and stressed errors fell from 0.97 and 1.38 mm to 0.71 and 1.00 mm. The split worsened on the stock case, from 0.13 to 1.14 mm. Both reeved default runs in `five` repeated those times and readbacks. All joint machines now use the same count.

## Additional geometry tests

The [earlier integration study](../session-2026-12-13-joint-default/report.md) defines four machines with changed anchors, friction and delayed recovery. They help check transfer to other geometries. They were used for development and are outside the six-machine timing target.

At a 45% upper-line limit, the changed HP4 passed validation but had 2.386 mm of error. Increasing the limit to 55% raised that error to 2.521 mm. At 50% the fit failed the first path omission check, collected more data and reached 2.021 mm. These errors are visible only to the scorer. Shared bias can survive the controller's checks.

Moving the lift to the third sweep (`late`) pushed stressed HP3 to 1,676 seconds. Instead, keeping the first lift and reducing initial positioning to 1,400 mm/min (`slow`) brought stressed HP3 to 0.64 mm and the changed HP4 to 1.981 mm. That leaves little margin to the 2 mm benchmark. Both changed four-line machines took more than half their earlier times of 1,936 and 2,153 seconds. The changed reeved HP5 also missed half of its earlier 1,512 seconds. The time result for the six reference cases does not extend to every geometry.

| Changed geometry | Time (s) | Error (mm) | Split (mm) |
| --- | ---: | ---: | ---: |
| HP3 | 1041.3 | 0.661 | 0.982 |
| HP4 | 1229.2 | 1.981 | 1.293 |
| HP5 | 752.3 | 0.991 | 1.225 |
| Reeved HP5 | 865.7 | 1.282 | 0.703 |

## Reproduction

The [readbacks](evidence/readbacks.jsonl) cover every calibration attempt, including failures. The [recordings](evidence/runs.tar.xz) include the paired rough and profiled data, markers, command logs, manifests, scene references and saved settings. The [checksums](evidence/sha256.txt) also cover compressed source patches against `46c711cc`. Each patch is independent.

Use the [portable native environment](../../../human_docs/simulation-infrastructure.md) on Colab with one shared firmware and engine build. Run the [same launcher](../session-2026-12-13-joint-default/run.py) for each row, passing its batch directory, case and argument list. The [trial](../session-2026-12-12-autocal-design/trial.py) starts a new headless machine for every run. Two launches returned HTTP 400 before the simulation started. They had no simulated time and were restarted with unchanged settings.

- For `control` restore the five production collector files changed by #209 to `afb32c69`.
- For `scout`, `spread`, `land`, `flow`, `confirm`, `four` and `five`, apply the corresponding patch. For `changed` and `six`, use the `confirm` patch.
- For `height` use the `confirm` patch with the upper-line coefficient in `design.py` changed from 0.45 to 0.55. For `half` use the `four` patch with this coefficient changed to 0.50.
- For `late` and `slow` use the `five` patch with the coefficient changed to 0.50. In `late` change the initial lift to sweep three on four-line machines. In `slow` limit positioning on those machines to 1,400 mm/min.
- The selected comparisons use `slow` for HP3 and HP4 and `five` for both HP5 types. Both batches used the default command. The production version combines the two changes. The upper-line and positioning limits tested in `slow` only change the four-line machines. Both batches used the same point count. Exclude the four `pair` cases from the original six-machine total.

Run these commands from the repository root in the analysis environment. The [audit](../session-2026-12-13-autocal-machine-time/audit.py) checks completion, permanent settings, elapsed time and benchmark scores. Running it for a failed attempt checks that nothing was applied.

```sh
study=research/output/session-2026-12-13-autocal-tempo
prior=research/output/session-2026-12-13-autocal-machine-time
(cd "$study/evidence" && sha256sum -c sha256.txt)
out=$(mktemp -d)
tar -xJf "$study/evidence/runs.tar.xz" -C "$out"
PYTHONPATH=. OPENBLAS_NUM_THREADS=1 .venv/bin/python "$prior/audit.py" "$out"/*
.venv/bin/python "$prior/phases.py" "$out/control"
mkdir "$out/selected"
for run in "$out"/{slow,five}/hangprinter_*; do ln -s "$run" "$out/selected/"; done
.venv/bin/python "$prior/phases.py" "$out/selected"
```
