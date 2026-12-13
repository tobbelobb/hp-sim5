# How much machine time can Autocal save?

The target is half the machine time of the current sparse joint calibration, including force tuning, travel, settling, rejected acquisition and permanent application. The older dense procedure is outside this comparison. Faster computation and running the simulated clock faster earn no credit.

**The 50% target remains open.** All six default runs wrote settings and saved 6.3% in total, about two minutes per machine. The largest coordinate error fell from 1.74 to 1.60 mm. HP4 lost 0.01 mm and the alternating fits on stressed HP3 disagreed more. A pilot saved 53.1% across four stock machines but increased error on every machine. Its worst error rose from 0.59 to 2.39 mm. The pilot changes are excluded from the collector.

## What was measured

These are single native headless RRF trials on Colab. The controller used [ordinary hardware observations](../../../physics/autocal_observation.md). Only the scorer used the scene coordinates. The stock machines are HP3, HP4, HP5 and reeved HP5. The stress cases include delayed recovery, increased friction and stick-slip. Changed HP3 and HP4 use the geometry and disturbance recipes from the [joint default study](../session-2026-12-13-joint-default/report.md).

Each comparison pairs a fresh control at `afb32c69` with a run on the same scene, engine and firmware. Seconds are measured on the simulator clock. Error is the largest absolute coordinate difference in millimetres after aligning the permanent M669 readback and the independent reference in the benchmark frame. Split is the largest difference between fits to alternating points. Smaller is better for both. The split cannot detect a bias shared by both fits. A failed attempt reports elapsed time but earns no saving. Combined percentages use the sum of durations across matched cases.

These experiments use high feeds only in simulation. They do not establish safe hardware speeds. Force limits, measurement stability checks, drive tracking, minimum rewind or reversible coupling, validation and application thresholds stayed in place.

## Changes in the pull request

At `8f586fc6`, the collector skips a duplicate preload wait at the start of each direction. It reuses the initial noise batch for a local coupling test only if it meets the probe tracking tolerance. It measures both returns afresh. A one-nanosecond allowance handles clock roundoff at encoder window boundaries. The default feed stays at 1,400 mm/min.

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 2023.4 | 9.4% | 0.552 / 0.520 | 0.866 / 0.776 |
| HP3 stress | 2241.8 | 2167.6 | 3.3% | 0.667 / 0.457 | 1.554 / 3.945 |
| HP4 | 2243.5 | 2120.9 | 5.5% | 0.590 / 0.600 | 0.388 / 0.394 |
| HP5 | 1583.7 | 1494.1 | 5.7% | 0.590 / 0.560 | 0.915 / 0.812 |
| Reeved HP5 | 1691.3 | 1573.9 | 6.9% | 0.470 / 0.470 | 0.206 / 0.208 |
| Reeved HP5 stress | 1673.4 | 1553.7 | 7.2% | 1.744 / 1.604 | 0.999 / 0.600 |

Combined time fell from 11,668.1 to 10,933.5 seconds (6.3%).

## Where the default spends time

The [log breakdown](phases.py) counts 1,587.8 seconds before the first sweep, 7,547.1 seconds in successful sweeps, 389.9 seconds in rejected attempts and 1,408.8 seconds outside those spans. Each sweep starts at the logged sweep heading and includes positioning, pullout, settling and sampling. Successful spans end at the collection message. Rejected spans include recovery through the rejection message. The remaining time includes returns between sweeps and the final return. Log times are rounded.

Half the original budget is 5,834.1 seconds. Even eliminating all setup, rejections and time between sweeps would still leave successful sweeps 1,713 seconds over budget. At unchanged overhead, successful sweeps would have to shrink by 68%. The next useful test is whether the same movement can supply both the initial geometry and a force profile. The profile currently depends on that geometry, so a trial would need to validate the measured force range afterwards and repeat the path when support is insufficient.

## Separate speed for returning to the origin

At `e853ea04`, `--collector-args --return-feed 8400` changes the planned coordinated return on RRF. This includes successful tuning, sizing, between-sweep and final returns. It leaves positioning and measurement speed unchanged. Corrections, sequential fallback, slip recovery, immediate rejection recovery and failed tuning cleanup use the original feed. The requested speed is for the fastest motor. The earlier returns-only experiment below applied the higher speed to every return, including recovery.

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 1815.7 | 18.7% | 0.552 / 0.490 | 0.866 / 0.670 |
| HP3 stress | 2241.8 | 1971.6 | 12.1% | 0.667 / 0.393 | 1.554 / 4.423 |
| HP4 | 2243.5 | 1871.4 | 16.6% | 0.590 / 0.610 | 0.388 / 0.262 |
| HP5 | 1583.7 | 1287.3 | 18.7% | 0.590 / 0.570 | 0.915 / 0.779 |
| Reeved HP5 | 1691.3 | 1351.9 | 20.1% | 0.470 / 0.440 | 0.206 / 0.203 |
| Reeved HP5 stress | 1673.4 | 1367.5 | 18.3% | 1.744 / 2.324 | 0.999 / 1.002 |

Combined time fell from 11,668.1 to 9,665.4 seconds (17.2%).

The stressed reeved HP5 wrote settings with a 2.324 mm error, above the [benchmark](../../../autocal/tools/autocal_benchmark.py) convergence threshold of 2 mm. The controller cannot see that error on hardware. Faster returns remain opt-in. The 8,400 mm/min trial speed should not be used as a default.

## Why stressed HP3 deserves a closer look

The same stressed scene, engine and firmware were used throughout. All these runs saved settings.

| Change | Seconds | Error (mm) | Split (mm) |
| --- | ---: | ---: | ---: |
| Control | 2241.8 | 0.667 | 1.554 |
| Skip duplicate preload only | 2218.3 | 0.953 | 0.593 |
| Skip preload and reuse probe baseline | 2216.8 | 0.953 | 0.612 |
| Correct clock rounding only | 2185.7 | 0.407 | 4.171 |
| All three changes | 2167.6 | 0.457 | 3.945 |
| All three and prefer different held lines | 2209.2 | 1.235 | 3.665 |
| All three and faster planned returns | 1971.6 | 0.393 | 4.423 |
| Faster planned returns and different held lines with all three changes | 1983.7 | 0.953 | 3.202 |

Correcting clock rounding alone reproduced the larger split. Dropping that correction reduced disagreement but more than doubled the full fit error compared with all three changes. The default retains the correction because the window has elapsed and the full fit was more accurate here. This leaves an unresolved sensitivity to which samples are used. A split tests sensitivity within a recording. Repeated calibrations would be needed to measure run-to-run variation.

The three accepted force profiles held the same lines in the default stressed HP3 recording. A planner experiment preferred a different set of held lines on the third profile when the first two matched. It reduced disagreement slightly at the default feed but increased both elapsed time and error. The planner is unchanged.

## Earlier endpoint and faster travel

The first pilot used 8,400 mm/min and ended the search for an endpoint after three polls below 35% of peak drive speed, subject to direction and travel checks. It then held and settled the drive before using the observed interval. The pilot log reuses the travel-time-limit message for this early stop. No measurement was taken on that signal alone.

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 1008.5 | 54.9% | 0.552 / 0.910 | 0.866 / 2.036 |
| HP3 stress | 2241.8 | 1029.9 | No write | 0.667 / — | 1.554 / — |
| HP4 | 2243.5 | 1275.8 | 43.1% | 0.590 / 2.650 | 0.388 / 1.489 |
| HP5 | 1583.7 | 826.7 | 47.8% | 0.590 / 2.440 | 0.915 / 0.383 |
| Reeved HP5 | 1691.3 | 816.8 | 51.7% | 0.470 / 3.080 | 0.206 / 0.173 |
| Changed HP3 | 1935.8 | 848.2 | No write | 0.405 / — | 0.962 / — |

Two runs exhausted their initial geometry attempts. Their logs show repeated rejections after local coupling checks failed. The reeved HP5 estimate was especially misleading. Its two alternating fits agreed within 0.17 mm yet the saved coordinates missed by 3.08 mm.

## Wider arcs and fewer retries

The second pilot kept 8,400 mm/min and waited for speed to fall below 18% of a peak sustained over two polls. It used a smaller last step near the initial rewind threshold. On later unpaired paths it tried the first point farther inside the measured interval if there was little rewind, checking the force and coupling again there. It changed which initial path moved the upper line and halved that initial upper-line excursion on four-anchor machines.

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 928.5 | 58.4% | 0.552 / 0.850 | 0.866 / 0.452 |
| HP4 | 2243.5 | 930.7 | 58.5% | 0.590 / 1.940 | 0.388 / 1.765 |
| HP5 | 1583.7 | 845.1 | 46.6% | 0.590 / 1.890 | 0.915 / 0.587 |
| Reeved HP5 | 1691.3 | 930.9 | 45.0% | 0.470 / 2.390 | 0.206 / 1.107 |

Combined time fell from 7,752.9 to 3,635.2 seconds (53.1%).

All four stock machines saved settings. Only HP3 and HP4 halved their individual times. All four had larger errors. The two five-anchor machines needed an extra profiled path. This pilot was not advanced to stress trials.

## Slower measurement moves

A third pilot capped measurement moves at 3,600 mm/min, retaining 8,400 mm/min for positioning and returns. It used half the observed drive excursion from force tuning for the initial step instead of a separate size search. It restored the third path as the height change on HP5. These changes were tested together, so this comparison cannot isolate any one of them.

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 885.7 | 60.4% | 0.552 / 0.820 | 0.866 / 0.457 |
| HP5 | 1583.7 | 848.7 | 46.4% | 0.590 / 2.290 | 0.915 / 0.767 |

Combined time fell from 3,818.1 to 1,734.4 seconds (54.6%).

## Separating speed from path selection

The following two tests use the same stock HP3 and HP5 controls. First, the collector from the pull request uses only the higher feed. Then the second pilot uses its altered paths at the original 1,400 mm/min.

### Faster moves throughout

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 1367.5 | 38.8% | 0.552 / 0.722 | 0.866 / 0.945 |
| HP5 | 1583.7 | 1001.0 | 36.8% | 0.590 / 1.510 | 0.915 / 0.502 |

Combined time fell from 3,818.1 to 2,368.5 seconds (38.0%).

### Changed paths at the original speed

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 1049.7 | No write | 0.552 / — | 0.866 / — |
| HP5 | 1583.7 | 1792.8 | -13.2% | 0.590 / 0.320 | 0.915 / 0.283 |

HP3 stopped because a spool probe could not restore the drive. HP5 needed seven profiled paths.

### Faster positioning and returns

The next tests keep the original paths and 1,400 mm/min during measurements. First, both positioning and returns request 8,400 mm/min.

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 1575.9 | 29.5% | 0.552 / 0.392 | 0.866 / 0.939 |
| HP5 | 1583.7 | 1148.0 | 27.5% | 0.590 / 1.490 | 0.915 / 0.298 |

Combined time fell from 3,818.1 to 2,723.8 seconds (28.7%).

### Faster positioning only

Only the moves that place the held lines before each sweep request 8,400 mm/min.

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 1821.4 | 18.5% | 0.552 / 0.372 | 0.866 / 0.654 |
| HP5 | 1583.7 | 1355.3 | 14.4% | 0.590 / 1.470 | 0.915 / 0.319 |

Combined time fell from 3,818.1 to 3,176.7 seconds (16.8%).

### Faster returns only

Here the higher feed is used on returns to the origin, including those after tuning. The controller normalizes coordinated returns for the fastest axis as usual.

| Case | Seconds before | Seconds after | Time saved | Error before / after (mm) | Split before / after (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 2234.4 | 1785.2 | 20.1% | 0.552 / 0.490 | 0.866 / 0.275 |
| HP5 | 1583.7 | 1287.3 | 18.7% | 0.590 / 0.570 | 0.915 / 0.779 |

Combined time fell from 3,818.1 to 3,072.5 seconds (19.5%).

An initial HP3 positioning-and-return trial stopped at service startup with HTTP 400 before the simulation clock was available. The comparison uses its fresh rerun.

## Reproduction

The [scored rows](evidence/readbacks.jsonl) include the scene, firmware and engine hashes. The [archive](evidence/runs.tar.xz) contains results, truth, recordings, logs, state markers and simulator manifests. The [scorer](audit.py) checks permanent writes, compares the readback and repeats the split calculation. Run it on Colab from the repository root with the simulation environment.

```sh
study=research/output/session-2026-12-13-autocal-machine-time
(cd "$study/evidence" && sha256sum --check sha256.txt)
mkdir -p output/machine-time-audit
tar -xJf "$study/evidence/runs.tar.xz" -C output/machine-time-audit
.venv/bin/python "$study/phases.py" output/machine-time-audit/current
PYTHONPATH=. OPENBLAS_NUM_THREADS=1 .venv/bin/python "$study/audit.py" output/machine-time-audit/*
```

For fresh runs use the [trial launcher](../session-2026-12-13-joint-default/run.py) and the arguments from each scored row. The first two positional arguments are the output group and case. The controls use `afb32c69`. Changed HP4 has a control only and is excluded from paired totals. The option and optdiv groups use `e853ea04`. All other experimental groups start at `8f586fc6`. The current and feed groups use that code unchanged. Apply each research patch independently with `xzcat FILE | git apply` at the indicated revision. The preload, noeps and epsilon groups use their namesake patches to isolate preload alone, both collection changes without clock correction, and clock correction alone. Both diverse and optdiv use `diverse.patch.xz`. The rapid group uses `rapid.patch.xz` with `TRIAL_RATIO=.35`. The adapt and arcs groups use `adapt.patch.xz`. The transit, position and returns groups use the patch with the corresponding name. The mid group uses `mid.patch.xz`. The position, transit, returns and mid pilots changed speeds internally. Read their patches and commands together. The mid collector logged the requested feed for the whole sweep even though it capped measurement moves internally. These patches document the trials and are excluded from normal collection.
