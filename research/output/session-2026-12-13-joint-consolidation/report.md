# Joint calibration on dense recordings

The number of readings per direction can change without changing the estimator. A profiled recording can also supply its own geometry seed. A separate constant-force file is useful only when the completion marker binds it to the recording. The replay checks the encoder scale, machine setup and winding history before combining files.

The [hardware observation contract](../../../physics/autocal_observation.md) is unchanged. Calibration sees recorded encoder observations, commanded forces and permitted configuration. Benchmark truth, simulator instrumentation and the synthetic event labels stay outside the fit. There were no new physical machine trials or firmware writes in this study.

## Checks against archived firmware settings

The [earlier study](../session-2026-12-13-joint-default/report.md) contains [40 outcomes](audit.json). The [audit](../session-2026-12-13-joint-default/verify.py) reproduced all 30 successful joint command sequences exactly, including optional material commands. It checked the four historical remeasurement readbacks separately. The six remaining manifests recorded no application. The audit inspects those failures without rerunning their collection or claiming the new estimator would fail in the same way.

## Four earlier remeasurement runs

[Replay](recheck.py) fits each complete recording through the ordinary CLI in research replay mode. It uses both the rough file and the profiled sweeps, including any collected after the originally selected iteration. The metric is the largest absolute coordinate error in the benchmark frame. The original values come from saved firmware readback. The new values use rounded M669 commands that passed validation. This compares two uses of the same acquisition, without a new readback or a claim about closed-loop collection time.

| Machine | Saved mm | Joint replay mm | Change in error mm |
|---|---:|---:|---:|
| HP3 | 1.144 | 0.505 | -0.640 |
| HP4 | 1.451 | 1.799 | +0.348 |
| HP5 | 2.143 | 0.716 | -1.427 |
| Reeved HP5 | 0.948 | 1.524 | +0.576 |

The joint replay improved HP3 and HP5. HP4 and reeved HP5 regressed. The largest error across the four runs fell, but a passed validation check does not guarantee a better absolute estimate on an individual machine. See the [rounded commands](dense-replay.json).

## Recorded disturbance benchmark

The [benchmark](../../../autocal/tools/robustness_benchmark.py) uses the original November 19 inputs and acceptance criteria. The metric here is the largest Euclidean distance of any anchor from its reference, in mm. Each cell gives the [previous point fit](baseline.json) followed by the [joint fit](joint.json). These errors use floating-point estimates and a different metric from the command comparison.

| Machine | Clean | Disturbed | 0.05 mm | 0.2 mm | 0.5 mm |
|---|---:|---:|---:|---:|---:|
| HP3 | 1.035 → 0.885 | 1.118 → 0.889 | 0.939 → 0.689 | 3.508 → 3.520 | 9.189 → 7.616 |
| HP4 | 0.692 → 0.396 | 0.738 → 0.386 | 1.316 → 0.917 | 4.664 → 4.286 | 11.230 → 10.918 |
| HP5 | 1.029 → 0.470 | 0.881 → 0.479 | 1.992 → 1.363 | 5.987 → 4.404 | 13.650 → 11.269 |
| Reeved HP5 | 1.594 → 1.066 | 1.391 → 0.842 | 3.134 → 1.643 | 6.722 → 7.390 | 19.418 → 19.344 |

The joint estimator passed all eight scored cases. It identified exactly 55 injected disturbances across four machines, met the machine error limits and rejected no points at 0.2 mm noise. The clean and disturbed errors fell on every machine. At 0.2 mm noise the largest regressions were on reeved HP5 and HP3. The 0.5 mm results show the limits of both fits. Ordinary noise rejection alone says little about accuracy.

The initial joint fit gave excessive influence to a few large errors. On the disturbed HP4 and HP5 recordings the maximum errors were 4.41 and 7.47 mm. The revised fit starts with bounded weights and waits three iterations before excluding isolated readings beyond ten times the median residual, with a 0.02 mm floor on the scale. It keeps whole-path failures visible and retains every point for winding history, prediction and inlier checks. Increasing the iteration cap from 20 to 55 allowed convergence on the noisy cases. The benchmark scores the estimator independently of write approval. Passing it cannot waive the 90% inlier requirement, omitted-path checks or any other write condition.

## Why some fits remain separate

* **Known buildup.** The joint estimator and vectorized spool search share the quadratic payout law. Joint planning and scalar spool inversion share its increasing inverse. The [two layered trials](../session-2026-12-13-joint-default/report.md) failed before a verified readback. Explicit joint analysis remains report-only for nonzero Q.
* **Unknown scale.** Altering the radius changes the absolute scale of the reconstructed machine. A low closure error cannot establish that scale. The radius and buildup searches retain their bounds, priors and scale search. Joint uncertainty remains conditional on configured gearing and radius.
* **Planar geometry.** The three-line Slideprinter has a free planar pose along each fixed-line sweep. The [diagnostic](triangle.py) eliminates pose and fits five coordinates, one global radius and a shared range intercept from the first six regression recordings. In dataset order the summed anchor distances plus summed circumference errors were 8.54, 97.79, 17.16, 4.52, 18.87 and 5.81 mm. The flexible-line case alone is worse than the [published ellipse range](../../../autocal/README.md). This simplified test does not show that all planar closure models must fail. It rules out this particular replacement.
* **Different observations and experiments.** Constant-force records lack the three profiled paths required by validation. Projected lengths, mesh scans, missing force or stiffness inputs, explicit reference fits and model ablations need separate treatment. Continuing a partially collected remeasurement run preserves its original acquisition policy. These are remaining dependencies of the specialized planning and stopping loop. A failed joint check never selects that loop.

## Planar regression check

A [one-pass fit](planar.py) of the complete `five_points_bigger_deltas` recording checks numerical parity with the previous revision. Rewriting the scalar payout as an expanded quadratic moved the proposed C coordinate by 1.32 mm. Substituting only the previous scalar calculation restored the result. The planar optimizer takes finite differences of those readings, so it retains the original order of operations. Both versions kept the initial radius of 30 mm, far from the 39.184 mm reference. The final fit reproduced the original rank of six, cost of 663742.54 and both M669 and M666 commands exactly. The short run tests reproducibility only. The one-step CLI replay on the initial prefix also stopped underconstrained in both versions without issuing commands.

## Production size and reproduction

The count covers 69 tracked Autocal Python files and the research job launcher. It excludes tests and tools. Against `75f4ee36`, production code fell from 34,136 to 32,266 lines. Across 25 changed files the patch removes 2,235 lines and adds 365, a net reduction of 1,870 lines (5.5%). These are physical lines including comments and blanks. Test deletions and research scripts do not contribute.

```sh
git diff --shortstat 75f4ee36 -- 'autocal/*.py' ':(exclude)autocal/tests/**' ':(exclude)autocal/tools/**' src/python/hp_sim5_research/autocal_jobs.py
```

The largest deletions are the standalone point command that assumed unobserved tensions, alternate planar objectives and duplicate optimizer dispatch. The standard path now uses the same fit for sparse and dense inputs. The remaining specialized point solver and planar spool pipeline still occupy production code.

Use the repository interpreter and one BLAS thread. Run cohorts on Colab. Extract the [input archive](../session-2026-12-13-joint-default/evidence/runs.tar.xz) into an empty working directory. With the repository root on PYTHONPATH, run the earlier verify.py against that directory and run recheck.py there. From the repository root run planar.py under each revision, then run triangle.py and `autocal/tools/robustness_benchmark.py joint.json`. The control used the benchmark driver from revision `75f4ee36` with its input root set to the extracted source tree. Its two-step point solver was unchanged. Each driver saves partial results after every case.
