# Time to empirical feedback

## Scope and method

This study measures waiting time from invocation to a complete comparison or a retrieved batch. GitHub only exposes workflow creation and job timestamps, so the CI clock starts at workflow creation and includes queueing. For a rerun the clock starts at the attempt start time. The workflow can finish later than the last test when it publishes history. Durations below are in seconds. [Machine-readable evidence](timings.json) includes revisions and attempt IDs.

The three bottlenecks differed. In CI, a single runner serialized live integration checks. Locally, the recorded fits and physics replays waited for one another. On a fresh Colab VM, compiling firmware twice dominated this two-job batch. No change was made to the estimator, observation boundary, physics step, simulators or scoring rules.

## Local verification

| Fresh check | Baseline | Candidate | Comparable series |
|---|---:|---:|---:|
| Recorded Autocal | 9.171 | 4.989 | 20 |
| All, warm Cargo artifacts | 14.167 | 10.496 | 40 |

Every recorded case, sag measurement and ISO 9283 observable matched exactly in its respective pair. To compare the raw evidence, take each candidate row in comparison order, project onto metric, series, value, fingerprint, status, protocol, context and exit_code (null for missing keys), then SHA-256 the UTF-8 bytes of Python's json.dumps with sort_keys=True. This excludes revision, attempt and wall-clock labels. Both comparisons completed successfully. The Wasm binary after rebuilding had SHA-256 0d2ad4ffc0b156d544929ad0d31e6d5a650a3418ed210f307817e54e69efd9da.

The combined check used to add 5.19 seconds for fits to 8.43 for physics. Overlap raised those times to 7.46 and 9.91 but reduced elapsed time. The standalone check splits alternating machines across two scorer processes. One serial invocation of the same fits took 7.57 seconds versus 5.19 inside the combined baseline, so load or warmup explains some of the standalone difference. These single observations do not establish stable speedup ratios. The initial combined run that recompiled Rust and Wasm took 26.588 seconds. It is excluded from the warm comparison.

Run each command at 4b7fba2e and d2d22554 with the same dependencies and pinned history. The combined baseline had only the two CI files from 70635871 edited. The runner was the shared 2-vCPU AMD EPYC Rome VPS, Python 3.14.4, NumPy 2.5.4, SciPy 1.18.1, Node 26.13.0 and Cargo 1.99.1. Use a warm Cargo target directory for the combined comparison.

```sh
time .venv/bin/python scripts/verify_change.py --suite recorded --base 4b7fba2e --history 102f3905
time .venv/bin/python scripts/verify_change.py --suite all --base 4b7fba2e --history 102f3905
```

## Hosted CI baseline

| First attempt | Through last test job | Through workflow completion | Slow checkout | Prepare RRF and native | HP5r smoke | Other slow tests |
|---|---:|---:|---:|---:|---:|---:|
| [Cold simulator cache](https://github.com/tobbelobb/hp-sim5/actions/runs/49641434510/attempts/1) | 664 | 664 | 56 | 90 | 54 | 362 |
| [Warm simulator cache](https://github.com/tobbelobb/hp-sim5/actions/runs/49643743028/attempts/1) | 637 | 778 | 98 | 26 | 50 | 364 |

These are different revisions. The cold branch ran six live benchmark machines, while warm main ran seven and published history. Neither workflow is a speedup comparison. The first slow job missed both pip and firmware caches, with 0 of 119 compiler hits. The second restored pip and hit 111 of 119 compiler entries. Its fast lane still missed the firmware cache. The warm checkout alone consumed 42 seconds more, absorbing much of the difference in build time. The slow job finished last in both runs. Main then spent another 138 seconds collecting results, including 53 seconds of checkout and 80 seconds publishing.

The new workflow assigns slow cases to separate runners and separates research and firmware tests from the other fast checks. Comparing pytest collection with the original command gave an exact multiset match of 61 + 1 + 18 cases. The separate HP5r smoke pair remains intact. In warm baseline logs, intervals between pytest completions totaled approximately 128, 122 and 112 seconds for those groups. The last group also owns the 50-second smoke step. These intervals help balance the assignments. They cannot predict queueing, contention, installation, or full workflow time. The three benchmark runners retain the existing selection, artifact uploads and per-host serial execution. A full push now has eight matrix jobs instead of four, increasing repeated setup and potential aggregate runner cost.

The sparse test checkout omitted 421 entries totaling 976,551,009 uncompressed bytes using the final exclusions at 895bdf06. Network transfer size was not measured. A disposable sparse checkout retained every research output and RRF CAN file plus both Klipper draw_squares fixtures. The machine catalog file check, registry validation and 55 dashboard tests passed. History collection now gets the same complete commit graph and sparse content as the benchmark lanes to avoid a second full history fetch.

A matched comparison is available for one job. On 9377aaa0 the [first Autocal B run](https://github.com/tobbelobb/hp-sim5/actions/runs/49641434510/job/152889117810) took 253 seconds in westus2. Its [rerun](https://github.com/tobbelobb/hp-sim5/actions/runs/49641434510/job/152897553823) took 214 seconds in eastus2. Both reported HP3 at 0.72 mm and 967.78 simulated seconds and HP5 at 0.56 mm and 742.04 simulated seconds. Preparation fell from 80 to 30 seconds with 0 versus 118 compiler hits out of 119. Benchmark and upload rose from 83 to 88 seconds. This is evidence for cache reuse on the earlier workflow.

To audit the CI inputs, query the GitHub Actions jobs endpoint for each **attempt** separately. Later attempts can list jobs reused from previous attempts. Use the job log's compiler statistics, checkout and step timestamps, actual selected machines and pytest counts. Compare a cold and warm run of the same head and full machine list. A green run that reused prior measurements cannot be compared to one that ran the live benchmarks.

## Matched branch trials

| Full branch run at a9af2023 | Through six benchmarks | Through all slow checks | Workflow elapsed | Sum of job durations |
|---|---:|---:|---:|---:|
| [Cold](https://github.com/tobbelobb/hp-sim5/actions/runs/49650340695/attempts/1) | 267 | 379 | 380 | 2,240 |
| [Warm](https://github.com/tobbelobb/hp-sim5/actions/runs/49650340695/attempts/2) | 218 | 262 | 267 | 1,750 |

Both runs passed. The first three time columns start at the attempt start and end at job or workflow completion, including queue and teardown. The last column sums start-to-end job seconds without billing rounding. The [cold](ci-1.json) and [warm](ci-2.json) logs summarized here include job IDs, regions, steps of at least three seconds, restored keys, compiler hits and reported benchmark results. Every runner missed npm and pip on the first attempt and restored them on the second. All seven compiling runners went from 0 to 118 hits out of 119 each.

All 82 slow test IDs and outcomes matched the earlier jobs, including the same optional viewer skip. The two attempts each ran 677 Jest tests, 516 fast Autocal tests, 526 passing research and service checks with three existing skips, and the same firmware checks. The six live benchmarks agreed exactly on the accuracy and simulated seconds printed in both attempts and on main. Neither branch attempt included the main-only stress run or publication. No main workflow speedup is inferred from that difference.

After the rerun, the first attempt's six artifact URLs returned HTTP 404. The cold versus warm comparison covers only the two fields printed in both logs. For a separate [full-precision comparison](benchmark-metrics.json), I checked the warm artifacts against main's published measurements at benchmark-history revision feaf54ea. Both sets passed verified_results in autocal.tools.benchmark_history. All six shared machines had matching runtime fingerprints and protocols, including settings, scorer and environment. Accuracy, convergence time and total simulated time agreed exactly. Four precision values differed, by at most 1.41 × 10⁻¹¹ mm. This comparison does not imply identical raw CI sweeps.

The cold critical path ended with Native collector and HP5r (375 seconds on the runner, including 98 for simulator preparation and 156 for live checks). Warm, Fast tests was last (260 seconds, including 144 in the test script), four seconds after the last live integration job finished. Runner variability matters even at a fixed commit. Autocal B preparation fell from 64 to 30 seconds, yet its two benchmark and upload steps rose from 60 to 95 and the job took 19 seconds longer overall. The cold-to-warm difference is not a controlled estimate of code performance.

For the same slow workload, the previous single runner needed 664 seconds cold and 637 warm from workflow start. The new groups all finished by 379 and 262 seconds respectively. The warm baseline and candidate used the same simulator sources. The cold baseline also predates #229. Summed warm live test time including the HP5r pair was 316 seconds versus 414 previously, so variation in execution speed contributes to the difference. Parallel scheduling lets the longest group take 108 seconds of test execution even with all 316 seconds of work retained. The tradeoff is repeated setup. The cold branch consumed 2,240 job seconds versus 1,806 in the historical six-machine branch run. The two observations do not isolate the cost of the new layout.

The first [trial](https://github.com/tobbelobb/hp-sim5/actions/runs/49649367887) failed. One runner received HTTP 403 while updating an unrelated Microsoft APT repository. The catalog check on another runner caught a missing Klipper serial file in the sparse checkout. A [restart](https://github.com/tobbelobb/hp-sim5/actions/runs/49650173106) was cancelled as soon as the second issue became known. Both attempts are excluded. The final workflow uses the signed Ubuntu sources when available and excludes only the large logo text exports under mcu_commands.

For the matched trials, the [only changes](isolated-caches.patch) to 562e1a0b on the temporary branch were isolated npm, pip and firmware cache keys. To repeat the measurement, apply that patch with a fresh prefix, push a test branch, wait for the full run, then rerun **all** jobs of that push. Including the modified workflow in npm's dependency hash isolates its cache too. Do not dispatch the workflow manually for this comparison because that selects only the stress case.

## Fresh Colab batch

| Revision | VM bootstrap | Remote batch | End to end | Jobs per hour at this batch size |
|---|---:|---:|---:|---:|
| 4b7fba2e | 236.50 | 316.02 | 583.13 | 12.35 |
| 830d4507 | 8.23 | 280.85 | 303.89 | 23.69 |

The baseline built the firmware in bootstrap, copied only the executable and then rebuilt it in the local CMake tree during the batch. The candidate runs just the latter build for ordinary Autocal and sweep specs. Both scheduler phases compiled 118 C++ objects in one worker and zero in its peer. The bootstrap log shows an additional completed RRF build only on the baseline. Both VMs shut down successfully.

The 228.27-second bootstrap difference accounts for most of the 279.24-second end-to-end difference. The second VM was also faster elsewhere. Physics service time per job was 65.5–65.6 seconds on the first and 53.9–54.0 seconds on the second. Bundle preparation took 15.27 versus 1.97 seconds, including any local portable addon preparation. Do not treat either difference as a measured solver or compression speedup. More paired trials would be needed to estimate variability.

All four jobs returned complete datasets with 20 points over 324,546 steps of 2 ms (649.092 simulated seconds each). The raw observations matched after the identity normalization below. Native addon, baked scene and firmware configuration hashes were identical. Firmware binaries had different digests and embedded build times. Firmware sources and submodule revisions were unchanged. The retained digests allow these differences to be audited.

The workload was two HP3 sweep collections launched together with two workers on a fresh two-CPU VM. Both used the native solver, one thread per experiment, default force tuning, five points per direction and two sweeps. Recording mode was none in both cases. This measures a short acquisition batch. It does not measure convergence, recording throughput or sustained throughput on a long-lived VM.

Use the [batch manifest](batch.json) with distinct experiment IDs and a fresh destination each time. The measured interval starts immediately before constructing the scheduler and calling run_batch, and ends after download, VM shutdown and local artifact storage. The CLI equivalent below also includes interpreter startup and summary output. Use the root virtual environment and initialized submodules at each revision.

```sh
time .venv/bin/python scripts/hp_sim5_run.py batch "$MANIFEST" --backend colab --no-high-mem --workers 2 --store "local://$DEST"
```

[Raw sweeps, specs and results](sweeps.tar.xz) include the complete hardware-v1 datasets. Run [compare.py](compare.py) with the repository Python to check their file hashes and compare every field after removing the wall timestamp, tuning date and session UUID. The script first checks every point's link to its spool trace. It retains simulated time, forces, command outcomes, acquisition decisions, raw encoder angles and winding history. A collection-only job does not apply parameters, so the Autocal-specific normal_completion flag is false. Check job status, point and step counts and the full observations. No additional simulator observations enter the fit.
