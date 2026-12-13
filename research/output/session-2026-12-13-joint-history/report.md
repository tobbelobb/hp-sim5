# Why the reeved HP5 calibration missed the top anchor

The [earlier study](../session-2026-12-12-autocal-design/report.md) reported two different reeved HP5 challenges. The reserved scene (`blind3`) saved a solution with 1.48 mm maximum coordinate error. The **stress** scene exhausted eight attempts. Its last proposal put the top anchor 5.75 mm too low. In a new closed-loop simulation, the revised joint fit saved a calibration after six profiled paths and 60 settled poses. The largest saved coordinate error was **0.606 mm**, including a top height error of −0.584 mm. The dense control in the earlier study took 180 poses and reached 1.46 mm.

## Why more observations did so little

The failed fit reported only 0.40 mm local uncertainty at 72 poses. Fitting the wrong model more precisely hid a substantial error. Dropping each path exposed a pattern. Paths 1 and 10 were the only paths with A and I held fixed, and their omitted median range-vector errors were 0.182 and 0.195 mm. Every other path was below 0.085 mm. See the last fit in the [original joint recordings](../session-2026-12-12-autocal-design/evidence/joint.tar.xz). The 0.15 mm limit correctly blocked a write.

A new measurement of cable length constrains geometry, stretch and stored line together. After removing the unknown 3D position, even five independent ranges supply just two scalar constraints. An error that follows an entire path can resemble a displacement of an anchor. Reversing travel or sampling the same arc more densely need not reverse that error.

The [DaRUS and drum study](../session-copacabana-planea/autocal-handoff.md) helped separate the mechanisms. Pull at a winch can differ from pull at the platform. Tension at winding affects payout later. Extension of the free span is another effect. The industrial rope coefficients and instrument readings do not transfer directly to a Hangprinter. We used those distinctions to design the fit. There was no hardware calibration trial in this study.

### A load cycle can leave a range change

Suppose a two metre free span gains 0.001 delayed strain. That adds 2 mm. If the span shortens to one metre before the same strain recovers, the recovery subtracts only 1 mm. A model using only the final strain misses the remaining millimetre. At fixed span the two changes cancel. This is a first-order consequence of [the simulator's active-span update](../../../src/wasm/cable_solver/src/engine.rs#L3275). The real line may behave differently.

The [estimator](../../../autocal/closure_history.py) accumulates `sum(L × Δq)` per direction. The trace starts with zero delayed strain. At each encoder interval, `q` approaches the estimated strand strain `F / (U N EA)` exponentially. Loading takes 0.25 s and recovery 60 s. Here `F` is the direction command or the held-line estimate from the checked geometry, bounded by the configured limit X. Unresolved loads before the first estimate contribute zero. In direction units, `L` is the home span plus encoder travel and `Y/U`. The update averages two separate histories using respectively the opening and closing values of each interval. This approximates unresolved event timing. Each prediction stops at the observation even when later trace rows are available.

Pullouts, returns, pauses and rejected moves can affect the next observation. This calculation reuses the recorded trace with winding geometry frozen at the checked seed. Drum storage keeps its existing rule. Missing times, incompatible session clocks or missing limits disable the delayed term. The fit also uses sine and cosine of motor angle times `J/4`, when available. The two coefficients per motor allow an arbitrary encoder zero. Each acts through the full projected response to a command error on that motor, including the other cables.

### Hold the measurements fixed

Each row below uses the same first 60 poses of the original stress recording. Error is the worst absolute anchor coordinate before rounding. Omitted error is the largest median range-vector discrepancy over paths. The checks use the same thresholds for all six models.

| Effects available beyond the earlier fit | Error mm | Omitted mm | Decision |
| --- | ---: | ---: | --- |
| None | 6.219 | 0.193 | Refuse |
| Motor phase | 6.196 | 0.172 | Refuse |
| Peak strain and phase | 6.196 | 0.172 | Refuse |
| Current length times delayed strain and phase | 4.539 | 0.171 | Refuse |
| Sum of length-weighted strain changes | 1.397 | 0.112 | Accept |
| Sum and phase | 0.605 | 0.075 | Accept |

The phase terms alone reduced the root mean square range error from 0.067 to 0.050 mm with almost no improvement in geometry. With history they helped. At 72 poses the combined result was 0.766 mm. Halving or doubling recovery time gave 1.427 or 0.861 mm at 60 poses. All three passed. At 120 s the omitted error was slightly smaller than at 60 s despite worse geometry. Choosing the most accurate time constant from a single calibration remains difficult. [Model comparisons](evidence/ablation.jsonl) and [time and length tests](evidence/sensitivity.jsonl)

## Preventing an extra fit term from excusing bad data

The earlier effective extension multiplier and the new delayed amplitude each have a prior width of 0.35. Delayed amplitude starts at zero. Each phase coefficient has width 0.5 times the tuned middle force. We kept the correlated residual command uncertainty of 0.25 times that force and the 0.02 mm range noise floor. These are engineering choices.

The first version accepted two of 120 sustained shifts on static data, both late negative shifts. It also passed only 23 of 30 clean scenes. This motivated two restrictions. First, compare the local Gaussian density at zero for the extra terms before and after the fit. If `bᵀ V⁻¹ b + log det(V) ≤ log det(Vprior)`, drop the group and refit. Here `V` is the marginal covariance of the optional estimates `b`, including the uncertainty in geometry. This penalizes the number of well-constrained directions spent fitting noise. Second, if the retained amplitude would be negative, remove it and reconsider the remaining phase model. This approximation freezes the robust weights. It is not a calibrated probability of safety.

Model selection precedes the path checks. The local deletion calculation refits the retained coefficients alongside geometry with fixed weights, model choice and history. Unregularized geometry and home intercepts must retain rank. The limits on uncertainty, shift, residuals, inlier fraction and extension are unchanged. Only M669 can be applied. Fixed encoder conversion requires zero spool buildup. Collection rejects overrides before motion. No new observations enter [ordinary calibration](../../../physics/autocal_observation.md).

## Closed-loop results

The earlier joint method saved **15/18** calibrations. The revised method saved **18/18**. Among the 15 scenes with two saves, the median of each arm's largest absolute coordinate errors fell from **1.398 to 0.670 mm** and the worst fell from **2.983 to 1.563 mm**. Twelve improved. Nominal HP3, nominal reeved HP5 and case 8 worsened by 0.008, 0.160 and 0.143 mm respectively. There is no uniform accuracy guarantee. In particular, a 1 mm local uncertainty limit does not imply a 1 mm bound on absolute error.

Across all attempts the two arms took 932 and 884 settled measurements and 601.5 and 558.3 simulated minutes. Stressed HP3 needed three more paths, trading 11.5 minutes for a much smaller error. The first ten scenes alone went from nine to ten saves and from 510 to 492 poses. Their worst saved coordinate error fell from 2.492 to 1.116 mm.

Error uses the largest absolute coordinate difference across all anchors after transforming the saved M669 readback and the true scene to the same convention frame. A refusal has no saved error. Poses are settled samples including partial rejected paths. Simulated minutes include tuning, travel, settling, failed acquisitions and saving. Each pair lists earlier → revised.

| Case | Earlier mm | Revised mm | Poses | Machine min |
| --- | ---: | ---: | ---: | ---: |
| HP3 | 0.542 | 0.550 | 48 → 48 | 32.9 → 32.9 |
| HP3 stress | 2.312 | 0.465 | 48 → 66 | 32.5 → 44.0 |
| HP4 | 0.840 | 0.670 | 48 → 48 | 36.0 → 36.0 |
| HP5 | 0.600 | 0.460 | 42 → 42 | 25.4 → 25.4 |
| HP5r | 0.300 | 0.460 | 42 → 42 | 25.9 → 25.9 |
| HP5r stress | refused | 0.606 | 72 → 60 | 41.1 → 35.0 |
| 0 · HP3 | 2.492 | 0.748 | 48 → 48 | 32.6 → 32.6 |
| 1 · HP4 | 1.398 | 0.686 | 48 → 48 | 29.3 → 29.3 |
| 2 · HP5 | 0.742 | 0.577 | 60 → 42 | 34.0 → 25.4 |
| 3 · HP5r | 1.484 | 1.116 | 54 → 48 | 27.8 → 25.1 |
| 4 · HP3 | refused | 1.136 | 58 → 52 | 47.7 → 38.3 |
| 5 · HP4 | 1.154 | 0.848 | 59 → 50 | 43.7 → 33.8 |
| 6 · HP5 | 2.219 | 1.012 | 60 → 48 | 34.4 → 28.4 |
| 7 · HP5r | 1.974 | 0.622 | 54 → 48 | 30.1 → 27.5 |
| 8 · HP5r | 0.462 | 0.605 | 42 → 42 | 27.4 → 27.4 |
| 9 · HP5r | 1.500 | 1.090 | 48 → 48 | 25.2 → 25.2 |
| 10 · HP3 | 2.983 | 1.563 | 48 → 48 | 31.4 → 31.4 |
| 11 · HP4 | refused | 0.451 | 53 → 56 | 43.9 → 34.6 |

**Evidence boundaries.** The first six benchmarks and cases 0–3 use [the archived scores](../session-2026-12-12-autocal-design/evidence/closed_loop.json) for the earlier results. Their scenes and native engine hashes match the new runs, but the rebuilt RRF binary hash differs. These ten were development data, including the four originally reserved scenes. Cases 4–11 pair new headless runs of the base revision and candidate with identical scene, RRF and physics binaries within each pair. The six cases 4–9 exposed a planner failure and informed a revision. Only cases 10 and 11 were run after that change as fresh comparisons. They use new disturbance and machine seeds but repeat the horizontal displacement draws of cases 0 and 1 because the original trial helper takes the last digit of the name. There is one trial per variant and scene. The aggregate measures this suite and mixes development and evaluation.

For the first 16 cases the early history implementation ran closed loop. Its estimator lacked the two restrictions described above. Only cases 4 and 5 encountered acquisition rejections. We reran both with the restrictions and the revised planner. Cases 10 and 11 used those revisions from the start. The table uses the revised planner wherever it could change a choice. The [final replay](evidence/verified.jsonl) checked all 28 new firmware outcomes, including the eight controls and two superseded attempts. For all 20 candidate recordings the final estimator reproduced the first accepted path count and exact rounded command or the refusal. The replay stops at the first acceptance on the recorded paths. It does not simulate alternative acquisitions.

A review found that the delayed-strain term was read at the last stored encoder row. The trace skips reads while the machine is still, so a settled measurement can come up to about 2 s later. The fit now holds the load from that row until the middle of the measurement's sampling window. A [replay of the same recordings](evidence/timing-replay.jsonl) with this fix made the same accept or refuse decision at the same path count in all 20 candidate recordings. Saved anchors moved by at most 0.06 mm. Worst-coordinate errors changed by −0.02 to +0.03 mm. The closed-loop results above predate this fix.

### A second failure had a different cause

Case 4 rejected five of eight proposed paths at the same upper line change of −1359.4 mm. Changing the other fixed line kept asking for insufficient coupled travel. Both earlier fits exhausted their budget. The first history fit had only three usable profiled paths left and missed both deletion limits (2.39 mm shift and 0.186 mm omitted error).

The [planner](../../../autocal/design.py) now bisects the gap between a failed extreme and the nearest measured limit across all lower line choices. A rejection inside the measured range leaves the bounds alone. It still checks feasibility and ranks candidates by geometric information. This is a conservative search rule. A single failure need not prove that every orientation at that length would fail.

Case 4 then lost just two attempts and passed after five. Case 5 had already passed at 0.828 mm with the first history fit. Retrying under the general planner reduced its rejected paths from three to one and time from 40.0 to 33.8 minutes, with a small increase to 0.848 mm. In the later case 11, the base method rejected six paths and never reached the three needed for validation. The revision rejected one, measured three and saved a 0.451 mm result.

Case 9 had zero configured delayed strain but the revised model still estimated a small positive coefficient (0.028). The coefficient can absorb other effects. It must not be interpreted as measured rope hysteresis.

## Faults and uncertainty

The [independent static generator](../session-2026-12-12-autocal-design/challenge.py) creates four-line machines with perturbed geometry, mass, reeving, gains, stiffness and noise. We used its taut cases and added a deliberately sparse synthetic clock, step counts and force limits so the new features could run even though these fixtures have no true memory or motor ripple. Of 32 seeds, 12006 and 12031 could not generate the required poses. They are excluded for all faults.

| Injected error | Accepted without the two restrictions | Accepted with them | Median / worst accepted error, mm |
| --- | ---: | ---: | ---: |
| None | 23/30 | 27/30 | 0.53 / 1.43 |
| One 3 mm glitch | 23/30 | 26/30 | 0.64 / 1.33 |
| ±0.5 mm on last four or last two paths | 2/120 | 0/120 | – |
| All scales 1% high | 23/30 | 27/30 | 19.04 / 29.89 |

Compare the [first fit](evidence/unguarded-static.jsonl) and [restricted fit](evidence/static.jsonl) on the full recordings. The earlier study had the same acceptance counts as the restricted fit on its original static fixtures. A common length factor is almost interchangeable with the scale of the entire machine. More encoder-only paths cannot establish absolute scale. Independently check radius, gearing and reeving.

We also shifted the primary sensing encoder by ±0.5 mm on both legs of the last two profiled paths at each of 20 recorded stopping opportunities. We altered the range snapshots and recomputed phase, keeping the winding trace fixed. Earlier joint fits accepted 4/40 corrupted inputs, reaching 4.86 mm error. The revised fit accepted 0/40. These are overlapping prefixes with a fault injected at each evaluation. They do not model a progressive drift that affects both collection and winding. [First fit](evidence/unguarded-ablation.jsonl) and [restricted fit](evidence/ablation.jsonl).

## Reproduction

Use the [portable simulation runner](../../../human_docs/simulation-infrastructure.md) for the full experiments. The [environment and source map](provenance.json) identifies the base commit and each independent source patch. The patches cover production code and apply separately to a clean base with `xz -dc PATCH | git apply`. The [recordings](evidence/runs.tar.xz) include the scoring truth, scene inputs for perturbed machines, fit logs, journal counts, paired datasets, state markers and firmware manifests. Nominal scenes come from the base revision. See [checksums](evidence/sha256.txt).

Use the study scripts from this revision with the repo root as working directory. All remote trials used the runner's Python with a single BLAS thread per trial. These examples use the repository interpreter. The [trial driver](../session-2026-12-12-autocal-design/trial.py) launches a fresh headless calibration, waits for exit, then checks the firmware readback against the scene. The [new scene definitions](holdout.py) set seeds, disturbances and recovery times. Simulator truth enters scoring only.

```sh
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
s=research/output/session-2026-12-13-joint-history
p=research/output/session-2026-12-12-autocal-design
root=output/history-replay
mkdir -p "$root"
tar -xJf "$s/evidence/runs.tar.xz" -C "$root"
tar -xJf "$p/evidence/joint.tar.xz" -C "$root"
.venv/bin/python "$s/verify.py" "$root"/{original,history,bracket,prior,fresh} > "$root/verified.jsonl"
.venv/bin/python "$s/replay.py" "$root"/{candidate,reserve} > "$root/ablation.jsonl"
.venv/bin/python "$s/sensitivity.py" "$root/candidate" > "$root/sensitivity.jsonl"
.venv/bin/python "$s/static.py" > "$root/static.jsonl"
.venv/bin/python "$s/compare.py"
```

[Verification](verify.py) rescores the firmware saves in all new runs and replays the candidate decisions from the third profiled path up to first acceptance. [Comparison](compare.py) reads the archived results, checks pair identities and prints the table and totals. CPU timings vary. The two unguarded studies use the history patch. The restricted ablation and static runs use the supported patch. Sensitivity and verification use the final patch before the timing fix. The timing replay uses the current code.

For new measurements use a new output directory per arm. Pass an absolute path for `s` if testing a base tree without the new research scripts.

```sh
.venv/bin/python "$s/holdout.py" runs/test hangprinter_5_pulley_reduced_hyst_stickslip --joint-sweeps
.venv/bin/python "$s/holdout.py" runs/test blind11 --joint-sweeps
```

Use the six benchmark names and `blind0` through `blind9` for `history`, the unmodified base for `original` (4–9) and `prior` (10–11), and the planner patch for `bracket` (4–5) and `fresh` (10–11). The new runs used the default eight attempts, patience eight and a 4.5 million physics step cap. Each previous scene and all settings are defined in the trial driver or the benchmark registry. The original ten recordings are from the earlier study and are preserved with its source patches.

## What would change the recommendation

Keep the joint method opt-in. The same candidate should be tested on additional unseen builds with unsynchronized starts, long pauses, traction changes and differential radius errors. For hardware, measure scale independently, then compare the firmware result against surveyed anchors and a separate set of paths. A repeatable reduction in worst error and comparable completion on those trials would support changing the default. The present results do not resolve the [older HP3 pullout discrepancy](../../../physics/work_packages/M8-X3.md#hp3-stress-calibration).
