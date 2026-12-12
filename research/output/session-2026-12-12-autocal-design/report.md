# Joint geometry from sparse force sweeps

## Question

How much of a calibration can be learned from the very first moves? The previous procedure tests initial constant-force paths and remeasures them with sensor force profiles. This study tests a single estimation problem spanning both kinds of paths. It uses only the [permitted hardware observations](../../../physics/autocal_observation.md).

## Paired headless results

**Keep the current default.** The joint method offers a large reduction in measurement count and controller computation. Accuracy and completion were mixed. Across all ten attempts the control saved ten solutions and the candidate saved nine. Both used the same scene, RRF binary, native physics engine, ordinary hardware observation contract and nominal command limits for a given case. The four reserved scenes were generated with separate seeds. The joint fit, movement pattern and thresholds were chosen before examining the reserved scores.

Each pair lists **control → joint**. Error is the largest absolute coordinate error in mm across all anchors after transforming the saved M669 readback and truth to the same convention frame. A pose is a settled measurement in the collector's point journal. The machine clock covers tuning, transit, settling, rejected acquisition and saving. It is simulated time. Neither time nor accuracy has been validated on hardware. Controller CPU measures the Python process. Tree CPU includes the collector, headless physics and firmware processes. CPU seconds differ from elapsed wall time on a shared VM.

| Case | Poses | Machine min | Controller CPU s | Tree CPU s | Error mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 200 → 48 | 48.5 → 32.9 | 81.9 → 8.2 | 298 → 152 | 0.30 → 0.54 |
| HP3 stress | 272 → 48 | 70.2 → 32.5 | 304.5 → 8.6 | 664 → 150 | 2.15 → 2.31 |
| HP4 | 200 → 48 | 51.9 → 36.0 | 87.0 → 7.9 | 515 → 302 | 0.71 → 0.84 |
| HP5 | 180 → 42 | 39.8 → 25.4 | 79.9 → 7.0 | 293 → 139 | 0.26 → 0.60 |
| Reeved HP5 | 180 → 42 | 40.6 → 25.9 | 326.6 → 6.7 | 760 → 272 | 0.50 → 0.30 |
| Reeved HP5 stress | 180 → 72 | 38.9 → 41.1 | 79.6 → 8.8 | 805 → 611 | 1.46 → refused |
| Reserved HP3 | 289 → 48 | 74.9 → 32.6 | 392.6 → 8.3 | 783 → 150 | 1.05 → 2.49 |
| Reserved HP4 | 240 → 48 | 64.9 → 29.3 | 184.3 → 8.3 | 991 → 362 | 2.24 → 1.40 |
| Reserved HP5 | 198 → 60 | 43.1 → 34.0 | 103.1 → 8.6 | 341 → 188 | 1.54 → 0.74 |
| Reserved reeved HP5 | 180 → 54 | 35.1 → 27.8 | 222.0 → 8.2 | 816 → 434 | 1.26 → 1.48 |

* On the nine completed pairs, the median paired ratios were 4.29× fewer poses, 1.57× faster on the machine clock, 22.1× less Python CPU and 2.10× less whole-tree CPU. Three cases reached 5× fewer poses. Startup tuning and pullouts consume much of the remaining machine time.
* Median worst-coordinate error across the nine changed from 1.05 to 0.84 mm. Mean error rose from 1.11 to 1.19 mm, the worst case rose from 2.24 to 2.49 mm, and six of nine pairs got worse. On the four reserved geometries mean error was 1.52 → 1.53 mm. The small, mixed sample does not establish an accuracy improvement.
* Including the refusal, all attempts cost 2,119 → 510 poses, 30,477 → 19,061 simulated seconds, 1,861 → 81 controller CPU seconds and 6,265 → 2,761 process-tree CPU seconds. These totals count different numbers of successes. Individual wall times, point counts, commands, binary and scene hashes, signed errors and refusal diagnostics are in the [scored results](evidence/closed_loop.json).
* The reeved stress case reached 72 poses. The local standard deviation was 0.40 mm and the shift after omitting a path was 1.25 mm. The largest median omitted error remained at 0.195 mm. Autocal withheld the 5.75 mm error solution. The control had already saved a 1.46 mm solution in less machine time. The rejection avoided a bad write at the cost of a failed calibration. The HP3 stress case still exceeded 2 mm. The HP3 acquisition regression remains open.

## Alternatives and limitations

A simpler sparse pilot kept the original startup motions, reduced density and added up to five new paths. At 48 points on HP3 stress the closure RMS was 0.039 mm and the worst anchor error was 3.51 mm. Omitting a path raised the median prediction error on that path to 0.268 mm. Training residual alone would have given misleading confidence.

A single-direction pilot traversed more of the modelled force-table support. Its final HP3 estimate reached 0.40 mm nominal and 2.22 mm stressed. This motion could go beyond the observed pullout interval. The shipped strategy keeps both directions inside the observed range. Moving the upper line earlier and trying just two samples per direction took five initial paths on HP3. This pilot recorded usable startup data but a missing exploration module prevented the later phase. Finite-difference HP5 pilots stopped early during long initial solves. None of these pilots contributed firmware scores.

Another closed-loop variant used the original startup pattern and two bin-centre readings per direction on the profiled paths. Nominal HP3 reached the measurement target with 36 poses but error rose to 1.44 mm. HP5 took 40 poses and reached 0.53 mm. Stressed HP3 exhausted its budget after 44 poses and one rejected path. It did not apply firmware settings. These are the `compact` rows in the results.

On development recordings we tried fixed nominal extension, effective extension, a retained peak-load term, a winding correction multiplier, additive force effects, combinations and motor harmonics. Extra terms often lowered residuals without consistently improving geometry. For example, electrical phase terms with a prior of half the tuned middle force and residual command noise of one tenth of that force improved HP3 from 0.54 to 0.30 mm, while HP4 went from 0.84 to 1.08 mm. Harmonic and storage corrections remain research alternatives. [Pilot results and model definitions](evidence/alternatives.json) preserve the comparisons.

The main limitations are one run per scene, no instrumented hardware validation, shared scale and winding assumptions, and linearized path deletion. The calibrated frame still assumes a translating effector. The model cannot separate force realization, rope elasticity and structural error from commands alone. An accuracy-first promotion would need better worst-case performance, comparable completion, independent dimensional checks and hardware trials. The 5–10× measurement target was not reached consistently.

## Estimator and measurement design

A settled pose with four measured distances in 3D supplies only one independent local closure constraint once the unknown effector position has been eliminated. Five measured distances supply two. Hundreds of accurate samples on a single upper-anchor sphere can still leave the top height almost unconstrained. On the baseline HP3 run the first three paths gave a local standard deviation of 56.7 mm for the weakest coordinate at a 0.5 mm assumed line error. Adding another height cut this to 10.4 mm.

1. Tune the forces and travel with the ordinary collector. Use a second upper-line length during startup. Keep both pullouts, tracking, preload, encoder quiet windows, half-turn reserve or local coupling checks, and return to origin. The early samples no longer both end at the centre. Later ones sample bin centres inside the intersection of observed travel and feasible force support.
2. Fit from two encoder-derived starts using the projected geometry derivatives. Solve rigid geometry first, then include elasticity, then estimate winding loads from the preliminary geometry and freeze that winding history. Independently difference the full range residual for the existing startup rank, spread and restart checks.
3. Score each feasible new path by the log determinant of the accumulated geometric information plus the worst log determinant after omitting one earlier path. Position directions are removed per pose, and the independent home-length intercepts remain nuisance coordinates. A small ridge is used only for ordering. This is a geometric approximation to the eventual measurements. The estimator also uses command uncertainty and the recorded missing ranges.
4. Fit all retained paths on the same encoder reference. At each pose let P remove the position directions, H describe how a change in each commanded force redistributes cable loads, and C be the span compliance. For B = P C H the range covariance is (0.02 mm)² I + (0.25 Fmid)² B Bᵀ. A soft L1 weight uses the norm of the whitened pose residual. This preserves the correlation between multiple measured cables. The noise floor and relative load spread are modeling assumptions.
5. The winding model, gravity and structural compliance stay on their configured basis. A single fitted multiplier corrects first-order elastic rope extension, with a Gaussian prior centred at one and width 0.35. Winch gain and elasticity can both change it. The range intercepts and this effective correction never authorize stiffness, spool or compliance writes.
6. Delete each path's contribution to the normal equations. Estimate the geometry shift and median omitted vector error by a local refit with weights and winding fixed. These checks are conditional. The data used to choose the paths and the rough seed remain shared. This is weaker than independent data collected after fitting.

The joint method requires three profiled paths, full geometric rank without the offset prior after each deletion, at least 90% of poses within five normalized units, and a scale factor in [0.45, 2.2]. At medium precision, the maximum local anchor standard deviation must be at most 1 mm, the largest omission estimate at most 3 mm in standard deviation and 2 mm in shift. Each path's median predicted range-vector error must stay within 0.15 mm. These engineering limits do not establish absolute accuracy. Budget exhaustion or failure leaves firmware unchanged.

## Independent static fault tests

[Static fixture generator](challenge.py) solves force balance independently on four lines. It varies anchor azimuth, height, radius, mass, reeving, guy length, effective force gain, stiffness and measurement noise. The estimator receives the resulting travel and commands. There is no spool storage, time dependence, simulated firmware or actual acquisition here.

The first fixed schedule (seeds 9600–9631) was feasible on only seven machines. Fourteen lacked an arc and eleven required a slack line. All seven clean cases passed. The second fixture (seeds 12000–12031) searches nearby fixed lengths for six positions per path with all cables taut under either sensor assignment. This uses truth to generate a physically possible *test input*. No pose or true geometry reaches the fit. Two machines still lacked the required paths. Each of the remaining 30 contributes nine paths, five initial and four profiled, with six points each. These comparisons evaluate the final fixed recording, including faults that might begin after an online system had already stopped.

| Fault on the second fixture | Accepted / feasible | Median worst coordinate error of accepted fits | Worst accepted |
| --- | ---: | ---: | ---: |
| No added fault | 27 / 30 | 0.53 mm | 1.43 mm |
| One 3 mm sensor error | 26 / 30 | 0.64 mm | 1.33 mm |
| ±0.5 mm sensor shift on all four or last two profiled paths | 0 / 120 | — | — |
| 1% high configured radius on every axis | 27 / 30 | 19.04 mm | 29.89 mm |

The 120 refusals include 66 nonconvergent fits and 54 failed validation checks. A common length error can rescale every anchor and pose together. This is a concrete counterexample to any absolute confidence claim. A trustworthy independent length scale remains necessary. The first and second [fixed](evidence/constraints.jsonl) and [taut](evidence/taut.jsonl) trial logs include all seeds and failures.

## Reproduction and data

The control was a clean checkout of `20ad2c0c5254e5d1194543675c3f9a38583dcbd8` on main after merges #203 and #204. The cloud CPU runtime used Python 3.13.18, NumPy 2.4.6, SciPy 1.16.3, Node 22.23.5 and one BLAS thread per trial. Use the repository's [portable runner](../../../human_docs/simulation-infrastructure.md) with a built native solver and RRF simulator. All full trials and cohort replays ran off the shared development machine. Elapsed wall time reflects contention between cases.

Use [trial.py](trial.py) from a separate results directory for each arm. The script starts a fresh headless controller, passes the machine and scene to the normal simulator, and scores only after the process exits. It uses patience 8, recording mode none and the repository's physics-step limit. With the script available at `$study` and the working directory at the source root, example commands for the respective revisions are

```sh
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python "$study/trial.py" runs/base1 hangprinter_3
.venv/bin/python "$study/trial.py" runs/candidate hangprinter_3 --joint-sweeps --max-steps 8
```

The other development keys are `hangprinter_4`, `hangprinter_5`, `hangprinter_5_pulley_reduced`, `hangprinter_3_hyst_stickslip` and `hangprinter_5_pulley_reduced_hyst_stickslip`. The two stress cases use the benchmark definitions. The reserved keys `blind0` to `blind3` follow the four nominal machines in order. The script draws independent offsets and stiffness with seeds 8231–8234, moves lower anchors in the horizontal plane by up to 180 mm per coordinate and changes top height by up to 220 mm with seeds 591–594. It changes cogging, friction, stiction, delayed elasticity and bearing loss. A first scene preparation attempt wrote invalid numeric literals for the reserved geometry. It produced no simulation time or scores. All four were rebuilt with ordinary floats and run on both arms.

The [measured source patch](evidence/measured.patch.xz) applies over the control revision with `xz -dc measured.patch.xz | git apply`. The logging module was corrected before the first joint path loaded it. This patch records the actual acquisition code, including that correction. The [compact comparison patch](evidence/compact.patch.xz) applies over that measured version for the two-point experiment, which used six profiled attempts. Use the shipping code for replay. It adds clearer diagnostics, recording and stop checks, a unilateral load derivative and an eight-attempt default. The final implementation reproduced each recorded joint decision and each applied anchor command from the saved prefixes. Command-only winding assumptions still apply.

The [control](evidence/controls.tar.xz), [joint](evidence/joint.tar.xz) and [compact](evidence/compact.tar.xz) archives contain the paired recordings, markers, truth for scoring, fit logs, point-journal counts and firmware manifests. [Checksums](evidence/sha256.txt) cover the evidence files. From the repository root, run the replay and the two static suites on the cloud runner with the current source. Use its Python interpreter if it differs from the local example.

```sh
study=research/output/session-2026-12-12-autocal-design
root=output/autocal-joint-replay
mkdir -p "$root"
for arm in controls joint compact
do
  tar -xJf "$study/evidence/$arm.tar.xz" -C "$root"
done
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python "$study/audit.py" "$root" base1 base2 candidate reserve compact
.venv/bin/python "$study/challenge.py" "$root/constraints.jsonl"
.venv/bin/python "$study/challenge.py" "$root/taut.jsonl" --taut
```

[Audit code](audit.py) checks matching simulator input hashes, scores the returned settings, and replays every recorded decision with the final solver. The extra command and encoder history in a prefix replay stays in chronological order. A point uses only the history up through that point. Fit times will differ across runtimes.
