# Can NeDO ideas accelerate hp-sim5 without changing physics?

**Short answer (second, adversarial pass).** An optional coupled solve of all cable rows
(direct Newton/Schur step with a one-sided active set, no neural network) is **1.1–1.5× faster
per physics step on HP3/HP4 and 3–3.6× on HP5 at the 20 sweeps autocalibration uses**, when it is
restricted to the steps that pass a set of empirical acceptance checks (agreement with converged
production sweeps was measured, not proven) and everything else is handed back to the sweeps. In real closed-loop autocalibration
this became **about 1.3–1.4× less wall-clock per simulated second** (whole pipeline) with calibration outcomes that stay within the spread produced by perturbing the baseline's own numerics on HP3, HP4 and HP5, but not in a hysteresis/stick-slip scene, where one coupled run failed to converge. The first version of this report claimed 2.2–2.8×.
It is off by default and the default path is bit-identical to `main`. The reduction in scope is
the result: the larger gains reported earlier were measured with a looser, non-transactional design
that accepted many more steps, including ones where the production sweeps' own answer is ambiguous
or transient, and those states cannot be shown to be the *intended* discrete solution. What is established and what is not is separated in
[Evidence levels](#evidence-levels).

Sources: NeDO (https://zhoujingyu.com/nedo/, https://github.com/zhojyu/nedo,
https://github.com/newton-physics/newton-neural/pull/8). Only the project summary was read; the
code was not run.

## What this pass found wrong with the first version

The first version (PR #194 as opened) reported 2.2–2.8× on autocal workloads, "Newton and
Gauss-Seidel (GS) are both valid fixed points", and "WASM does not expose the option". After
re-reading the solver architecture rather than patching symptoms:

| First-pass claim or behaviour | Finding |
|---|---|
| Newton falls back to the sweeps when it fails | The fallback was **not transactional**. `solve_newton` could return `false` before the "pass 0" bookkeeping (motor stiffness/damping observations in slots 58/60/68, which `load(…, iter == 0)` records only on the first update of the first sweep) and the sweeps then started at iteration 1, so those observations were never recorded for that step. Rows the sweeps skip kept stale joint outputs. |
| Newton accepts a converged solution | The active-set loop could exit without settling and the step was still applied; non-finite values passed `> 0` checks; the singularity test was an exact zero pivot; multipliers were not checked to be unilateral (λ ≤ 0) before they were applied. |
| Torque-limit yield handled by "marking and re-solving" | Marking changed persistent state (`entity[148]`, spool rotation) on an attempt that could still be abandoned. |
| Heavy-effector steps are "valid fixed points of GS and Newton alike" | That test (GS polishing leaves Newton's state stationary) says only that both satisfy the row equations. It does not say the state is what the discrete model intends; see [Heavy-effector anomaly](#heavy-effector-anomaly). |
| 2.2–2.8× end-to-end | Measured on the non-transactional design with the loosest acceptance. Not reproducible on this tree and superseded below. |
| "WASM build does not expose the option" | Inaccurate: both backends share `rust_physics_engine.js`, which writes `coupledSolveTolerance` to options slot 19, and the wasm reads it. The wasm path was not benchmarked. |

## Solver architecture and convergence contract

`src/wasm/cable_solver/src/coupled.rs` (new module; `lib.rs` is unchanged apart from
`pub mod coupled` and re-exports, so `solve_row` and every default are bit-for-bit those of `main`).

* **Intended to solve the same discrete problem.** Same XPBD compliance α, damping γ, λ ≤ 0 clamp,
  torque limits, friction and timestep; only the numerical method is meant to differ. That the two
  methods always address *one* problem is exactly what the counterexamples below put in doubt:
  the one-sided row equations can have several solutions (HP4 logo step 2440), and the end state
  of a step depends on the path of corrections (heavy-effector step 2400).
* **Accept or decline, nothing in between.** `solve` returns *accepted* only if, at the final
  state, every row's complementarity violation is ≤ the tolerance (λ < 0 ⇒ r = 0, λ = 0 ⇒ r ≥ 0
  with r = −C − αλ + γ·d evaluated exactly by `gather`), all multipliers are finite and ≤ 0, and
  no gate below fires. Otherwise it is *declined* with a reason.
* **Transactional.** The engine backs up all entities and joints before an attempt. A decline
  restores them, zeroes the multipliers and runs the production sweeps from scratch. Tests compare
  entities and cable data bit for bit in the test scenarios after every declined step; no other persistent
  state is known to be touched, but that is a reading of the code plus those tests, not a proof.
* **Safe active set.** `active_set_step` validates finiteness, uses a relative pivot threshold,
  caps release/admit passes at 4m + 8 and returns an error instead of a step when it does not
  settle, is singular or produces a non-finite or positive multiplier. The matrix is
  `J·U + γ·Jd·U + α` and is **not symmetric in general**, nor is its symmetric part guaranteed
  positive definite, so the routine is tested on nonsymmetric families against brute-force enumeration
  of all active sets (see Tests). Convergence is judged on the exactly re-evaluated residual, not on the
  linear solve.
* **NaN-safe residuals.** `f64::max` returns the other operand when one is NaN, so a running maximum
  of row violations skips a poisoned row and reports convergence (the earlier code accepted a step with a
  NaN wheel orientation this way; the regression test fails on that code). `gather_all` now tracks finiteness
  explicitly and `RowAudit::violation` reports NaN. Configuration thresholds (tolerance, torque margin,
  linearisation limit) must be finite and positive/non-negative, otherwise the attempt is declined
  (`InvalidConfig`) and the sweeps run.
* **Gates where the sweeps themselves are ambiguous. These are empirical heuristics**, chosen on
  the recordings used to evaluate them, not derived conditions (each is a decline reason, counted in
  `SolveReport` and shown by `replay_bench`): a limited motor carrying more than half of its torque
  limit (`TorqueMargin`), a geometrically slack cable that damping holds taut or would pull taut
  (`SlackDamping`), a first correction large enough that the end state depends on how corrections
  are chunked (`Nonlinear`, residual after the first correction > 1e-6 m), plus pass budget (3),
  zero-stiffness rows, singular systems, invalid steps.
* **Diagnostics.** `PhysicsWorld::solve_report()` (attempts, accepted, passes, declines by reason),
  `row_audit()` (per-row complementarity residuals of the final state, either solver), and
  `SolverSettings` (`iterations`, `coupled`, `reverse_sweeps`, `audit`) for experiments.
  `options[19]` / JS `coupledSolveTolerance` remains the production switch (0 = off).
* **What was removed.** Over-relaxation, warm start, adaptive iteration budget, step-fraction
  experiments and cargo features are not in production code; they were negative or marginal
  results and remain described here only. The negative learned-optimizer cost model stays as the
  example `examples/mlp_cost.rs` (not part of the library).

## Status: experimental

The coupled solve is experimental and disabled by default (`options[19]` = 0). Its acceptance gates
(50% torque margin, 1e-6 m nonlinearity, slack check, 3 passes) are empirical heuristics. They were
tuned on HP3/HP4 logo and stress recordings and flag every known disagreement on those recordings; they
are not a theorem about when the two methods agree. The accepted heavy-effector spool-angle difference
(0.1° at step 260 with tensions agreeing to 0.004%) remains unexplained, so agreement of *accepted* steps is
an observation, not a guarantee. Nothing here establishes that the coupled solve is closer to physical
truth than the sweeps, or the reverse.

## Evidence levels

| Level | What the evidence shows | What it does not |
|---|---|---|
| **Numerical agreement with the reference** (a step's result versus 300–500 converged production sweeps from the identical pre-step state) | Accepted steps agree to 0.001–0.003 µm rms effector position and 0.01–1.2 mN rms tension (Table below). | The reference itself is not unique (item 1 and 2 below). Agreement is demonstrated per step, from the same state, not for trajectories. |
| **Discrete equation satisfaction** (`RowAudit`) | On every accepted step both the sweeps and the coupled solve satisfy all row complementarity conditions to ≤ 7e-11 m. | Satisfying the row equations does not make an end state unique: the final geometry depends on the path of corrections (heavy step 2400: 31.20, 31.52, 31.55–31.70 N on one cable, all with residual < 1e-10 m). |
| **Physical correctness** | Not established. No hardware data was used; "truth" is the same model solved to convergence. | Anything about real cables, steppers or friction. |

## Where time goes (reproducible)

`output/experiments/nedo/repro/time_vs_iterations.txt`, native replay of the logo job, µs per step
(`HP_VARIANT=it:N replay_bench REC.hpr --repeats 3 --warmup 3000 --steps 30000`):

| iterations | 1 | 5 | 10 | 20 | per sweep | fixed part |
|---|---|---|---|---|---|---|
| HP3 | 19.3 | 32.2 | 48.6 | 79.2 | 3.2 | ~16 |
| HP4 | 63.8 | 87.3 | 115.9 | 171.9 | 5.7 | ~58 |
| HP5 | 25.7 | 46.0 | 71.1 | 121.6 | 5.0 | ~21 |

At 20 sweeps the sweeps are 80% (HP3), 66% (HP4) and 82% (HP5) of the native step, so no solver
alone can beat 5×, 2.9× and 5.5× there. At HP3/HP5's default single sweep they are only 17–19% of the
step (nothing to win); at HP4's catalog 10 sweeps about 49%. (An earlier per-phase table came from a
temporary instrumentation patch that no longer applies to any tree; it is dropped and this table
replaces it.)
Production sweeps converge linearly at ≈ 0.55–0.7 per sweep and at 1 sweep HP3/HP5 are unconverged
(single-step error versus converged sweeps: HP3 14 µm / 102 mN, HP5 47 µm / 284 mN, HP4 at 10 it
0.19 µm / 1.8 mN, from the first pass).

## What was tried

| idea | result |
|---|---|
| Over-relaxation (SOR ω 1.3/1.5/1.7), HP4 | worse: error 1.0→1.3→3.9→12 µm. Negative. Removed. |
| Warm start from previous λ | no measurable gain. Negative. Removed. |
| Adaptive iteration budget (stop at tolerance) | ~1.2× on HP4 at equal accuracy. Modest, not kept. |
| Reverse sweep order | same accuracy; kept as a diagnostic (`reverse_sweeps`) to expose order dependence. |
| **Coupled Newton/Schur with active set, strict contract** | the result below. |
| Learned optimizer (NeDO-like) | not built; cost model says it cannot win (below). |

(The first four rows are first-pass measurements of production sweeps and are not re-run here.)

## Heavy-effector anomaly

Reproduce with `evidence/reproduce_counterexamples.sh` (generates the scene from `hp3.usda`, records
the logo job natively, replays shadow evaluations; output kept in `output/experiments/nedo/repro/`).
The scene multiplies the three attachment masses by 100 (0.081 → 8.1 kg); nothing else changes.

**Step 14910 (a motor yields in the reference, not in Newton).** Starting from identical state,
converged sweeps (it:500) and production (it:20) slip spool 0 by 0.0689 rad and end with 0.819 Nm
of cable torque, 0.685 Nm of drive, limit 1.0 Nm. The unrestricted coupled solve does not slip and
carries 0.967 Nm (limit 1.0): a **stick solution that respects the limit exists**. Tension on one cable
differs by 3.8 N (21.01 vs 24.80 N).
From first principles, the slipped end state satisfies neither branch of the motor's
complementarity (stick ⇒ |τ| ≤ limit; yielded ⇒ drive at the limit). `solve_row` decides
yield on the multiplier of an *intermediate* sweep, which can overshoot the limit before neighbouring rows
have relaxed, and `correct_spin` then applies a permanent slip. So the reference answer there is a
transient artefact of the sweep path, and the coupled solve's unrestricted answer is the more
admissible one for this model. That does **not** make the coupled answer physically right, and
production is the reference users get, so the strict contract declines any step where a limited motor
carries more than 50% of its limit (`TorqueMargin`): then the sweeps decide, exactly as before.
Related existing-model question (per-row vs documented drive-torque test): topic note
[gaps](../../topics/coupled-cable-solve-gaps.md).

**Step 2400 (same taut set, no slip, 0.31 N apart).** Row residuals of both end states are ≤ 7e-11 m,
the 3 rows on shared spool 12 have condition number 1.3, yet one cable carries 31.515 N (sweeps,
forward or reverse, 5 to 500 sweeps: 31.5155 / 31.5151 / 31.5146) versus 31.201 N (three full
Newton corrections). Each correction moves the light spool along gradients frozen when the row was
gathered; the final state is a path integral. A temporary experiment with damped Newton steps
(fractions 0.5, 0.25, 0.1, 0.03) gave 31.55, 31.64, 31.69, 31.70 N: a third and fourth
"converged" answer (this experiment is not in the tree). So at large per-correction spool rotations
the discrete equations do not single out one answer, and "same as the sweeps" is the only criterion
available. The `Nonlinear` gate declines when the residual after the first correction exceeds 1e-6 m,
which removes this class (step 2400 is declined).

**Interaction of the geometrically slack early exit with damping.** `solve_row` skips a row whose
geometric error is ≤ 1e-9 with no accumulated λ ("dormant"). The damped residual
r = −C − αλ + γ·d can still be negative for such a row when |C| < (1+γ)·|lengthening|, and an
already-active row can be held taut by damping while it is geometrically slack. Whether the sweeps
then pull a dormant row taut depends on whether a neighbour's correction wakes it, so converged
sweeps in forward and reverse row order differ in 2–5% of HP3/HP4 logo steps by up to hundreds of mN.
Reproducible counterexample on the **unmodified** HP4 logo job (`evidence/reproduce_counterexamples.sh`),
step 2440: 500 forward sweeps and 500 reverse sweeps both leave every row's complementarity violation at
≤ 2e-20 m, yet the forward solution carries tension on row 0 (λ = −8.5e-7 at C = −5.9e-5 m, i.e. slack and held
by damping) and rows 3 and 5, while the reverse solution leaves rows 0, 3 and 5 at λ = 0 with r > 0; tensions
differ by up to 212 mN. The one-sided row problem therefore has more than one solution there, and
"converged production sweeps" is not a unique reference. The same script lists the other steps (1410, 2050,
2140, 2870, 3230, …) where the two orders differ by 50–270 mN. Flagging every step with a dormant row that damping would pull or an active
row that is slack catches 121/121 (HP3) and 149/149 (HP4) steps whose tension error exceeds 5 mN,
at the price of flagging 43% / 57% of steps. Unflagged steps had tension errors ≤ 0.11 mN (HP3),
≤ 0.06 mN (HP4). The `SlackDamping` gate implements that flag. Whether production should let damping
hold a slack rope at all is a physics question and is recorded in the topic note, not changed.

**Spool angle versus tension (unexplained).** In the heavy start-up transient (step 260, ~219 N on
three rows) an accepted step agrees with 500 sweeps to 9 mN and 0.014 µm but the shared spool's
angle differs by 0.1° (1.7 mrad). Sweeps with 20, 500, 2000, 8000 and 30000 iterations give the same
angle, so the sweep result is stationary, not converging toward the coupled one. The cause was not
found; it is why encoder agreement on accepted steps is reported separately below.

## Accuracy of accepted steps (one-step shadow evaluation)

`replay_bench REC.hpr --shadow it:500,it:20,cp:1e-7 --every 20 --steps 30000`; truth is 500
sweeps from the same pre-step state; "accepted-only" are steps the coupled solve accepted.
Logo recordings are 20 sweeps, recorded with the baseline native addon of this revision. Raw output:
`output/experiments/nedo/repro/shadow_logo_summary.txt`, `shadow_summary.txt`.

| scene (1500 sampled steps) | accepted | accepted-only position µm rms/max | tension mN rms/max | encoder µdeg rms/max | slip mismatches |
|---|---|---|---|---|---|
| HP3 logo | 55% | 0.001 / 0.004 | 0.013 / 0.081 | 0.3 / 1.8 | 0 |
| HP4 logo | 41% | 0.001 / 0.003 | 0.011 / 0.058 | 0.3 / 2.1 | 0 |
| HP5 logo | 100% | 0.002 / 0.005 | 0.032 / 0.101 | 0.5 / 1.9 | 0 |
| HP4 worn bearings (catalog iterations) | 42% | 0.001 / 0.003 | 0.011 / 0.478 | 0.3 / 2.2 | 0 |
| HP3 light effector (×0.1) | 51% | 0.003 / 0.019 | 0.042 / 0.395 | 0.9 / 6.6 | 0 |
| HP3 soft lines (EA ÷100) | 22% | 0.000 / 0.001 | 0.001 / 0.008 | 0.1 / 0.8 | 0 |
| HP3 stiff lines (EA ×100) | 64% | 0.002 / 0.036 | 1.182 / 6.667 | 1.6 / 26.5 | 0 |
| HP3 heavy effector (×100) | 53% | 0.003 / 0.024 | 1.153 / 16.28 | **2531 / 99685** | 0 on accepted steps |

Declined steps are bit-identical to production and are not in these columns. Decline reasons
are mostly `Nonlinear` (geometry) and `SlackDamping`; `TorqueMargin` declined 72 of 1500 heavy
steps. Two honest caveats: (1) the heavy scene's accepted encoder error reaches 0.1° at step 260
(above, unexplained), the other scenes stay at ≤ 7 µdeg except stiff lines (26 µdeg); (2) accepted
tension error on the heavy and stiff scenes (max 16 mN, 7 mN) is the same order as the error of
production at 20 sweeps itself (14 and 850 mN), but it is one step from identical state, not a
trajectory comparison. The worn-bearing recording uses the catalog iteration count, not 20.

## Speed

### Native replay (Rust, no Node), µs per step, 20 sweeps (strict contract, tolerance 1e-7)

| workload | production | coupled (strict) | speed-up | accepted |
|---|---|---|---|---|
| HP3 logo | 76.0 | 49.7 | 1.53× | 55% |
| HP4 logo | 163.7 | 131.0 | 1.25× | 41% |
| HP5 logo | 119 | 32.8 | 3.6× | 100% |
| HP3 autocal event trace (first 60 000 steps, closed loop, layering off) | 84.4 | 58.4 | 1.45× | 55% |
| HP4 autocal event trace | 161.1 | 144.0 | 1.12× | 33% |
| HP5 autocal event trace | 113.4 | 31.2 | 3.6× | 99% |

Declined attempts still cost the backup and the failed solve, which is why HP4 gains so little.
(The logo rows are from the previous session's measurement of the same final design; the autocal
trace rows were re-recorded with `record_engine_replay.mjs --events` and replayed with
`HP_VARIANT=cp:1e-7`; both ran with other jobs on the machine, single-threaded.)

### End-to-end physics time through Node (PGO native addons, physics µs/step, 2 rounds × 3 repeats, mean)

`scripts/bench_coupled_solve.sh`; "interactive" = recorded logo job at the catalog iteration count
(HP3/HP5 1, HP4 10), "autocal" = first 30 000 steps of a recorded autocalibration event trace, 20
sweeps, closed loop, layering off. "candidate, solve off" is the new binary with the option unset.
Raw: `evidence/end_to_end_node_summary.md`, `evidence/end_to_end_node.log`.

| workload | baseline (`main`) | candidate, solve off | coupled | speed-up vs baseline |
|---|---:|---:|---:|---:|
| HP3 interactive | 28.8 | 26.9 | 33.6 | 0.86× |
| HP3 autocal | 86.4 | 86.4 | 59.0 | 1.47× |
| HP4 interactive | 120.0 | 112.5 | 104.4 | 1.15× |
| HP4 autocal | 157.1 | 152.3 | 139.0 | 1.13× |
| HP5 interactive | 35.7 | 33.0 | 41.3 | 0.86× |
| HP5 autocal | 113.3 | 112.8 | 38.2 | 2.97× |

The solve-off column differs from baseline by up to 6% (the two binaries are PGO-trained
separately and placed differently); that is the noise floor of this comparison. Enabling the coupled
solve is a loss at HP3/HP5's one default sweep and worth ≤ 15% on HP4. It pays only at about 20
sweeps (autocalibration), and there mostly on HP5.


### Closed-loop autocalibration (real `autocal.py --headless-sim`, full-auto, patience 8)

`scripts/compare_autocal_solvers.py` runs the real `autocal/autocal.py --headless-sim --machine-type M
--recording-mode none --patience 8` (the autocal benchmark's own entry point, RRF firmware, scorer and
stop rules) once per variant; only the physics addon and the solve setting differ. Metrics are those of
`autocal.tools.autocal_benchmark.benchmark_metrics`: accuracy = largest anchor-coordinate error against the
scene truth (mm, convention frame), precision, sweeps, measurement points (20 per sweep), stop reason,
wall-clock. `wall/sim` is wall seconds per simulated second, which normalises for runs that stop after a
different amount of simulated time. Table: `evidence/autocal_closed_loop_table.md` (all 28 runs,
`result.json` per run under `output/experiments/nedo/autocal/run{1,2,3}`). One run per variant:
numerics are deterministic, so repeating a variant reproduces it bit for bit (shown by the control rows).

| machine | variant | wall s | sim s | wall/sim | sweeps | points | accuracy mm | stop |
|---|---|---:|---:|---:|---:|---:|---:|---|
| HP3 | baseline | 257 | 2992 | 0.086 | 6 | 120 | 0.39 | stable-estimate |
| HP3 | candidate, solve off (control) | 256 | 2992 | 0.085 | 6 | 120 | 0.39 | same as baseline |
| HP3 | coupled 1e-7 | 221 | 3324 | 0.067 | 7 | 140 | 0.30 | stable-estimate |
| HP3 | coupled 1e-6 | 219 | 3322 | 0.066 | 7 | 140 | 0.28 | stable-estimate |
| HP3 | baseline 40 sweeps | 348 | 2983 | 0.117 | 6 | 120 | 0.39 | stable-estimate |
| HP4 | baseline | 423 | 3155 | 0.134 | 6 | 120 | 0.44 | stable-estimate |
| HP4 | baseline 30 / 40 / 60 sweeps | 502 / 666 / 852 | 3151 / 3492 / 3558 | 0.159 / 0.191 / 0.240 | 6 / 7 / 7 | 120 / 140 / 140 | 0.43 / 1.19 / 0.80 | stable-estimate |
| HP4 | coupled 1e-7 | 358 | 3612 | 0.099 | 7 | 140 | 0.84 | stable-estimate |
| HP4 | coupled 3e-8 / 3e-7 / 1e-6 | 290 / 349 / 348 | 3191 / 3603 / 3542 | 0.091 / 0.097 / 0.098 | 6 / 7 / 7 | 120 / 140 / 140 | 0.45 / 0.82 / 1.36 | stable-estimate |
| HP5 | baseline | 241 | 2403 | 0.101 | 5 | 100 | 0.52 | good-fit |
| HP5 | coupled 1e-7 / 1e-6 | 177 / 149 | 2399 / 2404 | 0.074 / 0.062 | 5 | 100 | 0.57 / 0.55 | good-fit |
| HP5 | baseline 40 sweeps | 335 | 2405 | 0.139 | 5 | 100 | 0.53 | good-fit |
| HP3 hysteresis + stick-slip (seed 1, EA ×0.9, 4× motor friction) | baseline | 257 | 2991 | 0.086 | 6 | 117 | 3.43 | stable-estimate |
| same | baseline 30 / 40 / 60 sweeps | 312 / 462 / 456 | 2993 / 3663 / 2997 | 0.104 / 0.126 / 0.152 | 6 / 8 / 6 | 118 / 159 / 117 | 3.33 / 2.21 / 3.06 | stable-estimate |
| same | coupled 1e-7 | 593 | 5258 | 0.113 | **14** | 270 | **7.01** | **patience** |
| same | coupled 3e-8 / 3e-7 / 1e-6 | 317 / 185 / 300 | 3921 / 2958 / 3940 | 0.081 / 0.062 / 0.076 | 9 / 6 / 9 | 176 / 117 / 173 | 0.77 / 2.78 / 2.48 | stable-estimate |

What this shows:

* **The new binary costs nothing when the option is off.** The control rows reproduce baseline
  bit for bit (identical sweeps, points, accuracy) at the same wall-clock (±2%).
* **Wall-clock per simulated second improves about 1.3–1.4× (HP3 1.29×, HP4 1.35×, HP5 1.37× at
  1e-7)**, whole-pipeline, including firmware, JS and fitting, which the physics step is only
  part of. Total wall to a finished calibration is not a speed measure here: the run takes
  a different measurement path with different numerics.
* **Parameter recovery is not shown to be equivalent.** Perturbing the numerics in a way that
  leaves the physical model unchanged already moves the result: baseline at 30/40/60 sweeps ends at
  0.43/1.19/0.80 mm on HP4 (20 sweeps: 0.44) and 3.33/2.21/3.06 mm in the hysteresis scene (3.43), with
  6–8 sweeps. The coupled results on HP3/HP4/HP5 (0.30, 0.84 (0.45–1.36 over four settings), 0.57 mm)
  fall within or near that spread. In the hysteresis scene the coupled runs spread wider (0.77, 2.48, 2.78
  and 7.01 mm; 6–14 sweeps) and **one run, 1e-7, did not converge and stopped on patience at 7.01 mm,
  twice the worst baseline**. With four coupled and five baseline samples I cannot say whether that is
  numerical chaos in a stick-slip scene or an effect of the coupled solve there. A shadow replay on that scene
  with the HP3 autocal trace (53% accepted, accepted-only errors ≤ 0.03 µm and 0.4 mN, no slip
  mismatches) shows nothing wrong per step, but that trace has almost no motion (41 host writes
  in 60 000 steps) so it does not exercise stick-slip.
* **Measurement count** tracks the number of sweeps (20 points per sweep): none of the 12 coupled
  runs used fewer sweeps than the 20-sweep baseline (8 used more, 4 the same), so it needed no fewer measurements.
  The wall saving comes from physics time per step, not from needing less data.
* The scorer reports no line-stiffness error for these runs, so stiffness recovery is not compared; the
  table carries anchor accuracy and precision only.


## Related independent investigation (PR #195)

[PR #195](https://github.com/tobbelobb/hp-sim5/pull/195) (open, branch `research/native-solver-speed`, report
`research/output/session-2026-12-10-native-solver-speed/report.md` on that branch) studied the same question
independently, on different workloads (synthetic closed-loop torque probes, high-ratio stress scenes, a passive
energy chain) and with research patches rather than library code. I did not copy its infrastructure; the
findings that complement this report are:

* **Adaptive stopping.** Stopping the sweeps when the largest multiplier change is small gave 1.28–1.30×
  headless on the HP3/HP5 torque probes at 0.1 mN with very small force and torque differences, and it
  found that 1 mN shifts worn HP5r samples by up to 0.025 N. That is the lower-risk way to buy back sweep time at
  20 sweeps. This report's own first-pass measurement (about 1.2× on HP4) agrees in size; it was not repeated
  here and adaptive stopping is **not** part of this PR. It does not need any of the acceptance gates, and
  it keeps the production fixed point.
* **Manufactured tangent systems.** On the frozen, fixed-spool HP3 system with manufactured tensions its nine-row
  active-set solve recovers them within 1.3e-13 N where 20 sweeps miss by up to 5.5 N (1000:1 EA, light mover).
  That supports the algebra of a direct solve. The counterexamples here are a different thing: they appear
  after geometry and spool angles are updated between corrections (path dependence) and in the one-sided
  complementarity (several solutions), which a frozen fixed-spool system cannot show.
  The nonsymmetric active-set tests added here test the routine's algebra only.
* **Passive energy injection.** A hard passive two-cable chain (20 MN rope over 5 kg over 10 g, no motor,
  no damping) gains up to 0.108 J of mechanical energy at 20 sweeps, which the coupled variants and a
  warm start remove and over-relaxation increases to 0.325 J; its authors note that absence of energy
  gain alone does not establish equivalence. The energy test of this report's first pass ran on the
  superseded design and is **not** carried over; the strict contract here has not been run on that chain.
  A decline-heavy gate set may simply hand such chains back to the sweeps (the prototype in #195 also falls
  back on capstan and worn-sheave fixtures), so the passive energy result should be rechecked on any
  design that is later enabled by default.
* **Both agree** that 3× at equal accuracy is not reached, that at one sweep HP3/HP5 spend most native
  time outside the row solver, and that torque limits and ill-conditioned coupling need their own treatment.

## Learned optimizer (NeDO) cost model — negative

NeDO's gains are for large GPU problems (thousands of vertices, f32). Ours has 9–12 rows, f64, on
CPU, and the exact solve is already cheap. An 83K-parameter MLP evaluated per row costs 28 µs per
row in plain scalar Rust (242 µs per 9-row sweep; `examples/mlp_cost.rs`), versus ~0.4 µs per row
for a GS sweep and ~7 µs for a full Newton pass. Even a 5× faster SIMD implementation is slower than
the whole coupled solve; f32 precision (~10⁻⁷ m at 1 m) cannot meet the 10⁻⁷ m tolerance without a
classical fallback, and NeDO has no residual-based fallback. A learned per-sweep relaxation schedule
is excluded by the over-relaxation result. No network was trained: this is an arithmetic cost
argument, not a measured accuracy result.

## Tests (`cargo test --release`, `tests/coupled_solve.rs`, 11 tests)

* `every_decline_reason_is_transactional`: pass budget (also on a torque-mode spool, where K/D
  observations must neither be recorded nor lost), torque margin (margin 0 and the default 50%
  margin), nonlinearity, zero stiffness, singular system. For each, a fork steps with the coupled
  solve enabled and the reference without, step after step; wherever every attempt of a step was
  declined the two worlds must be **bit-identical** (entities and cable data), and the decline reason
  must be the expected one, so the test cannot pass by running only the old solver.
* `accepted_solve_matches_converged_sweeps_and_is_reported_as_accepted`: positions, spool angle,
  torque and the K/D slots 58/60/68 against 400 sweeps; `report.accepted == attempts`.
* `row_audit_shows_both_solvers_satisfy_the_discrete_equations`.
* `damping_that_would_hold_a_slack_rope_is_declined_and_identical_to_production` (and lenient mode
  shows the declines vanish).
* `default_world_never_attempts_the_coupled_solve` (including `options[19]` enabling it).
* `active_set_step_*`: refuses non-finite input, never returns a positive or non-finite multiplier
  (2000 random SPD systems), gives up instead of cycling (indefinite matrix) and reports singular systems.
* `active_set_step_is_exact_on_nonsymmetric_p_matrices_and_safe_on_general_ones`: 4 500 systems of
  2–5 rows, compared with a brute-force enumeration of every active set. Row/column-weighted SPD
  (D1·S·D2, weights spanning 10⁻³..10³) and SPD-plus-skew matrices are P-matrices with a unique solution:
  all 3 000 are solved and equal it. For 1 500 general nonsymmetric matrices (95 have several solutions) any
  returned step is one of the solutions, and 116 are refused. This tests the algebra of the routine, not that real
  cable matrices fall in these families.
* `invalid_configuration_is_refused_not_interpreted` (NaN, infinite, zero and negative thresholds,
  and an infinite `options[19]`) and `non_finite_row_residual_is_never_accepted` (NaN orientation; fails on the
  previous `f64::max` code, which accepted the step with violation 0).

Also run: full `cargo test --release`, `node --test` for native engine / profile / build-header tests,
`npm run test:physics`, default-path bit-identity of recorded HP3/HP4/HP5 logo replays against the
Node recordings (`cmp`).

## Limitations and open issues

* No hardware data. Agreement is with converged production sweeps in the same model.
* Acceptance rates are workload-dependent and mostly low (33–55%) on HP3/HP4; the
  strict contract is why. Only HP5 reaches ~100%.
* The acceptance gates are empirical heuristics (see Status), and the accepted-step spool-angle
  discrepancy at the heavy start-up transient is unexplained.
* The sweeps themselves are order- and path-dependent in the situations the gates decline. They are
  registered in the physics protocol as gaps [A18](../../../PHYSICS_implementation_map.md#a18),
  [A19](../../../PHYSICS_implementation_map.md#a19) and [A20](../../../PHYSICS_implementation_map.md#a20)
  (milestones in the M4/M6, omissions and L1/L3/S3/S4 work packages), with the numbers in
  [coupled-cable-solve-gaps](../../topics/coupled-cable-solve-gaps.md). No physics was changed here.
* The wasm build contains the code and reads slot 19 but was not benchmarked.
* The acceptance gates (50% torque margin, 1e-6 m nonlinearity, slack check) were tuned on the same
  recorded workloads used to evaluate them (HP3/HP4 logo and stress scenes); acceptance rates and
  errors on other trajectories are unmeasured.

## Reproduce

* `research/output/<this session>/evidence/reproduce_counterexamples.sh` — heavy-effector scene,
  recording, shadow evaluation, step dumps (14910, 2400) and the HP4 forward/reverse counterexample
  (step 2440).
* `scripts/record_engine_replay.mjs` (`--commands` or `--events`), `examples/replay_bench.rs`
  (`--shadow`, `HP_SHADOW_DUMP`, `HP_SHADOW_CSV`, `HP_SHADOW_ENC_UDEG`, `HP_VARIANT`).
* `scripts/bench_coupled_solve.sh OUT BASE.node CAND.node [REPEATS]` — Node end-to-end table.
* `scripts/compare_autocal_solvers.py` + `scripts/summarize_autocal_comparison.py` — closed-loop
  autocalibration. Addons: baseline = PGO build of `main` (fceed731), candidate = PGO build of this
  branch (`npm run build:native -- --output PATH`); the coupled solve is enabled for autocal with
  `HP_SIM5_COUPLED_SOLVE_TOLERANCE=1e-7`.
* Large recordings and scenes are gitignored under `output/experiments/nedo/`; the script above
  regenerates the heavy-effector ones from tracked files; the logo command stream comes from
  `scripts/headless_commands.mjs public/RRF_CAN_commands/Hangprinter_logo6_hp{3,4}_w_line_layers.can … .002 RRF/run/vsd/sys/config_hp{3,4}_w_line_layers.g`.

## What would change the conclusion

A physics decision on the existing-model questions (yield on intermediate iterates, damping on
geometrically slack cables, path-dependent spool rotation) would make the declined cases decidable
and raise acceptance; a hardware comparison showing which end state is physically right would
settle which solver is more correct. Hundreds of rows could favour a learned or iterative scheme.
