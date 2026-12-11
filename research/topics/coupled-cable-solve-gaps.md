# Cable-row solve: where the discrete problem is ambiguous

Historical record at `f54188f`. The [unified solver report](../output/session-2026-12-10-unified-cable-solver/report.md) gives the current implementation and verification. Use that historical revision to reproduce the shadow-solver commands below.

## Status after the unified solver

[PR #196](https://github.com/tobbelobb/hp-sim5/pull/196) replaced both the old sweeps and the optional coupled solve described below. Everything after this section describes the solver at `f54188f`, including the phrases "production" and "the coupled solve declines".

| # | Now |
|---|---|
| 1, 2 | Fixed. The motor limit is checked once, on the sum of all cable loads after the solve. Maintainer review of the open-loop holding law is still open ([A18](../../PHYSICS_implementation_map.md#a18)). |
| 3 | Closed. A slack rope carries no damping force ([A19](../../PHYSICS_implementation_map.md#a19)). |
| 4 | Closed. Each shaft and body moves once per step, by the sum of its final impulses ([A20](../../PHYSICS_implementation_map.md#a20)). |
| 5 | Not explained. It was a difference between two correction paths that no longer exist. |

Found while checking a coupled (Newton/Schur) solve against the production Gauss-Seidel
sweeps (see the [investigation report](../output/session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/report.md)).
They are properties of the **existing** discrete model, not of the coupled solve, and nothing
here was changed in production physics. They are registered in the physics development protocol as
[A18](../../PHYSICS_implementation_map.md#a18), [A19](../../PHYSICS_implementation_map.md#a19) and
[A20](../../PHYSICS_implementation_map.md#a20) (work packages
[M4/M6](../../physics/work_packages/M4-M6.md#torque-limit-yield),
[omissions](../../physics/work_packages/omissions.md#damped-slack-rope),
[L1/L3/S3/S4](../../physics/work_packages/L1-L3-S3-S4.md#step-path-dependence)); this note keeps the
numbers and commands, the work packages keep the decisions and milestones. Each entry says what was observed, which physical
phenomenon is involved, and what is unverified. The coupled solve declines these situations
(`src/wasm/cable_solver/src/coupled.rs`), so it never has to pick an answer for them.

All numbers are from the HP3 logo job replayed natively (20 sweeps, open-loop motors, layering
on) with the effector mass ×100 ("heavy"); reproduce with
`research/output/session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/evidence/reproduce_counterexamples.sh`.

## Index

| # | Question | Protocol entry | Counterexample (all from `reproduce_counterexamples.sh`) |
|---|---|---|---|
| 1 | Yield decided on an intermediate sweep | A18 (M4/M6) | HP3, masses ×100, step 14910 |
| 2 | In-solve yield test versus documented drive-torque limit | A18 (M4/M6) | same step, spool 12 |
| 3 | Damping holds or wakes a slack cable; several solutions | A19 (omissions) | **unmodified** HP4 logo, step 2440 (forward vs reverse sweeps) |
| 4 | End state depends on the path of corrections | A20 (L1/L3/S3/S4) | HP3, masses ×100, step 2400 |
| 5 | Unexplained spool angle on an accepted step | A20 (L1/L3/S3/S4) | HP3, masses ×100, step 260 |

Related independent work: [PR #195](https://github.com/tobbelobb/hp-sim5/pull/195) (closed; its findings went into PR #196) reaches the same
areas from the speed side (adaptive stopping, manufactured tangent systems, passive energy chains); see
section "Related independent investigation" of the
[report](../output/session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/report.md).

## 1. Motor torque-limit yield is decided on intermediate iterates

`solve_row` yields a limited motor as soon as one row's *intermediate* multiplier would exceed the
limit, and the slip it then applies (`correct_spin`, `entity[148]`) is permanent for the step.
At heavy step 14910 the converged no-slip state carries 0.967 Nm on spool 0 (limit 1.0 Nm), so a
stick solution that respects the limit exists. Production slips the spool 0.069 rad anyway and
ends at 0.819 Nm of cable torque (drive 0.685 Nm), which is neither "stick, torque ≤ limit" nor
"yielded, drive at the limit". Cable
tension on one row differs by 3.8 N (21.0 versus 24.8 N) between the two results.
*Phenomenon:* stepper/servo pull-out torque, i.e. stick-slip at a torque limit. The discrete
complementarity (stick ⇒ |τ| ≤ limit, slip ⇒ |τ| = limit) is not what the sweeps converge to
when an early iterate overshoots. Not checked against hardware.

## 2. The inner yield test is a proxy for the documented limit

The [implementation map](../../PHYSICS_implementation_map.md) (closed-loop motors) states the
limit on the **drive torque at the end of the step**, enforced by re-running the step with the
motor saturated. The in-solve yield of `solve_row` instead compares each row's own
`|λ|·|∇C|/dt²` (cable torque contribution, geometric gradient) with the limit, row by row. The two
differ: at heavy step 14910 spool 12 (three rows) carries 2.46 Nm of cable torque (about 20 Nm in
the start-up transient) while its drive torque is 0.45 Nm against a limit of 1.0 Nm, and it never
yields. Why the cable torque can exceed the drive torque there (gear ratio, other torque terms)
was not established. *Open question for the physics owners:* which of the two is meant to
decide the in-solve yield, and should a spool shared by several rows be tested on the sum?

## 3. Damping can hold or wake a geometrically slack cable

Kelvin–Voigt damping acts on the row's displacement over the whole step. For a dormant row
(`C ≤ 1e-9`, `λ = 0`) the damping term can make the residual negative when `|C| < (1+γ)·|lengthening|`,
and it can keep an already active row loaded while it is geometrically slack. Whether the sweeps
then pull the row taut depends on whether an earlier row's correction wakes it, so converged
sweeps in forward and reverse row order disagree in 2–5% of HP3/HP4 logo steps by up to hundreds
of mN. *Phenomenon:* slack-to-taut transition of a rope with rate-dependent force (rope
snap, impact); a physical rope has no damping force before it is straight.

**Counterexample on the unmodified HP4 logo job, step 2440** (20 sweeps; `--shadow it:500,rev:500`):

| | row 0 | row 3 | row 5 | max tension difference |
|---|---|---|---|---|
| 500 forward sweeps | λ = −8.5e-7, C = −5.9e-5 m (slack, held by damping), r = 0 | λ = −2.2e-7, r = 0 | λ = −3.1e-7, r = 0 | |
| 500 reverse sweeps | λ = 0 (dormant) | λ = 0, r = +7.0e-6 | λ = 0, r = +1.1e-5 | 212 mN |

Every row of both solutions has complementarity violation ≤ 2e-20 m, so both solve the discrete row
equations and they disagree on the taut set. The one-sided problem has more than one solution
there, and the production result is whichever one the sweep order reaches. (Other steps with
50–270 mN disagreement: 1410, 2050, 2140, 2870, 3230, 3400, 4260, 4650.) This is independent of
the coupled solve: it uses only `it:500` and `rev:500`.

## 4. The end state of a step depends on how the corrections are chunked

Each correction moves bodies and spools along gradients frozen when the row was gathered, so the
final state is a path integral, not a function of the final multipliers. At heavy step 2400
(light spool, three rows on spool 12, condition number 1.3) every method below reaches row
residuals under 1e-10 m, yet the tension of one cable is:

| method | tension (N) | reproducible with |
| --- | --- | --- |
| 5 sweeps | 31.5155 | `--shadow it:5` |
| 500 sweeps | 31.5151 | `--shadow it:500` |
| 500 reverse-order sweeps | 31.5146 | `--shadow rev:500` |
| three full Newton corrections (coupled, gates off) | 31.2010 | `--shadow cp:1e-7:3:1e9:1e9:lenient` |
| damped Newton, fractions 0.5, 0.25, 0.1, 0.03 | 31.55, 31.64, 31.69, 31.70 | temporary instrumented copy only, not in the tree |

Sweeps in either order agree to 0.5 mN, so the production answer is stable under its own sweep
order here; the coupled solve with full steps sits 0.31 N away, and damped steps move away from
the sweeps in the other direction. There is no canonical answer to compare against: the row
equations are satisfied by all of them (`RowAudit`). *Phenomenon:* large-rotation kinematics
of a spool in a position-based update. A consistent alternative would re-linearise the geometry
(Newton on the nonlinear system with line search) or sub-step.

## 5. Unexplained: spool angle versus tension in an accepted step

During the heavy start-up transient (step 260, tensions about 219 N on three rows of spool 12) an
accepted coupled step agrees with 500 sweeps to 9 mN in tension and 0.014 µm in effector
position, yet the spool angle differs by 1.7 mrad (0.1°) and the motor drive torque by 0.067 Nm.
Sweeps at 20, 500, 2000, 8000 and 30000 iterations all give the same angle, so the sweep result
is stationary rather than converged toward the coupled one. I did not find the cause.

## What is and is not established

The sweeps and the coupled solve both satisfy the row complementarity equations to ≤ 1e-9 m
whenever the coupled solve accepts, which is the sense in which they are "the same discrete
problem". That does not make either result physically correct, and items 1 to 4 show the
discrete problem has more than one admissible end state in those situations. The coupled solve's
gates (torque margin, slack check, first-correction size) are empirical heuristics that decline
the cases found here; they do not prove that no other such case exists.
