# Cable-row solve: where the discrete problem is ambiguous

Found while checking a coupled (Newton/Schur) solve against the production Gauss-Seidel
sweeps (see the [investigation report](../output/session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/report.md)).
They are properties of the **existing** discrete model, not of the coupled solve, and nothing
here was changed in production physics. Each entry says what was observed, which physical
phenomenon is involved, and what is unverified. The coupled solve declines these situations
(`src/wasm/cable_solver/src/coupled.rs`), so it never has to pick an answer for them.

All numbers are from the HP3 logo job replayed natively (20 sweeps, open-loop motors, layering
on) with the effector mass ×100 ("heavy"); reproduce with
`research/output/session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/evidence/reproduce_heavy_effector.sh`.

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
discrete problem has more than one admissible end state in those situations.
