# Model omissions and their bounds

**Established:** The simulator models every effect here except thermal stretch. None of the open items has a bound yet.

**Remaining:** Bound slack ropes, guide friction, air drag and ambient thermal drift, then decide the proposed exceptions.

This package covers effects that some layers leave out, mostly ones only the simulator models, plus the proposed exceptions that only need a bound or a recorded decision. Each item ends in one of three outcomes: model the effect, approve an exception with a stated bound, or remove the mechanism from the simulator. The [implementation map](../../PHYSICS_implementation_map.md) holds the details and closing criteria.

## Milestones

**Slack ropes and effector rotation** ([A8](../../PHYSICS_implementation_map.md#a8), E2, G7). Before `8aa519dc` the HP4 effector rolled. One of each parallel rope pair carried below 0.1 N in about half of the poses, and the fit lost 7.02 mm in D.z ([report](../../research/output/session-2026-11-18-hp4-autocal-dz-bias/report.md)). Current scenes roll far less, but slack incidence and the resulting anchor error have not been re-measured. Measure both on current HP4 and HP5r scenes. If the error is not negligible, the transforms must model per-strand tension. Calibration's force planning (`equal_strain.py`) mitigates the effect but its fit model assumes equal sharing.

**Guide friction and air drag** ([A10](../../PHYSICS_implementation_map.md#a10), B2, M5). Only the simulator models capstan friction at eyelets and rollers, and windage. Default scenes set eyelet friction to zero, and windage has no evidence. Bound each effect against the error budget, implement a validated model where needed, or retire the mechanism.

**Ambient thermal drift** ([EX2](../../PHYSICS_implementation_map.md#ex2), L9). The cited evidence bounds heating during printing (≤ 9 K, negligible slip). It does not bound room temperature drift. A literature value of about −10 ppm/K for HMPE gives roughly −0.15 mm on 3 m per 5 K; it is not verified in the repository. Find a measured or literature bound and compare it with the Hangprinter error budget before EX2 is decided.

**Exception decisions** ([EX3](../../PHYSICS_implementation_map.md#ex3), [EX4](../../PHYSICS_implementation_map.md#ex4), [EX5](../../PHYSICS_implementation_map.md#ex5)). Three independent maintainer decisions, one milestone each, since they may have different outcomes. Agents can prepare evidence and a recommendation but do not approve exceptions.

- EX3: firmware drives steppers and servos rather than modelling them (M1, M2).
- EX4: the transforms are quasi-static (L5, B3, E3, M7). This does not cover calibration collection settling.
- EX5: calibration uses the lab value of drum flattening K instead of fitting it (S3).

Record each decision in the map.

## Damped slack rope

[A19](../../PHYSICS_implementation_map.md#a19), found with a coupled-solve comparison ([topic note](../../research/topics/coupled-cable-solve-gaps.md)); no physics changed. It is a different question from the slack-rope item above (A8), which is about calibration assuming equal load sharing.

The sweeps skip a row whose constraint error is at most 1e-9 m with no accumulated multiplier. The damped residual of that row, r = −C − αλ + γ·d, can still be negative, and an already loaded row can stay loaded while its span is slack because damping holds it. Whether such a row is woken then depends on whether a neighbour's correction wakes it first.

Counterexample on the unmodified HP4 logo job, step 2440 (20 sweeps): 500 forward and 500 reverse sweeps both leave every row's complementarity violation at or below 2e-20 m. The forward solution loads rows 0, 3 and 5 (row 0 slack by 5.9e-5 m); the reverse one leaves them at zero. Tensions differ by up to 212 mN. Both are solutions of the row equations, so the equations alone do not choose. Forward against reverse converged sweeps differ in about 2–5% of HP3/HP4 logo steps. Reproduce with [`reproduce_counterexamples.sh`](../../research/output/session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/evidence/reproduce_counterexamples.sh) (`--shadow it:500,rev:500`).

The physical question is whether a rope may carry a rate-dependent force before it is straight. The milestone `damped-slack-rope` asks for that decision and a solve whose answer does not depend on row order.

