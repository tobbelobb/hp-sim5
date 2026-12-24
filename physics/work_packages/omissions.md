# Model omissions and their bounds

**Established:** The simulator models every effect here except thermal stretch. None of the open items has a bound yet.

**Remaining:** Bound slack ropes, guide friction, air drag, ambient thermal drift and the stepper's losses at speed, then decide the proposed exceptions.

This package covers effects that some layers leave out, mostly ones only the simulator models, plus the proposed exceptions that only need a bound or a recorded decision. Each item ends in one of three outcomes: model the effect, approve an exception with a stated bound, or remove the mechanism from the simulator. The [implementation map](../../PHYSICS_implementation_map.md) holds the details and closing criteria.

## Milestones

**Slack ropes and effector rotation** ([A8](../../PHYSICS_implementation_map.md#a8), E2, G7). Before `8aa519dc` the HP4 effector rolled. One of each parallel rope pair carried below 0.1 N in about half of the poses, and the fit lost 7.02 mm in D.z ([report](../../research/output/session-2026-11-18-hp4-autocal-dz-bias/report.md)). Current scenes roll far less, but slack incidence and the resulting anchor error have not been re-measured. Measure both on current HP4 and HP5r scenes. If the error is not negligible, the transforms must model per-strand tension. Calibration's force planning (`equal_strain.py`) mitigates the effect but its fit model assumes equal sharing.

**Guide friction and air drag** ([A10](../../PHYSICS_implementation_map.md#a10), B2, M5). Only the simulator models capstan friction at eyelets and rollers, and windage. Default scenes set eyelet friction to zero, and windage has no evidence. Bound each effect against the error budget, implement a validated model where needed, or retire the mechanism.

**Bed and bead contact** ([A23](../../PHYSICS_implementation_map.md#a23), E4). Unilateral nozzle/frame–bed contact, lines bending over the bed edge and round printed parts, curing bead compliance and Coulomb sticking and sliding friction are simulator-only with illustrative, unvalidated parameters (`hot = 1000 N/m`, `solid = 50000 N/m`, `setTime = 3 s`, `μ = 0.2`, line on edge `0.45`) and stay outside Autocal.

**Stepper torque at speed** ([A26](../../PHYSICS_implementation_map.md#a26), M1). The maintainer asked on 2026-12-23 for the simulated steppers to lose steps from speed alone, as real ones can. The open-loop stepper now has windings: phase resistance and inductance, back-EMF and a chopper limited by its supply voltage. Its pull-out torque falls with speed as classical theory predicts. The SY57STH56-2804A datasheet, whose windings the scenes use, shows a much faster fall: 75% of the low-speed torque at 10 rev/s against the model's 95%, and 11% at 16.75 rev/s against 87%. Iron losses and real chopper limits are the likely difference. A measured pull-out curve of the motor and driver Hangprinters use, at their supply voltage, or a loss model that reproduces the datasheet curve, closes this. Until then the model is an upper bound: a real motor may lose steps where the simulated one does not. At the configured 300 mm/s the HP4 and HP5r top motors need 15% and 17% of their model pull-out torque.

**Ambient thermal drift** ([EX2](../../PHYSICS_implementation_map.md#ex2), L9). The cited evidence bounds heating during printing (≤ 9 K, negligible slip). It does not bound room temperature drift. A literature value of about −10 ppm/K for HMPE gives roughly −0.15 mm on 3 m per 5 K; it is not verified in the repository. Find a measured or literature bound and compare it with the Hangprinter error budget before EX2 is decided.

**Exception decisions** ([EX3](../../PHYSICS_implementation_map.md#ex3), [EX4](../../PHYSICS_implementation_map.md#ex4), [EX5](../../PHYSICS_implementation_map.md#ex5)).

- EX3: firmware drives steppers and servos rather than modelling them (M1, M2).
- EX4: the transforms are quasi-static (L5, B3, E3, M7). This does not cover calibration collection settling. The maintainer approved it on 2026-12-22: take dynamics into account where DaRUS data or the simulator show that they matter. The first check found that G28 can record the winding from the commanded force: the stored rope is misjudged by at most 0.016 mm of line length at the mover on simulated HP4. [Strain storage tuning](../../research/output/session-2026-12-22-strain-storage-tuning/report.md)
- EX5: the maintainer chose zero for unknown drum flattening. Calibration can use a value justified for the machine. [Default decision](S5-S6.md#maintainer-decision--2026-12-14)

Record each decision in the map.

## Damped slack rope

A slack span transmits zero tension. A span that becomes taut within a step damps the increase in stretched length. The regression moves a mass through slack, engagement and release and compares tension with the spring and damper law. Reversing the paths on the recorded HP4 logo step 2440 also gives the same rope tensions to within 1 µN. This closes A19 for the cable solver. A8 still tracks the separate calibration assumption about load sharing. [solver verification](../../research/output/session-2026-12-10-unified-cable-solver/report.md).
