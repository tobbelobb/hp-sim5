# New wrong-physics cases in the Rust engine

> Reviewed. Where they differ, [review 1](../reviews/review-1/review.md) and the [program agenda](../agenda.md) supersede the severities and wording below. Finding 1 stands as high; findings 2 and 3 are low-medium.

Revision `7b74650b`, x86-64, shipped native addon at the shipped 2 ms step. Every reproducer runs the production scenes through `createHeadlessWorld`. Findings 1 (40 circles), 2 and 3 were also run with `public/wasm/cable_solver.wasm`, with the same results ([output](evidence/wasm_check.txt)). HEAD and tracked files did not change during the work.

Run commands from the repository root. `S` is this session directory. Each script exits 1 while its defect exists, and 2 if its control fails.

| # | Severity | Finding | Size | Reproducer |
| --- | --- | --- | --- | --- |
| 1 | High | With line layering, line length drifts away from drum angle, then jumps back about 1 mm in one step | Pose error up to 1.7 mm on HP5; up to 1.0 mm of line and 5 jumps in the shipped HP4 logo print | [layered_spool_drift.mjs](repro/layered_spool_drift.mjs) |
| 2 | Medium-high | Bed friction cannot hold a still nozzle, and is far too weak in slow sliding | Slides 0.047 of 0.050 mm at about 6 % of the friction limit; 15 % of the correct drag at 10 mm/s and 11.5 N | [bed_friction_no_stick.mjs](repro/bed_friction_no_stick.mjs) |
| 3 | Medium | A nozzle in the air is braked as if it touched the bed when a frame corner touches | 49–99 % of kinetic energy lost in 2 ms | [airborne_nozzle_brake.mjs](repro/airborne_nozzle_brake.mjs) |
| 4 | Low | A freely tumbling body does not conserve angular momentum (no gyroscopic term) | 63 % change in 1 s, at any step size | [free_body_angular_momentum.mjs](repro/free_body_angular_momentum.mjs) |

## 1. Layered spools lose track of how much line they hold

**Trigger.** Any "with line layering" machine, on long moves or prints. No unusual settings are needed.

**Oracle.** A layered drum holds a length S(θ) that depends only on how far it has turned relative to the point where the line leaves it. The engine defines the same law in `theta_stored`. Repeating a closed loop of motor commands must therefore return the effector to the same place.

**Reproducer.** `node $S/repro/layered_spool_drift.mjs` (about 40 s; pass a circle count to shorten it, for example `40`). HP5, circles of 0.3 m radius at 0.6 m/s. [Output](evidence/layered_spool_drift.txt).

| Case | Return error |
| --- | --- |
| Control, layering off, 160 circles | 0.0000 mm |
| Layering, 1 circle (2 m) | 0.027 mm |
| Layering, 40 circles (75 m) | 0.45 mm |
| Layering, worst of 160 circles (302 m) | 1.70 mm |
| Layering, largest change between two successive circles | 1.18 mm |

Tolerance is 0.05 mm. No motor missed steps. In the [500-circle run](evidence/drift_500_circles_hp5_layered.txt) the stored length follows a sawtooth: it drifts about 6.6 µm per circle to about 1 mm, snaps back, and starts again.

**In shipped prints.** I replayed the bundled command files with closed-loop motors and compared the engine's stored length with S(θ) ([output](evidence/print_replay.txt), [probe](evidence/print_replay_probe.mjs)). In `Hangprinter_logo6` on HP4 with layering, three of the four spools reach an error of 0.998–0.999 mm, and there are five jumps larger than 0.5 mm in 346 m of travel. HP5 reaches 0.94 mm in the same print and has not yet jumped when it ends.

**Cause.** Two parts, both in `src/wasm/cable_solver/src/engine.rs`:
- `update_attachments` (lines 1951–1955) adds two separate changes: the drum's turn through S(θ), and the movement of the tangent point as arc × the radius at the start of the step. Within a layer ramp the radius changes during the step, so the sum differs from S at the final angle. The error is second order in the step but keeps its sign, because the drum and the tangent point move together.
- The correction against the knot angle (line 2097) acts only above `1e-3` m. Errors below 1 mm stay, and larger ones are removed in a single step.

I tested the first part by summing that per-step difference from the recorded angles. In the 17.7 m squares print it predicts the drift closely: HP5 −33.5, −29.6, −29.6, −33.5, −2.8 µm predicted against −34.6, −30.3, −30.3, −34.6, −2.9 µm measured. HP4 agrees within 9 % at the end of the print, and within about 14 µm along the way ([output](evidence/drift_cause.txt)).

**Scaling.** Drift per metre grows roughly in proportion to speed × timestep. Short runs gave about 1.6, 3.6 and 6.6 µm per circle at 0.1, 0.3 and 0.6 m/s, and about 1.2 µm at 0.3 m/s with 4 substeps.

**Novelty.** No earlier finding, A*n*/EX*n* entry, topic note or work package mentions it. The spool tests cover material conservation, which does hold here (error below 1e-12 m), but not agreement with drum angle over repeated cycles. Turning strained storage and flattening off changes nothing, so winding history is not the explanation.

**Limits.** The worst pose error depends on when each spool jumps. I did not replay the Benchy print.

## 2. Bed friction does not hold, and fades at low speed

**Trigger.** Print contact on (the app installs it for each print job), nozzle pressed on the bed, slow sideways motion or none. The test commands Z 4–10 mm below the bed on HP5, giving 5–11 N. The friction coefficient is the shipped 0.2.

**Oracle.** Coulomb's law. A side force below μN moves nothing. Steady sliding needs exactly μN, at any speed or timestep.

**Reproducer.** `node $S/repro/bed_friction_no_stick.mjs`. [Output](evidence/bed_friction_no_stick.txt).

| Case (HP5) | Measured | Expected |
| --- | --- | --- |
| Hold a 0.05 mm offset for 2 s, 11.5 N, 1 substep | slid 0.047 mm | 0 ± 0.005 mm |
| Same, 4 and 16 substeps | slid 0.046 mm | 0 ± 0.005 mm |
| Control: drag at 50 mm/s, 1.9 N | 0.382 N | 0.382 N |
| Control: drag at 50 mm/s, 5.2 N | 1.035 N | 1.035 N |
| Drag at 10 mm/s, 5.2 N | 0.349 N | 1.035 N |
| Drag at 10 mm/s, 11.5 N | 0.348 N | 2.298 N |
| Drag at 10 mm/s, 11.5 N, 4 substeps | 1.350 N | 2.298 N |
| Drag at 5 mm/s, 11.5 N | 0.174 N | 2.300 N |

Holding that offset takes about 0.13 N, estimated from the lines' sideways stiffness of about 2500 N/m. That is 6 % of μN, so the nozzle should stay put.

**Scaling.** The drag cannot exceed m_eff·v/dt, where m_eff includes the lever arm. For HP5 at 10 mm/s this gives 0.348 N, the measured value. A free 1 kg block on a virtual slope (μ = 0.2, slope 0.1) creeps at a·dt: 1.96 mm/s at 2 ms, halving with the timestep.

**Cause.** `contact_friction` (`solver.rs:805`) runs after positions are solved and only reduces velocity, by at most the current slip speed (lines 838–839). The lines have already moved the nozzle for that step, and nothing opposes that motion. Substeps reduce the creep rate but do not make the nozzle hold.

**Novelty.** E4 and A23 describe Coulomb sliding friction with unvalidated parameters. Neither they nor the README mention the missing hold or the m·v/dt limit. The slow-drag error falls within the sliding friction E4 claims to model. One could argue that static friction was never promised.

**Limits.** At 4 and 16 substeps some faster drags also averaged below μN (for example 0.78 against 1.04 N at 50 mm/s). I did not separate this from real oscillation of the tool, so it is not claimed.

## 3. A lifted nozzle is held back by a corner touching the bed

**Trigger.** Print contact on and the effector tipped so a frame corner rests on the bed with the nozzle in the air, for example after pulling a corner down or letting the lines go slack.

**Oracle.** Only touching points can receive a contact force. With a frictionless bed and corners that do not move vertically, contact does no work, so mechanical energy is constant.

**Reproducer.** `node $S/repro/airborne_nozzle_brake.mjs`. HP5 tipped 60°, nozzle 177 mm above the bed. [Output](evidence/airborne_nozzle_brake.txt).

| Substeps | Kinetic energy lost in 2 ms, nozzle contact on | Control, nozzle contact off |
| --- | --- | --- |
| 1 | 49 % | 0.0 % |
| 2 | 87 % | 0.0 % |
| 4 | 98 % | 0.0 % |

More substeps make it worse. In a longer trial, an HP5 effector released at 100° with 4 substeps had turned 2.4° after 0.4 s, against 41° with the nozzle contact off ([trials](evidence/tipped_effector_trials.txt)).

**Cause.** `solver.rs:702` adds each frame probe's load to the effector's `BED_FORCE`. `arrest_bed_rebound` then reads that sum as the nozzle's own load (`solver.rs:760–761`) and removes the nozzle's upward velocity. `CONTACT_LOAD` holds the separate load for each point.

**Novelty.** Not documented. `contact.rs` never combines a nozzle and a loaded frame probe.

**Limits.** It acts only while a frame point is loaded and the nozzle is moving up, so level printing is unaffected.

## 4. Free rotation ignores gyroscopic effects

**Trigger.** An effector tumbling about an axis that is not a principal axis, with slack lines.

**Oracle.** Without external torque, angular momentum is constant in the world frame (Euler's equations).

**Reproducer.** `node $S/repro/free_body_angular_momentum.mjs`. HP5 mass and inertia. [Output](evidence/free_body_angular_momentum.txt).

| Case | Change in angular momentum in 1 s |
| --- | --- |
| Controls: principal axis; isotropic body | 0.00 % |
| Spin (5, 0, 5) rad/s, 1 and 16 substeps | 63 % |
| Spin (1, 0, 1) rad/s | 41 % |

**Cause.** `integrate` (`engine.rs:1575–1583`) turns the body at constant angular velocity. There is no ω × Iω term, so smaller steps do not help.

**Novelty.** E2 lists the effector as a 6-DOF rigid body, and no limit or exception mentions this.

**Limits.** It needs fast rotation. A taut effector turns too slowly for it to matter in printing.

## Refuted or already known

- **Torque-mode friction chatter:** already A21.
- **Unequal bed load or missing weight balance:** the loads balance (below).
- **Too many corners in contact fail to converge:** 4 and 6 rigid corners rested and slid without failure.
- **Wheel wrap reaching zero:** the wheel arc stayed at 7.6 mm or more on HP4 and HP5r, including badly posed moves.

## What held

The first three are in [synthetic checks](evidence/synthetic_contact_checks.txt).

- Sliding stop distance: 0.2558 m against v²/(2μg) = 0.2548 m at 2 ms, and closer with smaller steps.
- Sliding above the friction limit: 249.7 mm against 245.2 mm in 1 s at 2 ms, converging with the step.
- Static load sharing on three corners: 2.4525, 2.4525 and 4.905 N, exact.
- Energy in 60 random drops for each of six settings: largest gain in one step 1.6e-5 J of about 0.64 J, falling with the step ([output](evidence/contact_energy.txt), [probe](evidence/contact_energy_probe.mjs)). No tunnelling or solver failure was seen.
- Line material: conserved to better than 1e-11 m in every run.

## Not covered

Bead and backing rows beyond reading the code, curing, swivel pulleys, worn bearings, merging and splitting of cables, mode switching under load, flattening, motors mounted on moving bodies, and COPacabana and Slideprinter dynamics.
