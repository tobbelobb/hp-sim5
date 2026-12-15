# Physics Completion

[Motion transform and spaces](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/Kinematics_spaces_lists.md#the-implemented-motion-transform) · [Activation gates, tests and evidence](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#overview-matrix)

Published dashboard with progress plots: https://tobbelobb.github.io/hp-sim5/physics/

## Ready to work on

Most important first. Each gap has an importance from 1 (minor) to 5 (critical). A milestone scores every open gap it helps close, directly or through open work that waits on it, counting each gap once. Ties go to the milestone that more open work waits on. Deferred work adds nothing until it resumes.

Ready means every input is done. It does not mean two ready milestones can safely run at the same time: they may change the same files.

### Needs your decision

A maintainer decision. An agent can gather evidence and recommend, but only the maintainer decides.

- 3 · Confirm which part of open-loop motor torque the holding limit covers (Gap A18) `M4-M6/yield-decision`
- 2 · Decide whether the transforms may treat the machine as still (Exception EX4) `omissions/ex4-decision`
- 1 · Decide whether firmware may leave stepper and servo behaviour unmodelled (Exception EX3) `omissions/ex3-decision`

| # | Importance | Milestone | Addresses | Full ID | Shares files with |
|---|---|---|---|---|---|
| 1 | 7 | Check estimated effector-side loads against individual rope forces | Gap A3 | `M8-X3/distal-legs` | #3 (autocal/contact_observation.py, autocal/pose_observations.py, autocal/range_model.py); #5 (autocal/range_model.py) |
| 2 | 4 | Measure torque-mode force error across motor angles and direction changes | — | `M4-M6/torque-mode-bias` | — |
| 3 | 4 | Estimate rope forces while a drum is held still | Gap A2 | `B1/held-contact-state` | #1 (autocal/contact_observation.py, autocal/pose_observations.py, autocal/range_model.py); #5 (autocal/range_model.py) |
| 4 | 4 | Record or flag rope winding during motion the firmware doesn't track | Gap A15 | `S5-S6/unobserved-motion` | #8 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp); #11 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp); #13 (autocal/control/primitives/spool_trace.mjs); #18 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp) |
| 5 | 4 | Use one home reference in every calibration step | Gap A13 | `S5-S6/home-reference` | #1 (autocal/range_model.py); #3 (autocal/range_model.py); #6 (autocal/stretch_varpro.py); #15 (autocal/compliance.py, autocal/stretch_varpro.py); #16 (autocal/compliance.py) |
| 6 | 4 | Bound the error of the commanded-to-actual force fit term on new data | Gap A1 · Exception EX8 | `M8-X3/ex8-bound` | #5 (autocal/stretch_varpro.py); #15 (autocal/stretch_varpro.py) |
| 7 | 4 | Trace HP3 stress pullouts and later calibration errors | Gap A22 | `M8-X3/hp3-stress-acquisition` | files not yet known |
| 8 | 4 | Let rope, frame and drum stiffness be switched off independently everywhere | Gap A16 | `L1-L3-S3-S4/independent-limits` | #4 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp); #9 (autocal/flex.py); #11 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp, autocal/flex.py, flex-compensation-dev/hangprinter-flex-compensation/flex.cpp); #12 (src/wasm/cable_solver/src/engine.rs); #14 (klipper/klippy/kinematics/winch.py); #17 (src/wasm/cable_solver/src/engine.rs); #18 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp, flex-compensation-dev/hangprinter-flex-compensation/flex.cpp, klipper/klippy/kinematics/winch.py); #19 (src/wasm/cable_solver/src/engine.rs) |
| 9 | 4 | Check the pulley-ratio stiffness conversion on a reduced rope route | Gap A16 | `L1-L3-S3-S4/reeving-conversion` | #8 (autocal/flex.py); #11 (autocal/flex.py) |
| 10 | 4 | Bound slack-rope and effector-rotation errors in a current scene | Gap A8 | `omissions/slack-strands` | — |
| 11 | 3 | Verify drum buildup and rope storage together | Gap A5 | `S5-S6/combined-buildup` | #4 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp); #8 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp, autocal/flex.py, flex-compensation-dev/hangprinter-flex-compensation/flex.cpp); #9 (autocal/flex.py); #14 (klipper/klippy/chelper/kin_winch.c); #18 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp, flex-compensation-dev/hangprinter-flex-compensation/flex.cpp) |
| 12 | 3 | Keep motor friction from adding energy during a torque hold | Gap A21 | `M4-M6/passive-torque-mode-friction` | #8 (src/wasm/cable_solver/src/engine.rs); #17 (src/wasm/cable_solver/src/engine.rs); #19 (src/wasm/cable_solver/src/engine.rs) |
| 13 | 3 | Use new sweeps to check how well force commands predict rope loads | Gap A3 | `M8-X3/typed-readings` | #4 (autocal/control/primitives/spool_trace.mjs) |
| 14 | 3 | Use the real per-axis motor conversion in encoder comparison tests | Gap A6 | `M8-X3/benchmark-conversion` | #8 (klipper/klippy/kinematics/winch.py); #11 (klipper/klippy/chelper/kin_winch.c); #18 (klipper/klippy/kinematics/winch.py) |
| 15 | 3 | Test one shared frame stiffness against rope-only and per-axis fits | Gap A9 | `M8-X3/shared-compliance` | #5 (autocal/compliance.py, autocal/stretch_varpro.py); #6 (autocal/stretch_varpro.py); #16 (autocal/compliance.py) |
| 16 | 3 | Explain drum motion after force steps and bound its effect on fitted stiffness | Gap A17 | `M8-X3/probe-settling` | #5 (autocal/compliance.py); #15 (autocal/compliance.py) |
| 17 | 3 | Fix simulator rope memory: keep each rope's settings, use rope strain only | Gap A12 | `L6-L7/per-path-retention` | #8 (src/wasm/cable_solver/src/engine.rs); #12 (src/wasm/cable_solver/src/engine.rs); #19 (src/wasm/cable_solver/src/engine.rs) |
| 18 | 3 | Include effector-side rope in the firmware's stretch length | Gap A11 | `L1-L3-S3-S4/spring-length` | #4 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp); #8 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp, flex-compensation-dev/hangprinter-flex-compensation/flex.cpp, klipper/klippy/kinematics/winch.py); #11 (RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp, flex-compensation-dev/hangprinter-flex-compensation/flex.cpp); #14 (klipper/klippy/kinematics/winch.py) |
| 19 | 2 | Bound guide friction and air drag, or remove them from the simulator | Gap A10 | `omissions/guide-friction-windage` | #8 (src/wasm/cable_solver/src/engine.rs); #12 (src/wasm/cable_solver/src/engine.rs); #17 (src/wasm/cable_solver/src/engine.rs) |
| 20 | 2 | Bound rope length drift from room temperature changes | Exception EX2 | `omissions/thermal-drift` | — |

## Coverage

| Phenomena | Defined | Sim | Flex | Fwd | RRF | Klipper | Autocal |
|---|---|---|---|---|---|---|---|
| Total | 45 | 36 | 17 | 18 | 18 | 17 | 19 |
| … with real-data evidence | 18 | 14 | 11 | 12 | 12 | 11 | 12 |
| … with literature evidence only | 7 | 2 | 0 | 0 | 0 | 0 | 1 |
| … without physical evidence | 20 | 20 | 6 | 6 | 6 | 6 | 6 |

A layer counts a phenomenon when its overview-matrix cell is implemented (●) or gated (◐). The rows below split the count by the physical evidence for the phenomenon in the matrix's Evid. column: real data is measured (M) or fitted to real data (R); simulation (S) alone is not physical evidence. This is evidence about the phenomenon, not validation of each layer's implementation.

## Phenomenon inventory

| ID | Phenomenon | Sim | Flex | Fwd | RRF | Klipper | Autocal | Map gaps and exceptions |
|---|---|---|---|---|---|---|---|---|
| G1 | Anchor and attachment geometry | implemented | implemented | implemented | implemented | implemented | implemented | — |
| G2 | Reeving (U O N) | implemented | implemented | implemented | implemented | implemented | implemented | — |
| G3 | Guy wires and spring length (Y) | implemented | implemented | implemented | implemented | implemented | implemented | [A11](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a11) |
| G4 | Swivel pulleys | gated | gated | gated | gated | gated | gated | — |
| G5 | Encoder origin: home-tension stretch | implemented | implemented | gated | gated | gated | gated | [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7), [A13](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a13) |
| G6 | Encoder origin: residual physical slack | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | diagnostic | [A13](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a13), [EX6](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex6) |
| G7 | Unequal strand sharing, slack strands on a shared spool | implemented | missing | missing | missing | missing | mitigation | [A8](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a8) |
| L1 | Linear line flex (intrinsic rope EA) | implemented | implemented | gated | gated | gated | implemented | [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7), [A9](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a9), [A16](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a16), [A17](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a17) |
| L2 | Non-linear line flex (tension-dependent EA) | missing | missing | missing | missing | missing | diagnostic | [A9](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a9) |
| L3 | Structural compliance | gated | gated | gated | gated | gated | mixed | [A9](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a9), [A16](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a16) |
| L4 | Static tension distribution | implemented | implemented | gated | gated | gated | implemented | [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7) |
| L5 | Viscous line damping | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex4) |
| L6 | Line hysteresis | gated | missing | missing | missing | missing | mixed | [A12](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a12), [A4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a4) |
| L7 | Creep, permanent | gated | missing | missing | missing | missing | missing | [A12](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a12), [A4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a4) |
| L8 | Catenary sag | exception | exception | exception | exception | exception | exception | [EX1](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex1) |
| L9 | Thermal elongation | missing | missing | missing | missing | missing | missing | [EX2](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex2) |
| S1 | Spool radius and gearing | implemented | implemented | implemented | implemented | implemented | mixed | — |
| S2 | Buildup and layering (Q) | gated | gated | gated | gated | gated | gated | [A5](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a5) |
| S3 | Radial flattening (K) | gated | gated | gated | gated | gated | gated | [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7), [A16](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a16), [EX5](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex5) |
| S4 | Strained storage (V) | implemented | gated | gated | gated | gated | gated | [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7), [A16](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a16) |
| S5 | Winding history (LIFO by winding tension) | implemented | gated | gated | gated | gated | implemented | [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7), [A15](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a15) |
| S6 | Initial storage tension | gated | gated | gated | gated | gated | gated | [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7), [A13](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a13), [A15](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a15) |
| S7 | Dynamic slip, unwind/rewind asymmetry | missing | missing | missing | missing | missing | missing | — |
| S8 | Rope-on-drum friction ΔF_V | missing | missing | missing | missing | missing | missing | — |
| S9 | Radial crushing | missing | missing | missing | missing | missing | missing | — |
| S10 | Fleet-angle drag | missing | missing | missing | missing | missing | missing | — |
| B1 | Bearing friction ΔT_sheave | gated | gated | gated | diagnostic | diagnostic | gated | [A2](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a2), [A4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a4) |
| B2 | Capstan friction at pinholes and rollers | gated | missing | missing | missing | missing | missing | [A10](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a10) |
| B3 | Pulley inertia | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex4) |
| B4 | Pre-sliding friction (LuGre) | missing | missing | missing | missing | missing | missing | — |
| E1 | Gravity and mover weight | implemented | implemented | implemented | gated | gated | implemented | [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7) |
| E2 | Effector rotation | implemented | mitigation | missing | missing | missing | missing | [A8](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a8) |
| E3 | Effector inertia | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex4) |
| M1 | Open-loop stepper, missed steps | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | mitigation | [EX3](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex3) |
| M2 | Closed-loop servo | gated | proposed-exception | proposed-exception | proposed-exception | proposed-exception | missing | [EX3](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex3) |
| M3 | Torque-mode electromechanics | gated | not-applicable | not-applicable | interface | missing | diagnostic | — |
| M4 | Motor Coulomb friction and stiction | implemented | missing | missing | missing | missing | mitigation | [A21](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a21), [EX7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex7) |
| M5 | Windage | implemented | missing | missing | missing | missing | missing | [A10](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a10) |
| M6 | Cogging and force ripple | implemented | missing | missing | interface | missing | mixed | [EX7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex7) |
| M7 | Rotor inertia and mounted motors | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex4) |
| M8 | Force realisation, commanded vs actual tension | implemented | not-applicable | not-applicable | missing | missing | diagnostic | [A3](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a3), [EX8](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex8) |
| X1 | Encoder angle, unwrap and origin | implemented | not-applicable | implemented | implemented | implemented | implemented | — |
| X2 | Encoder noise and quantisation | missing | not-applicable | not-applicable | not-applicable | not-applicable | diagnostic | [A6](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a6) |
| X3 | Force readback (current → force) | implemented | not-applicable | not-applicable | gated | diagnostic | diagnostic | [A3](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a3) |
| X4 | Motor-step quantisation | gated | implemented | implemented | implemented | implemented | not-applicable | — |

## Work packages

| Package | Sim | Flex | Fwd | RRF | Klipper | Autocal | Parity | Physical evidence | Held-out |
|---|---|---|---|---|---|---|---|---|---|
| [B1 · Sheave friction](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/B1.md) | gated | gated | gated | diagnostic | diagnostic | gated | partial | indirect | partial |
| [S5-S6 · Winding history](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/S5-S6.md) | mixed | gated | gated | gated | gated | mixed | verified | indirect | partial |
| [M4-M6 · Motor friction and cogging](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/M4-M6.md) | implemented | missing | missing | mixed | missing | mixed | missing | indirect | missing |
| [M8-X3 · Force realization and readback](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/M8-X3.md) | implemented | not-applicable | not-applicable | mixed | mixed | diagnostic | partial | indirect | missing |
| [L6-L7 · Line hysteresis and creep](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/L6-L7.md) | gated | missing | missing | missing | missing | mixed | missing | literature | missing |
| [L1-L3-S3-S4 · Independent span, radius and strain limits](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/L1-L3-S3-S4.md) | mixed | mixed | gated | gated | gated | mixed | partial | indirect | missing |
| [omissions · Model omissions and their bounds](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/omissions.md) | mixed | mixed | mixed | mixed | mixed | mixed | not-applicable | literature | missing |

## Work package overview

### [Sheave friction · B1](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/B1.md)

- **Established:** Five layers agree for a supplied contact state. The rig verifies force transfer at matched loads in both directions.
- **Remaining:** Estimate the forces on held ropes from available readings and recover worn top Z within 1.15 mm on a new run.
- **Ready:** Estimate rope forces while a drum is held still
- **Waiting on:** Independent check of estimated effector-side loads from M8/X3
- **Evidence:** Analytic reference, cross-layer parity and held-out validation partial; physical evidence indirect.

### [Winding history · S5/S6](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/S5-S6.md)

- **Established:** Independent storage and home tension, a shared winding law, one Autocal material-payout boundary, and defaults for normal operation.
- **Remaining:** Carry one home reference through Autocal, cover motion outside tracked commits, and verify a combined buildup and storage model.
- **Ready:** Record or flag rope winding during motion the firmware doesn't track; Use one home reference in every calibration step; Verify drum buildup and rope storage together
- **Evidence:** Analytic reference and cross-layer parity verified; held-out validation partial; physical evidence indirect.

### [Motor friction and cogging · M4/M6](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/M4-M6.md)

- **Established:** Simulated friction and cogging in every mode, and a position-mode error bound up to the drive's torque limit.
- **Remaining:** Measure torque-mode force bias across motor angles and reversals, then submit both limits for EX7.
- **Ready:** Measure torque-mode force error across motor angles and direction changes; Keep motor friction from adding energy during a torque hold; Confirm which part of open-loop motor torque the holding limit covers
- **Evidence:** Analytic reference partial; physical evidence indirect; cross-layer parity and held-out validation missing.

### [Force realization and readback · M8/X3](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/M8-X3.md)

- **Established:** Autocal uses encoder and command history, and research recordings keep drum loads separately.
- **Remaining:** Test how accurately requested pulls describe the loads on new sweeps.
- **Ready:** Check estimated effector-side loads against individual rope forces; Bound the error of the commanded-to-actual force fit term on new data; Trace HP3 stress pullouts and later calibration errors; Use new sweeps to check how well force commands predict rope loads; Use the real per-axis motor conversion in encoder comparison tests; Test one shared frame stiffness against rope-only and per-axis fits; Explain drum motion after force steps and bound its effect on fitted stiffness
- **Evidence:** Analytic reference and cross-layer parity partial; physical evidence indirect; held-out validation missing.

### [Line hysteresis and creep · L6/L7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/L6-L7.md)

- **Established:** Simulated retained strain as a robustness case; Autocal hysteresis and transient fits stay diagnostic.
- **Remaining:** Restore per-path hysteresis settings and base retained strain on local rope strain.
- **Ready:** Fix simulator rope memory: keep each rope's settings, use rope strain only
- **Evidence:** Physical evidence from literature; analytic reference partial; cross-layer parity and held-out validation missing.

### [Independent span, radius and strain limits · L1/L3/S3/S4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/L1-L3-S3-S4.md)

- **Established:** Copying a baked rope length into the scene preserves the startup load. A loaded drum can flatten rigid rope.
- **Remaining:** Check the separate span and drum limits across all layers and verify how reeving changes compliance.
- **Ready:** Let rope, frame and drum stiffness be switched off independently everywhere; Check the pulley-ratio stiffness conversion on a reduced rope route; Include effector-side rope in the firmware's stretch length
- **Evidence:** Analytic reference and cross-layer parity partial; physical evidence indirect; held-out validation missing.

### [Model omissions and their bounds · E2/G7/B2/M5/L9/M1/M2/L5/B3/E3/M7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/work_packages/omissions.md)

- **Established:** The simulator models every effect here except thermal stretch. None of the open items has a bound yet.
- **Remaining:** Bound slack ropes, guide friction, air drag and ambient thermal drift, then decide the proposed exceptions.
- **Ready:** Bound slack-rope and effector-rotation errors in a current scene; Bound guide friction and air drag, or remove them from the simulator; Bound rope length drift from room temperature changes; Decide whether the transforms may treat the machine as still; Decide whether firmware may leave stepper and servo behaviour unmodelled
- **Evidence:** Physical evidence from literature; analytic reference partial; held-out validation missing.

## Dependencies

Each lane is a work package, each box a milestone, and each arrow a dependency. Gap and exception IDs name the problems being addressed. Milestones come from [status.json](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/physics/status.json). Solid arrows are unfinished needs; dotted arrows are satisfied.

```mermaid
flowchart LR
  subgraph M8_X3["Force realization and readback · M8/X3"]
    M8_X3_force_station["Done: Label force readings and record the command history"]:::done
    M8_X3_simulator_readings["Done: Record drum-side simulator forces for research"]:::done
    M8_X3_hardware_observation["Done: Limit calibration to hardware observations"]:::done
    M8_X3_typed_readings["Ready: Use new sweeps to check how well force commands predict rope loads"]:::ready
    M8_X3_distal_legs["Ready: Check estimated effector-side loads against individual rope forces"]:::ready
    M8_X3_benchmark_conversion["Ready: Use the real per-axis motor conversion in encoder comparison tests"]:::ready
    M8_X3_ex8_bound["Ready: Bound the error of the commanded-to-actual force fit term on new data"]:::ready
    M8_X3_shared_compliance["Ready: Test one shared frame stiffness against rope-only and per-axis fits"]:::ready
    M8_X3_probe_settling["Ready: Explain drum motion after force steps and bound its effect on fitted stiffness"]:::ready
    M8_X3_joint_sweeps["Done: Test whether reusing the first measurements saves time and keeps accuracy"]:::done
    M8_X3_joint_load_history["Done: Test whether earlier loads explain errors on the reeved machine"]:::done
    M8_X3_joint_default["Done: Reuse initial measurements in standard calibrations and check the saved settings"]:::done
    M8_X3_hp3_stress_acquisition["Ready: Trace HP3 stress pullouts and later calibration errors"]:::ready
    M8_X3_validate_refined_anchors["Done: Test calibration against independent sweeps on imperfect machines"]:::done
    M8_X3_hardware_readback["Deferred: Check firmware, drum-side and effector-side force readings on hardware"]:::deferred
  end
  subgraph L6_L7["Line hysteresis and creep · L6/L7"]
    L6_L7_robustness_case["Done: Rope memory simulated as a stress test; calibration fits it only to diagnose"]:::done
    L6_L7_per_path_retention["Ready: Fix simulator rope memory: keep each rope's settings, use rope strain only"]:::ready
    L6_L7_hardware_identification["Deferred: Measure rope hysteresis and creep in load-hold-unload cycles"]:::deferred
  end
  subgraph S5_S6["Winding history · S5/S6"]
    S5_S6_winding_law["Done: One shared rope-winding law with separate home and storage tension"]:::done
    S5_S6_material_payout["Done: One rope-payout calculation shared by every calibration step"]:::done
    S5_S6_unobserved_motion["Ready: Record or flag rope winding during motion the firmware doesn't track"]:::ready
    S5_S6_home_reference["Ready: Use one home reference in every calibration step"]:::ready
    S5_S6_default_decision["Done: Choose defaults for simulation, firmware and calibrated machines"]:::done
    S5_S6_default_gates["Done: Apply supported rope corrections during normal operation"]:::done
    S5_S6_combined_buildup["Ready: Verify drum buildup and rope storage together"]:::ready
    S5_S6_hardware_validation["Deferred: Compare real drum payout and rope tension across direction changes"]:::deferred
    S5_S6_slack_evidence["Deferred: Measure home load and leftover slack on hardware to decide the exception"]:::deferred
  end
  subgraph B1["Sheave friction · B1"]
    B1_transmission_law["Done: Same pulley-friction law, with matching results in five layers"]:::done
    B1_held_contact_state["Ready: Estimate rope forces while a drum is held still"]:::ready
    B1_contact_transfer["Done: Check each pulley's force transfer at matched loads in both directions"]:::done
    B1_worn_top_z["Blocked: Worn pulleys: find the top anchor height within 1.15 mm from measured forces"]:::blocked
    B1_bearing_loss_hardware["Deferred: Measure real pulley bearing loss with synchronized force sensors"]:::deferred
  end
  subgraph M4_M6["Motor friction and cogging · M4/M6"]
    M4_M6_simulated_disturbances["Done: Motor friction and cogging simulated in every drive mode"]:::done
    M4_M6_passive_torque_mode_friction["Ready: Keep motor friction from adding energy during a torque hold"]:::ready
    M4_M6_position_mode_bound["Done: Measure the worst position error from motor friction in position mode"]:::done
    M4_M6_torque_mode_bias["Ready: Measure torque-mode force error across motor angles and direction changes"]:::ready
    M4_M6_ex7_envelope["Blocked: Submit the measured motor-friction limits for the exception decision"]:::blocked
    M4_M6_torque_limit_yield["Done: The heavy effector stays within the motor limit without slipping a step"]:::done
    M4_M6_yield_decision["Ready: Confirm which part of open-loop motor torque the holding limit covers"]:::ready
  end
  subgraph L1_L3_S3_S4["Independent span, radius and strain limits · L1/L3/S3/S4"]
    L1_L3_S3_S4_direct_line_fixtures["Done: Reference tests for rope, frame and drum stiffness on straight ropes"]:::done
    L1_L3_S3_S4_scene_initialization["Done: Fix the wrong startup load when scenes mix given and computed rope lengths"]:::done
    L1_L3_S3_S4_independent_limits["Ready: Let rope, frame and drum stiffness be switched off independently everywhere"]:::ready
    L1_L3_S3_S4_reeving_conversion["Ready: Check the pulley-ratio stiffness conversion on a reduced rope route"]:::ready
    L1_L3_S3_S4_spring_length["Ready: Include effector-side rope in the firmware's stretch length"]:::ready
    L1_L3_S3_S4_step_path_dependence["Done: Each shaft turns once from the sum of its cable loads"]:::done
  end
  subgraph omissions["Model omissions and their bounds · E2/G7/B2/M5/L9/M1/M2/L5/B3/E3/M7"]
    omissions_slack_strands["Ready: Bound slack-rope and effector-rotation errors in a current scene"]:::ready
    omissions_guide_friction_windage["Ready: Bound guide friction and air drag, or remove them from the simulator"]:::ready
    omissions_thermal_drift["Ready: Bound rope length drift from room temperature changes"]:::ready
    omissions_ex3_decision["Ready: Decide whether firmware may leave stepper and servo behaviour unmodelled"]:::ready
    omissions_ex4_decision["Ready: Decide whether the transforms may treat the machine as still"]:::ready
    omissions_ex5_decision["Done: Use a machine-specific value for drum flattening when known"]:::done
    omissions_damped_slack_rope["Done: A slack rope carries no force until it stretches"]:::done
  end
  S5_S6_material_payout -.-> B1_contact_transfer
  B1_contact_transfer -.-> B1_worn_top_z
  B1_held_contact_state --> B1_worn_top_z
  M8_X3_distal_legs --> B1_worn_top_z
  M8_X3_hardware_readback --> B1_bearing_loss_hardware
  M8_X3_force_station -.-> S5_S6_material_payout
  S5_S6_material_payout -.-> S5_S6_home_reference
  S5_S6_default_decision -.-> S5_S6_default_gates
  S5_S6_default_gates -.-> S5_S6_combined_buildup
  M8_X3_hardware_readback --> S5_S6_hardware_validation
  S5_S6_home_reference --> S5_S6_slack_evidence
  M8_X3_hardware_readback --> S5_S6_slack_evidence
  M8_X3_force_station -.-> M4_M6_torque_mode_bias
  B1_transmission_law -.-> M4_M6_torque_mode_bias
  M4_M6_position_mode_bound -.-> M4_M6_ex7_envelope
  M4_M6_torque_mode_bias --> M4_M6_ex7_envelope
  M4_M6_torque_limit_yield -.-> M4_M6_yield_decision
  M8_X3_force_station -.-> M8_X3_simulator_readings
  M8_X3_simulator_readings -.-> M8_X3_typed_readings
  M8_X3_simulator_readings -.-> M8_X3_distal_legs
  M8_X3_hardware_observation -.-> M8_X3_joint_sweeps
  M8_X3_joint_sweeps -.-> M8_X3_joint_load_history
  M8_X3_joint_load_history -.-> M8_X3_joint_default
  M8_X3_typed_readings --> M8_X3_hardware_readback
  S5_S6_material_payout -.-> L1_L3_S3_S4_reeving_conversion
  classDef done fill:#1c2b27,stroke:#4f7f6f,color:#b0beb6
  classDef ready fill:#14302a,stroke:#8be3c5,stroke-width:2px,color:#f2f5ee
  classDef blocked fill:#2b2618,stroke:#e6c997,stroke-dasharray:5 4,color:#f2f5ee
  classDef deferred fill:#192321,stroke:#5a6b64,stroke-dasharray:2 3,color:#b0beb6
```

### Gaps and exceptions

A gap stays open until its evidence meets the closing criteria in the map, even when its milestones are done.

| Gap | Importance | Problem | Milestones done | Packages |
|---|---|---|---|---|
| [A2](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a2) | 4 · High | Worn pulleys distort the top anchor height | 1 of 3 | B1 |
| [A8](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a8) | 4 · High | Effector rotation and slack ropes exist only in the simulator | 0 of 1 | omissions |
| [A13](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a13) | 4 · High | Calibration steps don't share one home reference | 0 of 1 | S5-S6 |
| [A15](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a15) | 4 · High | Winding history is lost across untracked motion | 0 of 1 | S5-S6 |
| [A16](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a16) | 4 · High | Rope, frame and drum stiffness limits get mixed up | 1 of 3 | L1-L3-S3-S4 |
| [A22](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a22) | 4 · High | HP3 stress calibration takes longer and ends with worse anchors | 4 of 5 | M8-X3 |
| [A3](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a3) | 3 · Medium | Force commands only approximate rope loads | 3 of 5 | M8-X3 |
| [A5](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a5) | 3 · Medium | Drum buildup and rope storage still need a combined model | 1 of 2 | S5-S6 |
| [A6](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a6) | 3 · Medium | Encoder comparison tests use the wrong motor conversion | 0 of 1 | M8-X3 |
| [A9](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a9) | 3 · Medium | Rope and frame stiffness can't yet be told apart reliably | 0 of 1 | M8-X3 |
| [A11](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a11) | 3 · Medium | Firmware stretch uses a rope length that is too short | 0 of 1 | L1-L3-S3-S4 |
| [A12](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a12) | 3 · Medium | Simulator rope memory has known bugs | 0 of 2 | L6-L7 |
| [A17](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a17) | 3 · Medium | The drum keeps moving after each probe force step | 0 of 1 | M8-X3 |
| [A18](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a18) | 3 · Medium | Review the holding limit on an open-loop motor | 1 of 2 | M4-M6 |
| [A21](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a21) | 3 · Medium | Simulated motor friction can speed up a shaft | 0 of 1 | M4-M6 |
| [A1](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a1) | 2 · Low | Calibration-only fit terms need bounds and approval | 0 of 2 | M4-M6, M8-X3 |
| [A4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a4) | 2 · Low | HP5r hysteresis and pulley friction lack evidence-based settings | 0 of 2 | B1, L6-L7 |
| [A10](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a10) | 2 · Low | Guide friction and air drag exist only in the simulator | 0 of 1 | omissions |
| [EX2](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex2) | 2 · Low | Thermal rope stretch left out | 0 of 1 | omissions |
| [EX4](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex4) | 2 · Low | Damping and inertia left out of the transforms | 0 of 1 | omissions |
| [EX6](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex6) | 2 · Low | Leftover rope slack at home is not corrected | 0 of 1 | S5-S6 |
| [EX7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex7) | 2 · Low | Motor friction and cogging are not compensated | 1 of 2 | M4-M6 |
| [EX8](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex8) | 2 · Low | A fit term absorbs the commanded-to-actual force error | 0 of 2 | M8-X3 |
| [EX3](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex3) | 1 · Minor | Stepper and servo behaviour left out of the transforms | 0 of 1 | omissions |
| [A7](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a7) | closed | Calibrated machines use known rope properties automatically | 2 of 2 | S5-S6 |
| [A14](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a14) | closed | Shared rope payout across calibration steps | 1 of 1 | S5-S6 |
| [A19](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a19) | closed | A slack rope carries no damping force | 1 of 1 | omissions |
| [A20](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#a20) | closed | Each shaft turns from the combined cable loads | 1 of 1 | L1-L3-S3-S4 |
| [EX1](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex1) | closed | Rope sag left out within a measured bound | 0 of 0 | — |
| [EX5](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md#ex5) | closed | Unknown drum flattening starts at zero | 1 of 1 | omissions |

### Waiting on other packages

- `B1/worn-top-z` Worn pulleys: find the top anchor height within 1.15 mm from measured forces waits for Independent check of estimated effector-side loads (`M8-X3/distal-legs` Check estimated effector-side loads against individual rope forces, ready)
- `B1/bearing-loss-hardware` Measure real pulley bearing loss with synchronized force sensors waits for Synchronized proximal and platform-side force measurement (`M8-X3/hardware-readback` Check firmware, drum-side and effector-side force readings on hardware, deferred)
- `S5-S6/slack-evidence` Measure home load and leftover slack on hardware to decide the exception waits for Synchronized hardware force measurement of home load (`M8-X3/hardware-readback` Check firmware, drum-side and effector-side force readings on hardware, deferred)
- `S5-S6/hardware-validation` Compare real drum payout and rope tension across direction changes waits for Independent tension measured on the payout clock (`M8-X3/hardware-readback` Check firmware, drum-side and effector-side force readings on hardware, deferred)

### Holding up other work

- `M8-X3/distal-legs` Check estimated effector-side loads against individual rope forces (ready, importance 7; 1 waiting on it). Needed by: `B1/worn-top-z` Worn pulleys: find the top anchor height within 1.15 mm from measured forces needs Independent check of estimated effector-side loads
- `M4-M6/torque-mode-bias` Measure torque-mode force error across motor angles and direction changes (ready, importance 4; makes ready: `M4-M6/ex7-envelope`; 1 waiting on it). Needed by: `M4-M6/ex7-envelope` Submit the measured motor-friction limits for the exception decision needs Torque-mode force-error comparison
- `B1/held-contact-state` Estimate rope forces while a drum is held still (ready, importance 4; 1 waiting on it). Needed by: `B1/worn-top-z` Worn pulleys: find the top anchor height within 1.15 mm from measured forces needs Held-contact state or observable correction for reversals
- `S5-S6/home-reference` Use one home reference in every calibration step (ready, importance 4; 1 waiting on it, 1 of them deferred). Needed by: `S5-S6/slack-evidence` Measure home load and leftover slack on hardware to decide the exception needs Consistent home reference for comparing measured slack with the fitted intercept
- `M8-X3/typed-readings` Use new sweeps to check how well force commands predict rope loads (ready, importance 3; 4 waiting on it, 4 of them deferred). Needed by: `M8-X3/hardware-readback` Check firmware, drum-side and effector-side force readings on hardware needs Force comparison on new research sweeps
- `M8-X3/hardware-readback` Check firmware, drum-side and effector-side force readings on hardware (deferred, importance 2; 3 waiting on it, 3 of them deferred). Needed by: `B1/bearing-loss-hardware` Measure real pulley bearing loss with synchronized force sensors needs Synchronized proximal and platform-side force measurement; `S5-S6/hardware-validation` Compare real drum payout and rope tension across direction changes needs Independent tension measured on the payout clock; `S5-S6/slack-evidence` Measure home load and leftover slack on hardware to decide the exception needs Synchronized hardware force measurement of home load

### Dependencies already met

- `B1/contact-transfer` Check each pulley's force transfer at matched loads in both directions: Shared material payout, so each contact drop is applied once, done in `S5-S6/material-payout` One rope-payout calculation shared by every calibration step
- `B1/worn-top-z` Worn pulleys: find the top anchor height within 1.15 mm from measured forces: Validated per-contact force transfer, done in `B1/contact-transfer` Check each pulley's force transfer at matched loads in both directions
- `S5-S6/material-payout` One rope-payout calculation shared by every calibration step: Typed force-station contract for the winding replay, done in `M8-X3/force-station` Label force readings and record the command history
- `S5-S6/home-reference` Use one home reference in every calibration step: Shared material replay boundary, done in `S5-S6/material-payout` One rope-payout calculation shared by every calibration step
- `S5-S6/default-gates` Apply supported rope corrections during normal operation: Recorded default settings for every layer, done in `S5-S6/default-decision` Choose defaults for simulation, firmware and calibrated machines
- `S5-S6/combined-buildup` Verify drum buildup and rope storage together: Compatible settings and documented drum buildup units, done in `S5-S6/default-gates` Apply supported rope corrections during normal operation
- `M4-M6/torque-mode-bias` Measure torque-mode force error across motor angles and direction changes: Observation boundary separating drive torque from shaft losses, done in `M8-X3/force-station` Label force readings and record the command history
- `M4-M6/torque-mode-bias` Measure torque-mode force error across motor angles and direction changes: Contact drop kept separate from motor friction, done in `B1/transmission-law` Same pulley-friction law, with matching results in five layers
- `M4-M6/ex7-envelope` Submit the measured motor-friction limits for the exception decision: Position-mode saturation bound, done in `M4-M6/position-mode-bound` Measure the worst position error from motor friction in position mode
- `M4-M6/yield-decision` Confirm which part of open-loop motor torque the holding limit covers: Recorded heavy load and tests for opposing loads and overload, done in `M4-M6/torque-limit-yield` The heavy effector stays within the motor limit without slipping a step
- `M8-X3/simulator-readings` Record drum-side simulator forces for research: Typed reading contract, done in `M8-X3/force-station` Label force readings and record the command history
- `M8-X3/typed-readings` Use new sweeps to check how well force commands predict rope loads: Collector readings from the simulator snapshot, done in `M8-X3/simulator-readings` Record drum-side simulator forces for research
- `M8-X3/distal-legs` Check estimated effector-side loads against individual rope forces: Collector readings from the simulator snapshot, done in `M8-X3/simulator-readings` Record drum-side simulator forces for research
- `M8-X3/joint-sweeps` Test whether reusing the first measurements saves time and keeps accuracy: Use only encoder measurements and command history, done in `M8-X3/hardware-observation` Limit calibration to hardware observations
- `M8-X3/joint-load-history` Test whether earlier loads explain errors on the reeved machine: Check the effect of removing each path, done in `M8-X3/joint-sweeps` Test whether reusing the first measurements saves time and keeps accuracy
- `M8-X3/joint-default` Reuse initial measurements in standard calibrations and check the saved settings: Account for earlier loads when checking each path, done in `M8-X3/joint-load-history` Test whether earlier loads explain errors on the reeved machine
- `L1-L3-S3-S4/reeving-conversion` Check the pulley-ratio stiffness conversion on a reduced rope route: Shared Autocal material payout, done in `S5-S6/material-payout` One rope-payout calculation shared by every calibration step

### Deferred

- `L6-L7/hardware-identification` Measure rope hysteresis and creep in load-hold-unload cycles
- `B1/bearing-loss-hardware` Measure real pulley bearing loss with synchronized force sensors (still needs `M8-X3/hardware-readback`)
- `S5-S6/slack-evidence` Measure home load and leftover slack on hardware to decide the exception (still needs `S5-S6/home-reference`; `M8-X3/hardware-readback`)
- `M8-X3/hardware-readback` Check firmware, drum-side and effector-side force readings on hardware (still needs `M8-X3/typed-readings`)
- `S5-S6/hardware-validation` Compare real drum payout and rope tension across direction changes (still needs `M8-X3/hardware-readback`)

## Metrics and baselines

| Metric | Reported reference | Direction | Evidence |
|---|---|---|---|
| Bearing-only top-Z bias | −5.84 mm | Toward zero | [ablation](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-01-timeseries-compliance-sysid/report.md), [b1-live-continued](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Compliance probe EA bias with worn wheels | +33.2% | Toward zero | [worn](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-03-pr149-worn-regression/report.md), [b1-live-continued](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Sim–autocal ideal winding parity | ≤10⁻⁹ mm | Preserve | [parity](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-03-pr149-autocal-fixes/report.md), [s5-s6-contract](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/tests/fixtures/kinematics/spool_history.json), [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| Archived HP5r winding correction error | 0.028 mm RMS | Reduce | [winding](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-02-s5-winding-history/report.md) |
| Closed-loop COPacabana K=0.25 RMS tracking error | 0.931 mm RMS (instantaneous) → 0.133 mm RMS (unified S5/S6 matched G1 H2; 0.290 mm native G1) | Reduce | [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| DaRUS-5171 WC180/DP75 held-out cyclic LSV error | −2057.6 ppm (instantaneous) → −41.5 ppm (RRF float64) | Toward zero | [spool-lab](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus5171_ropes.rs), [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| Realized-force probe bias | About ±4% | Measure and reduce | [probe](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/topics/autocal-stretch.md) |
| COPacabana payload sag discrepancy | 50–58% | Explain before fitting | [sag](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/tests/fixtures/reference_data/darus4614_planeA.csv), [sag-replay](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) |
| Position-mode motor-friction error | Unknown | Establish bound | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md) |
| Real Hangprinter hysteresis parameters | Unknown | Measure and identify | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/PHYSICS_implementation_map.md), [nuisance](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-02-a1-nuisance-audit/report.md) |
| Whole-run reflector error | CircPath 27.7 mm mean RMS; PlaneA 16.0 mm encoder-driven | Lower is closer | [circpath](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/tests/fixtures/reference_data/circpath/README.md), [planea-replay](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/scripts/reference_data/validate_4614_replay.mjs) |
| CircPath path error per case | 24.0–32.0 mm RMS | Lower is closer | [circpath](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/tests/fixtures/reference_data/circpath/README.md) |
| PlaneA settled pose error, ISO 9283 P1–P5 | 1.7 mm at P1, 16–20 mm at P2–P5 | Lower is closer | [planea-replay](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/scripts/reference_data/validate_4614_replay.mjs) |
| Recorded sweeps, undisturbed | Limit minus 0.5 mm | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with pushed lines and outliers | 1.2–1.8 mm limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.05 mm encoder noise | No limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.2 mm encoder noise | No rejected points | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.5 mm encoder noise | No limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/autocal/tools/robustness_benchmark.py) |

## Latest progress measurements

| Metric | Series | Revision | Value | Outcome |
|---|---|---|---|---|
| CircPath path error per case | 20_Std_Load13900 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 27.31 mm | passed |
| CircPath path error per case | 40_Apc_Load13900_V25 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 26.92 mm | passed |
| CircPath path error per case | 41_Apc_Load13900_V50 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 24.7 mm | passed |
| CircPath path error per case | 42_Apc_Load13900_V75 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 24 mm | passed |
| CircPath path error per case | 10_Std_Load29100 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 31.96 mm | passed |
| CircPath path error per case | 30_Apc_Load29100_V25 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 30.43 mm | passed |
| CircPath path error per case | 31_Apc_Load29100_V50 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 30.23 mm | passed |
| CircPath path error per case | 32_Apc_Load29100_V75 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 26.05 mm | passed |
| Whole-run reflector error | CircPath simulator, mean of 8 cases | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 27.7 mm | reported |
| Whole-run reflector error | CircPath rigid controller pose, mean of 8 cases | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 30.24 mm | reported |
| Whole-run reflector error | PlaneA encoder-driven replay | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 16.03 mm | passed |
| PlaneA settled pose error, ISO 9283 P1–P5 | P1 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 1.746 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P2 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 16.11 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P3 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 18.77 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P4 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 19.89 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P5 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 20.43 mm | reported |
| Whole-run reflector error | PlaneA firmware-commanded replay | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 25.51 mm | passed |
| Whole-run reflector error | PlaneA rigid controller pose | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 27.04 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_3 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.885 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_4 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.3956 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_5 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.4698 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_5_pulley_reduced | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 1.066 mm | reported |
| Recorded sweeps with pushed lines and outliers | hangprinter_3 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.8893 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_4 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.386 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_5 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.4786 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_5_pulley_reduced | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.8419 mm | passed |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_3 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.6888 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_4 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 0.9175 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_5 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 1.363 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_5_pulley_reduced | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 1.643 mm | reported |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_3 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 3.52 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_4 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 4.286 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_5 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 4.404 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_5_pulley_reduced | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 7.39 mm | passed |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_3 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 7.616 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_4 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 10.92 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_5 | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 11.27 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_5_pulley_reduced | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | 19.34 mm | reported |

## Package benchmark history

| Series | Revision | Measurement | Outcome | Experiment |
|---|---|---|---|---|
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [ed618ea9](https://github.com/tobbelobb/hp-sim5/commit/ed618ea96b053d5fd705787745720c067b980f8f) | [13.5 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `5d3d9bd704cc` |
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [dcb3dc8f](https://github.com/tobbelobb/hp-sim5/commit/dcb3dc8f943bc5994f29b696c344c9e7c9e398d7) | [33.2 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `10ab7d7f482c` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7fe467a115e3` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a4c02c1b1de9` |
| HP5r worn wheels, seed 1, continued loading · Bearing-only top-Z bias | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [-2.33397 mm](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | failed | `91cfc1ca0e94` |
| HP5r worn wheels, seed 1, continued loading · Compliance probe EA bias with worn wheels | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [2.27 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | reported | `91cfc1ca0e94` |
| Autocal SpoolStack vs Rust SpoolEnd (451-step oscillatory) · Sim–autocal ideal winding parity | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [1.86162e-12 mm](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | passed | `79f8f71482b7` |
| COPacabana K=0.25 unified S5/S6 matched G1 H2 (rrf_simulator -> hp-sim-3d) · Closed-loop COPacabana K=0.25 RMS tracking error | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [0.132517 mm](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | reported | `4a4631b87363` |
| DaRUS-5171 WC180/DP75 compiled spool_history.h (RRF float64) · DaRUS-5171 WC180/DP75 held-out cyclic LSV error | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [-41.4672 ppm](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | reported | `f7c8a445673b` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `1da89553e6a8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ab0be3f3fb49` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [e34b5a23](https://github.com/tobbelobb/hp-sim5/commit/e34b5a23e21a77f1292a0910824fe352b9193745) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3f557837f0fa` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [e34b5a23](https://github.com/tobbelobb/hp-sim5/commit/e34b5a23e21a77f1292a0910824fe352b9193745) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `937921a4f60f` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c433ef56](https://github.com/tobbelobb/hp-sim5/commit/c433ef5674950d7874a9426ea6d36514d58c9548) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `369b98ff17b8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c433ef56](https://github.com/tobbelobb/hp-sim5/commit/c433ef5674950d7874a9426ea6d36514d58c9548) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `07a6d0e8245d` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c71ff0b7](https://github.com/tobbelobb/hp-sim5/commit/c71ff0b7cfeac5586ab0bfd6dd2b76bdc42eef4d) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4987d129b29c` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c71ff0b7](https://github.com/tobbelobb/hp-sim5/commit/c71ff0b7cfeac5586ab0bfd6dd2b76bdc42eef4d) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3f4c43de0f59` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a691c7f1](https://github.com/tobbelobb/hp-sim5/commit/a691c7f12e4d978a101393cb9c23a769eb4c73b4) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a19fb21db44d` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a691c7f1](https://github.com/tobbelobb/hp-sim5/commit/a691c7f12e4d978a101393cb9c23a769eb4c73b4) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a6f2ea16a2c1` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [092831d9](https://github.com/tobbelobb/hp-sim5/commit/092831d9d6b0574cef42f2005d34a60d5352d1a3) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `07a1cffd4b05` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [092831d9](https://github.com/tobbelobb/hp-sim5/commit/092831d9d6b0574cef42f2005d34a60d5352d1a3) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `86c290669d76` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [37de36db](https://github.com/tobbelobb/hp-sim5/commit/37de36db31fef7a34ca990af7781ee0497fc8ee8) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `57b50299176f` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [37de36db](https://github.com/tobbelobb/hp-sim5/commit/37de36db31fef7a34ca990af7781ee0497fc8ee8) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `74463437c033` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [db4f7425](https://github.com/tobbelobb/hp-sim5/commit/db4f74258e15fb329a61e822bd355d9d16bc3781) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `e4110b77a0c1` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [db4f7425](https://github.com/tobbelobb/hp-sim5/commit/db4f74258e15fb329a61e822bd355d9d16bc3781) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `afd2b3b1482d` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [358dacf3](https://github.com/tobbelobb/hp-sim5/commit/358dacf3b6559df81fd84e0b0fe5041915809d6a) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `37b30892b8a4` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [358dacf3](https://github.com/tobbelobb/hp-sim5/commit/358dacf3b6559df81fd84e0b0fe5041915809d6a) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `dab3bf7dc0a6` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [49f5d048](https://github.com/tobbelobb/hp-sim5/commit/49f5d048c7b7d1b65d783d4147c7368b5533dfb9) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `64b515e419bb` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [49f5d048](https://github.com/tobbelobb/hp-sim5/commit/49f5d048c7b7d1b65d783d4147c7368b5533dfb9) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7c4a27a4c831` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f4f39d18](https://github.com/tobbelobb/hp-sim5/commit/f4f39d1852d021e558571dc4d7cb3111c017e539) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `5af9c8b9aabb` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f4f39d18](https://github.com/tobbelobb/hp-sim5/commit/f4f39d1852d021e558571dc4d7cb3111c017e539) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0ecb9c87f230` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [470ead23](https://github.com/tobbelobb/hp-sim5/commit/470ead23f74d18be21b3032b3b5b9b91b8bf09ae) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `b2f24de18664` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [470ead23](https://github.com/tobbelobb/hp-sim5/commit/470ead23f74d18be21b3032b3b5b9b91b8bf09ae) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `f3ac09dbade3` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [88370f8f](https://github.com/tobbelobb/hp-sim5/commit/88370f8f5361a328235fe393b58d0ff2b4f33855) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `00ec5d69d590` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [88370f8f](https://github.com/tobbelobb/hp-sim5/commit/88370f8f5361a328235fe393b58d0ff2b4f33855) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `342c64a6f54e` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d12873c5](https://github.com/tobbelobb/hp-sim5/commit/d12873c5751f168cad5ee531a3a99bbf5805c7a6) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `259eff0fce43` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d12873c5](https://github.com/tobbelobb/hp-sim5/commit/d12873c5751f168cad5ee531a3a99bbf5805c7a6) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `c5743f9a87c7` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [8b01dd56](https://github.com/tobbelobb/hp-sim5/commit/8b01dd5667ca5089b232e0fa81d6f58b641e49d2) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `db419e971a94` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [8b01dd56](https://github.com/tobbelobb/hp-sim5/commit/8b01dd5667ca5089b232e0fa81d6f58b641e49d2) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ee1389433bb3` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `2b23f8ec1d92` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `e876c440f45b` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [99dde08b](https://github.com/tobbelobb/hp-sim5/commit/99dde08b92e786c8f2a487f78d4ff58a9d8bb9fe) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `454dcb1f4c67` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [99dde08b](https://github.com/tobbelobb/hp-sim5/commit/99dde08b92e786c8f2a487f78d4ff58a9d8bb9fe) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `87119520194e` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [b42c8999](https://github.com/tobbelobb/hp-sim5/commit/b42c89999d3b9301e77d0f88544677359d37060f) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ed9562586548` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [b42c8999](https://github.com/tobbelobb/hp-sim5/commit/b42c89999d3b9301e77d0f88544677359d37060f) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4302feeb3231` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [418e8599](https://github.com/tobbelobb/hp-sim5/commit/418e8599df412d42e4b6b63cd8244121e8b7c099) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `fdd2811c429e` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [418e8599](https://github.com/tobbelobb/hp-sim5/commit/418e8599df412d42e4b6b63cd8244121e8b7c099) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `eef64fd0c080` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f5632c7d](https://github.com/tobbelobb/hp-sim5/commit/f5632c7d5ffef27b5391571fdc205833a20e813c) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `aa312e7259ca` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f5632c7d](https://github.com/tobbelobb/hp-sim5/commit/f5632c7d5ffef27b5391571fdc205833a20e813c) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `61e6982c70a4` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [38c51326](https://github.com/tobbelobb/hp-sim5/commit/38c51326d09fd41e017a5cb4a5c3b3636150047d) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cec43bf47758` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [38c51326](https://github.com/tobbelobb/hp-sim5/commit/38c51326d09fd41e017a5cb4a5c3b3636150047d) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `d7fc0e925d68` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a6fe9800](https://github.com/tobbelobb/hp-sim5/commit/a6fe980096bf68868284ede9db18270ee7953396) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cfda5b19e26e` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a6fe9800](https://github.com/tobbelobb/hp-sim5/commit/a6fe980096bf68868284ede9db18270ee7953396) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3dcb33d480b0` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [fd4e957e](https://github.com/tobbelobb/hp-sim5/commit/fd4e957ebb03c4adb7906108ca72e1aa04573d1c) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `5b4d5bd5175d` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [fd4e957e](https://github.com/tobbelobb/hp-sim5/commit/fd4e957ebb03c4adb7906108ca72e1aa04573d1c) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `67ab0b631ff8` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [3230f661](https://github.com/tobbelobb/hp-sim5/commit/3230f66195ed67f09b27ebcb286950478cce3314) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cda6378d2096` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [3230f661](https://github.com/tobbelobb/hp-sim5/commit/3230f66195ed67f09b27ebcb286950478cce3314) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `1047c78728c6` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c4147844](https://github.com/tobbelobb/hp-sim5/commit/c41478444c30a5e48ef379c7f1751140fd967a24) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `71fbfe73505d` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c4147844](https://github.com/tobbelobb/hp-sim5/commit/c41478444c30a5e48ef379c7f1751140fd967a24) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `f7313ecbef3b` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d5a9797b](https://github.com/tobbelobb/hp-sim5/commit/d5a9797b2054bfa2a74a0f641da48e309bec5624) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `6b42bbf46ed2` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d5a9797b](https://github.com/tobbelobb/hp-sim5/commit/d5a9797b2054bfa2a74a0f641da48e309bec5624) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0380996c3088` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [36dd731c](https://github.com/tobbelobb/hp-sim5/commit/36dd731c5c4eea41cc418c11ffef63f91414d184) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4d5b34de44c9` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [36dd731c](https://github.com/tobbelobb/hp-sim5/commit/36dd731c5c4eea41cc418c11ffef63f91414d184) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `6d781d9fb4f5` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5cde9769](https://github.com/tobbelobb/hp-sim5/commit/5cde976911813a994c23581c1bb27bc88d41d10e) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ed2147e17090` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5cde9769](https://github.com/tobbelobb/hp-sim5/commit/5cde976911813a994c23581c1bb27bc88d41d10e) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `880196f41b48` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `fa39ab036eaf` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `8095a848e636` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [85b5241a](https://github.com/tobbelobb/hp-sim5/commit/85b5241a1c559b19ef352ebf4033ded2919249b9) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `893734ba866e` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [85b5241a](https://github.com/tobbelobb/hp-sim5/commit/85b5241a1c559b19ef352ebf4033ded2919249b9) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `bf6454e3a069` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [42bd07f7](https://github.com/tobbelobb/hp-sim5/commit/42bd07f7ab605cf634de412ab9643cfbb9ca9718) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `61d8cb3bfa12` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [42bd07f7](https://github.com/tobbelobb/hp-sim5/commit/42bd07f7ab605cf634de412ab9643cfbb9ca9718) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ac7e853aa46e` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [252e6fdc](https://github.com/tobbelobb/hp-sim5/commit/252e6fdc632dad1613030ff8cbbc1ab37e81f8d4) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `041ccb7468d1` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [252e6fdc](https://github.com/tobbelobb/hp-sim5/commit/252e6fdc632dad1613030ff8cbbc1ab37e81f8d4) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `dcb6011e91ca` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [805c7c76](https://github.com/tobbelobb/hp-sim5/commit/805c7c760fb6dc5941facaa50effab97554cc0e3) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `62de0686c19e` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [805c7c76](https://github.com/tobbelobb/hp-sim5/commit/805c7c760fb6dc5941facaa50effab97554cc0e3) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `1afff69f44e8` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [fceed731](https://github.com/tobbelobb/hp-sim5/commit/fceed731f94fbe94e0b9c334f8b51f5923eae87e) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7b78f7bae028` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [fceed731](https://github.com/tobbelobb/hp-sim5/commit/fceed731f94fbe94e0b9c334f8b51f5923eae87e) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3bc306775bcb` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2f337256](https://github.com/tobbelobb/hp-sim5/commit/2f337256aa425e134ba061cbf04bccccb1b030c6) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `378b7fd86e26` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2f337256](https://github.com/tobbelobb/hp-sim5/commit/2f337256aa425e134ba061cbf04bccccb1b030c6) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `b20f31f5d8cf` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a6d10e83](https://github.com/tobbelobb/hp-sim5/commit/a6d10e8324dd165562c26411a3f70634ae6c63f2) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `906b9f9b20d4` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a6d10e83](https://github.com/tobbelobb/hp-sim5/commit/a6d10e8324dd165562c26411a3f70634ae6c63f2) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cc7e7490d339` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d60e4cdb](https://github.com/tobbelobb/hp-sim5/commit/d60e4cdb6156aead05dad9fffcd2e54844ae2140) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `593900351e6c` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d60e4cdb](https://github.com/tobbelobb/hp-sim5/commit/d60e4cdb6156aead05dad9fffcd2e54844ae2140) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `6d7d8219e654` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [08803f12](https://github.com/tobbelobb/hp-sim5/commit/08803f127a6798fd12dadba86cc9d12126d03ed0) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0ac1edab21d6` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [08803f12](https://github.com/tobbelobb/hp-sim5/commit/08803f127a6798fd12dadba86cc9d12126d03ed0) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `dee8b474d8d9` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d47d3d08](https://github.com/tobbelobb/hp-sim5/commit/d47d3d087a22a651e8dc05202eb0351589d4399c) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `6b7f42dad9ea` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d47d3d08](https://github.com/tobbelobb/hp-sim5/commit/d47d3d087a22a651e8dc05202eb0351589d4399c) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7a98e055e359` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [3a48e2d4](https://github.com/tobbelobb/hp-sim5/commit/3a48e2d43f379d66b3447a368bb4cd21a6224782) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `c4f9fedc6b3f` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [3a48e2d4](https://github.com/tobbelobb/hp-sim5/commit/3a48e2d43f379d66b3447a368bb4cd21a6224782) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `dd6d8fb2fe69` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [df232dd1](https://github.com/tobbelobb/hp-sim5/commit/df232dd1830e42ae98dfbec28fa7fb4e3ec5d5b2) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `00c98073f9b6` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [df232dd1](https://github.com/tobbelobb/hp-sim5/commit/df232dd1830e42ae98dfbec28fa7fb4e3ec5d5b2) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `f0480f1f8430` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [12f6364b](https://github.com/tobbelobb/hp-sim5/commit/12f6364be91135be9f68636e82884649b1ef9e60) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cec66c555ad5` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [12f6364b](https://github.com/tobbelobb/hp-sim5/commit/12f6364be91135be9f68636e82884649b1ef9e60) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4f507f93dc7b` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [94e1c9fb](https://github.com/tobbelobb/hp-sim5/commit/94e1c9fb600440caf1b9eb3ce7acb145a65ce923) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `63cc93a561a5` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [94e1c9fb](https://github.com/tobbelobb/hp-sim5/commit/94e1c9fb600440caf1b9eb3ce7acb145a65ce923) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cc5d99f0bc85` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a1f01b1](https://github.com/tobbelobb/hp-sim5/commit/5a1f01b181268b1dff7d33ea951213a4d1420e7b) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `27e0f0b7926a` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a1f01b1](https://github.com/tobbelobb/hp-sim5/commit/5a1f01b181268b1dff7d33ea951213a4d1420e7b) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `14d5a51431a0` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [3449333f](https://github.com/tobbelobb/hp-sim5/commit/3449333f565b2cb178da3cd3eb45c267b42b1728) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a9ba004a7da6` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [3449333f](https://github.com/tobbelobb/hp-sim5/commit/3449333f565b2cb178da3cd3eb45c267b42b1728) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a6d17e58ef85` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [20ad2c0c](https://github.com/tobbelobb/hp-sim5/commit/20ad2c0c5254e5d1194543675c3f9a38583dcbd8) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `c2f0bf42b7e4` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [20ad2c0c](https://github.com/tobbelobb/hp-sim5/commit/20ad2c0c5254e5d1194543675c3f9a38583dcbd8) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3444af90ae9f` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [8f8a4072](https://github.com/tobbelobb/hp-sim5/commit/8f8a40722bc2ef73326cc9907d21bf26fe7ffb14) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `62cc27069de5` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [8f8a4072](https://github.com/tobbelobb/hp-sim5/commit/8f8a40722bc2ef73326cc9907d21bf26fe7ffb14) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `10a2dc864502` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5479a4c4](https://github.com/tobbelobb/hp-sim5/commit/5479a4c401d6340a248314d847d0135b82ae52be) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `f9dcd8809885` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5479a4c4](https://github.com/tobbelobb/hp-sim5/commit/5479a4c401d6340a248314d847d0135b82ae52be) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `6644754838e9` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [75f4ee36](https://github.com/tobbelobb/hp-sim5/commit/75f4ee368da436bb28c89126f137e3ca8c5d0e41) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `9654739b8eb7` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [75f4ee36](https://github.com/tobbelobb/hp-sim5/commit/75f4ee368da436bb28c89126f137e3ca8c5d0e41) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `6859bb63fbc1` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [afb32c69](https://github.com/tobbelobb/hp-sim5/commit/afb32c6951d0960e71d7cb4bb0aeea9fe08ffa3a) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `f7a87d41e682` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [afb32c69](https://github.com/tobbelobb/hp-sim5/commit/afb32c6951d0960e71d7cb4bb0aeea9fe08ffa3a) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0d13ea7a762e` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [46c711cc](https://github.com/tobbelobb/hp-sim5/commit/46c711ccc67e026830fe11d9983804eb87c4edff) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `c83e26fa3443` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [46c711cc](https://github.com/tobbelobb/hp-sim5/commit/46c711ccc67e026830fe11d9983804eb87c4edff) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `868c9b72f90d` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [35d7d994](https://github.com/tobbelobb/hp-sim5/commit/35d7d9945d757ce3525f22555d4cb66cc09e761c) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `8a07df2131eb` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [35d7d994](https://github.com/tobbelobb/hp-sim5/commit/35d7d9945d757ce3525f22555d4cb66cc09e761c) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0f2de8e02725` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [05df543e](https://github.com/tobbelobb/hp-sim5/commit/05df543e3538d8dd41949ed4b4e3ab4ab37bac67) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `56dd893573c2` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [05df543e](https://github.com/tobbelobb/hp-sim5/commit/05df543e3538d8dd41949ed4b4e3ab4ab37bac67) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `d6ccedbf72b3` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [38b7c370](https://github.com/tobbelobb/hp-sim5/commit/38b7c3709b6da4891459c985ece8b72ce3aafaa0) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `8eae97a70ac5` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [38b7c370](https://github.com/tobbelobb/hp-sim5/commit/38b7c3709b6da4891459c985ece8b72ce3aafaa0) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `b296909bbc4a` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [69a56b32](https://github.com/tobbelobb/hp-sim5/commit/69a56b32015ad6c1ba8e306382970c84b4f0cb25) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0f55a6c4943c` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [69a56b32](https://github.com/tobbelobb/hp-sim5/commit/69a56b32015ad6c1ba8e306382970c84b4f0cb25) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `10d62eaee49a` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [bb689800](https://github.com/tobbelobb/hp-sim5/commit/bb6898003a200601d4bb64cf208227891d7bf211) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4aecb750f419` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [bb689800](https://github.com/tobbelobb/hp-sim5/commit/bb6898003a200601d4bb64cf208227891d7bf211) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `fc148fd1d6f7` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | [49.8277 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `85246e295a94` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f9ad17f1](https://github.com/tobbelobb/hp-sim5/commit/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2) | [57.974 %](https://github.com/tobbelobb/hp-sim5/blob/f9ad17f1b4faf3cf266e96c9c9cf96bb0036daa2/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `d9f9f22de00d` |
