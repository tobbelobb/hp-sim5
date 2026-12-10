# Physics Completion

[Motion transform and spaces](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/Kinematics_spaces_lists.md#the-implemented-motion-transform) · [Activation gates, tests and evidence](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#overview-matrix)

Published dashboard with progress plots: https://tobbelobb.github.io/hp-sim5/physics/

## Coverage

| Defined | Sim | Flex | Fwd | RRF | Klipper | Autocal |
|---|---|---|---|---|---|---|
| 45 | 36 | 17 | 18 | 18 | 17 | 19 |

A layer counts a phenomenon when its overview-matrix cell is implemented (●) or gated (◐).

## Phenomenon inventory

| ID | Phenomenon | Sim | Flex | Fwd | RRF | Klipper | Autocal | Map gaps and exceptions |
|---|---|---|---|---|---|---|---|---|
| G1 | Anchor and attachment geometry | implemented | implemented | implemented | implemented | implemented | implemented | — |
| G2 | Reeving (U O N) | implemented | implemented | implemented | implemented | implemented | implemented | — |
| G3 | Guy wires and spring length (Y) | implemented | implemented | implemented | implemented | implemented | implemented | [A11](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a11) |
| G4 | Swivel pulleys | gated | gated | gated | gated | gated | gated | — |
| G5 | Encoder origin: home-tension stretch | implemented | implemented | gated | gated | gated | gated | [A7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a7), [A13](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a13) |
| G6 | Encoder origin: residual physical slack | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | diagnostic | [A13](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a13), [EX6](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex6) |
| G7 | Unequal strand sharing, slack strands on a shared spool | implemented | missing | missing | missing | missing | mitigation | [A8](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a8) |
| L1 | Linear line flex (intrinsic rope EA) | implemented | implemented | gated | gated | gated | implemented | [A7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a7), [A9](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a9), [A16](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a16), [A17](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a17) |
| L2 | Non-linear line flex (tension-dependent EA) | missing | missing | missing | missing | missing | diagnostic | [A9](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a9) |
| L3 | Structural compliance | gated | gated | gated | gated | gated | mixed | [A9](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a9), [A16](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a16) |
| L4 | Static tension distribution | implemented | implemented | gated | gated | gated | implemented | [A7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a7) |
| L5 | Viscous line damping | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex4) |
| L6 | Line hysteresis | gated | missing | missing | missing | missing | mixed | [A12](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a12), [A4](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a4) |
| L7 | Creep, permanent | gated | missing | missing | missing | missing | missing | [A12](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a12), [A4](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a4) |
| L8 | Catenary sag | exception | exception | exception | exception | exception | exception | [EX1](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex1) |
| L9 | Thermal elongation | missing | missing | missing | missing | missing | missing | [EX2](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex2) |
| S1 | Spool radius and gearing | implemented | implemented | implemented | implemented | implemented | mixed | — |
| S2 | Buildup and layering (Q) | gated | gated | gated | gated | gated | gated | [A5](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a5) |
| S3 | Radial flattening (K) | implemented | gated | gated | gated | gated | gated | [A7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a7), [A16](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a16), [EX5](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex5) |
| S4 | Strained storage (V) | implemented | gated | gated | gated | gated | gated | [A7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a7), [A16](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a16) |
| S5 | Winding history (LIFO by winding tension) | implemented | gated | gated | gated | gated | implemented | [A7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a7), [A15](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a15) |
| S6 | Initial storage tension | gated | gated | gated | gated | gated | gated | [A7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a7), [A13](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a13), [A15](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a15) |
| S7 | Dynamic slip, unwind/rewind asymmetry | missing | missing | missing | missing | missing | missing | — |
| S8 | Rope-on-drum friction ΔF_V | missing | missing | missing | missing | missing | missing | — |
| S9 | Radial crushing | missing | missing | missing | missing | missing | missing | — |
| S10 | Fleet-angle drag | missing | missing | missing | missing | missing | missing | — |
| B1 | Bearing friction ΔT_sheave | gated | gated | gated | diagnostic | diagnostic | gated | [A2](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a2), [A4](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a4) |
| B2 | Capstan friction at pinholes and rollers | gated | missing | missing | missing | missing | missing | [A10](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a10) |
| B3 | Pulley inertia | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex4) |
| B4 | Pre-sliding friction (LuGre) | missing | missing | missing | missing | missing | missing | — |
| E1 | Gravity and mover weight | implemented | implemented | implemented | gated | gated | implemented | [A7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a7) |
| E2 | Effector rotation | implemented | mitigation | missing | missing | missing | missing | [A8](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a8) |
| E3 | Effector inertia | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex4) |
| M1 | Open-loop stepper, missed steps | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | mitigation | [EX3](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex3) |
| M2 | Closed-loop servo | gated | proposed-exception | proposed-exception | proposed-exception | proposed-exception | missing | [EX3](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex3) |
| M3 | Torque-mode electromechanics | gated | not-applicable | not-applicable | interface | missing | diagnostic | — |
| M4 | Motor Coulomb friction and stiction | implemented | missing | missing | missing | missing | mitigation | [EX7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex7) |
| M5 | Windage | implemented | missing | missing | missing | missing | missing | [A10](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a10) |
| M6 | Cogging and force ripple | implemented | missing | missing | interface | missing | mixed | [EX7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex7) |
| M7 | Rotor inertia and mounted motors | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex4) |
| M8 | Force realisation, commanded vs actual tension | implemented | not-applicable | not-applicable | missing | missing | diagnostic | [A3](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a3), [EX8](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#ex8) |
| X1 | Encoder angle, unwrap and origin | implemented | not-applicable | implemented | implemented | implemented | implemented | — |
| X2 | Encoder noise and quantisation | missing | not-applicable | not-applicable | not-applicable | not-applicable | diagnostic | [A6](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a6) |
| X3 | Force readback (current → force) | implemented | not-applicable | not-applicable | gated | diagnostic | diagnostic | [A3](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md#a3) |
| X4 | Motor-step quantisation | gated | implemented | implemented | implemented | implemented | not-applicable | — |

## Work packages

| Package | Sim | Flex | Fwd | RRF | Klipper | Autocal | Parity | Physical evidence | Held-out |
|---|---|---|---|---|---|---|---|---|---|
| [B1 · Sheave friction](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/B1.md) | gated | gated | gated | diagnostic | diagnostic | gated | partial | indirect | partial |
| [S5-S6 · Winding history](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/S5-S6.md) | mixed | gated | gated | gated | gated | mixed | verified | indirect | partial |
| [M4-M6 · Motor friction and cogging](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/M4-M6.md) | implemented | missing | missing | mixed | missing | mixed | missing | indirect | missing |
| [M8-X3 · Force realization and readback](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/M8-X3.md) | implemented | not-applicable | not-applicable | mixed | mixed | diagnostic | partial | indirect | missing |
| [L6-L7 · Line hysteresis and creep](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/L6-L7.md) | gated | missing | missing | missing | missing | mixed | missing | literature | missing |
| [L1-L3-S3-S4 · Independent span, radius and strain limits](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/L1-L3-S3-S4.md) | mixed | mixed | gated | gated | gated | mixed | partial | indirect | missing |

## Work package overview

### [Sheave friction · B1](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/B1.md)

- **Established:** Five layers agree for a supplied contact state. The rig verifies force transfer at matched loads in both directions.
- **Remaining:** Estimate the forces on held ropes from available readings and recover worn top Z within 1.15 mm on a new run.
- **Ready:** Recover rope forces while the drum is held
- **Waiting on:** Observed distal-leg forces in place of simulator truth from M8/X3
- **Evidence:** Analytic reference, cross-layer parity and held-out validation partial; physical evidence indirect.

### [Winding history · S5/S6](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/S5-S6.md)

- **Established:** Independent storage and home tension; shared numerical winding law; one Autocal material-payout boundary.
- **Remaining:** Carry one home reference through Autocal; cover motion outside tracked commits.
- **Ready:** Record or flag winding across motion outside tracked commits; Carry one home-span reference through fit, probe and VarPro; Resolve Q with K/V exclusion and align default opt-in gates
- **Evidence:** Analytic reference and cross-layer parity verified; held-out validation partial; physical evidence indirect.

### [Motor friction and cogging · M4/M6](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/M4-M6.md)

- **Established:** Simulated friction and cogging in every mode; firmware compensation omitted under provisional EX7.
- **Remaining:** Bound position-mode error through servo saturation, separately from torque-mode force bias.
- **Ready:** Bound position-mode error from disturbance torque through servo saturation; Compare torque-mode force error over motor phases and a held-out reversal
- **Evidence:** Analytic reference partial; physical evidence indirect; cross-layer parity and held-out validation missing.

### [Force realization and readback · M8/X3](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/M8-X3.md)

- **Established:** Typed force stations, command provenance and simulator proximal readings through the Autocal winding replay.
- **Remaining:** Test simulator readings on held-out sweeps, then populate M569.8 readings.
- **Ready:** Test simulator readings on held-out sweeps; populate M569.8 readings; Carry individual distal-leg forces into Autocal, not only the mover total; Replace the 1:1 benchmark conversion with the per-axis motor transform; Bound the alpha_split probe bias on held-out predictions for EX8; Test shared C against rope-only and per-axis baselines on held-out sweeps; Explain post-step probe relaxation and bound its EA bias
- **Evidence:** Analytic reference and cross-layer parity partial; physical evidence indirect; held-out validation missing.

### [Line hysteresis and creep · L6/L7](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/L6-L7.md)

- **Established:** Simulated retained strain as a robustness case; Autocal hysteresis and transient fits stay diagnostic.
- **Remaining:** Restore per-path hysteresis settings and base retained strain on local rope strain.
- **Ready:** Restore per-path retention settings and base memory on local rope strain
- **Evidence:** Physical evidence from literature; analytic reference partial; cross-layer parity and held-out validation missing.

### [Independent span, radius and strain limits · L1/L3/S3/S4](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/work_packages/L1-L3-S3-S4.md)

- **Established:** Direct-line span, radius and strain fixtures are valid within their tested scope.
- **Remaining:** Fix mixed rest-length startup load and admit independent span and drum limits on all applicable paths.
- **Ready:** Fix mixed rest-length startup load in the scene baker; Admit independent span, radius and strain limits on all applicable paths; Verify ideal U²·N compliance conversion on a reduced route via shared payout
- **Evidence:** Analytic reference and cross-layer parity partial; physical evidence indirect; held-out validation missing.

## Dependencies

Milestones and their needs come from `milestones` in [status.json](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/physics/status.json). Solid arrows are unfinished needs; dotted arrows are satisfied.

```mermaid
flowchart LR
  subgraph M8_X3["Force realization and readback · M8/X3"]
    M8_X3_force_station["Done: Typed force stations and command provenance in the Autocal winding replay"]:::done
    M8_X3_simulator_readings["Done: Fill typed proximal readings from the simulator snapshot in the collector"]:::done
    M8_X3_typed_readings["Ready: Test simulator readings on held-out sweeps; populate M569.8 readings"]:::ready
    M8_X3_distal_legs["Ready: Carry individual distal-leg forces into Autocal, not only the mover total"]:::ready
    M8_X3_benchmark_conversion["Ready: Replace the 1:1 benchmark conversion with the per-axis motor transform"]:::ready
    M8_X3_ex8_bound["Ready: Bound the alpha_split probe bias on held-out predictions for EX8"]:::ready
    M8_X3_shared_compliance["Ready: Test shared C against rope-only and per-axis baselines on held-out sweeps"]:::ready
    M8_X3_probe_settling["Ready: Explain post-step probe relaxation and bound its EA bias"]:::ready
    M8_X3_hardware_readback["Deferred: Validate M569.8, proximal and distal forces and timing on hardware"]:::deferred
  end
  subgraph S5_S6["Winding history · S5/S6"]
    S5_S6_winding_law["Done: Shared numerical winding law with independent G5/S6 inputs"]:::done
    S5_S6_material_payout["Done: One Autocal material-payout boundary below sweep, probe and VarPro"]:::done
    S5_S6_unobserved_motion["Ready: Record or flag winding across motion outside tracked commits"]:::ready
    S5_S6_home_reference["Ready: Carry one home-span reference through fit, probe and VarPro"]:::ready
    S5_S6_default_gates["Ready: Resolve Q with K/V exclusion and align default opt-in gates"]:::ready
    S5_S6_hardware_validation["Deferred: Compare Hangprinter spool displacement and tension across reversals"]:::deferred
    S5_S6_slack_evidence["Deferred: Collect home-load, slack and print-datum evidence for the EX6 decision"]:::deferred
  end
  subgraph B1["Sheave friction · B1"]
    B1_transmission_law["Done: Shared passive-contact law with fixed-state parity in five layers"]:::done
    B1_held_contact_state["Ready: Recover rope forces while the drum is held"]:::ready
    B1_contact_transfer["Done: Check each pulley's force transfer at matched loads in both directions"]:::done
    B1_worn_top_z["Blocked: Recover worn top Z within 1.15 mm from observed forces, clean fit intact"]:::blocked
    B1_bearing_loss_hardware["Deferred: Separate physical bearing loss with synchronized hardware force sensing"]:::deferred
  end
  subgraph M4_M6["Motor friction and cogging · M4/M6"]
    M4_M6_simulated_disturbances["Done: Friction and cogging simulated in every mode"]:::done
    M4_M6_position_mode_bound["Ready: Bound position-mode error from disturbance torque through servo saturation"]:::ready
    M4_M6_torque_mode_bias["Ready: Compare torque-mode force error over motor phases and a held-out reversal"]:::ready
    M4_M6_ex7_envelope["Blocked: Submit the measured disturbance envelope for the EX7 decision"]:::blocked
  end
  subgraph L6_L7["Line hysteresis and creep · L6/L7"]
    L6_L7_robustness_case["Done: Retained strain simulated as a robustness case; Autocal fits diagnostic"]:::done
    L6_L7_per_path_retention["Ready: Restore per-path retention settings and base memory on local rope strain"]:::ready
    L6_L7_hardware_identification["Deferred: Identify hysteresis and creep in load-hold-unload cycles on hardware"]:::deferred
  end
  subgraph L1_L3_S3_S4["Independent span, radius and strain limits · L1/L3/S3/S4"]
    L1_L3_S3_S4_direct_line_fixtures["Done: Direct-line span, radius and strain fixtures within their tested scope"]:::done
    L1_L3_S3_S4_scene_initialization["Ready: Fix mixed rest-length startup load in the scene baker"]:::ready
    L1_L3_S3_S4_independent_limits["Ready: Admit independent span, radius and strain limits on all applicable paths"]:::ready
    L1_L3_S3_S4_reeving_conversion["Ready: Verify ideal U²·N compliance conversion on a reduced route via shared payout"]:::ready
  end
  S5_S6_material_payout -.-> B1_contact_transfer
  B1_contact_transfer -.-> B1_worn_top_z
  B1_held_contact_state --> B1_worn_top_z
  M8_X3_distal_legs --> B1_worn_top_z
  M8_X3_hardware_readback --> B1_bearing_loss_hardware
  M8_X3_force_station -.-> S5_S6_material_payout
  S5_S6_material_payout -.-> S5_S6_home_reference
  M8_X3_hardware_readback --> S5_S6_hardware_validation
  S5_S6_home_reference --> S5_S6_slack_evidence
  M8_X3_hardware_readback --> S5_S6_slack_evidence
  M8_X3_force_station -.-> M4_M6_torque_mode_bias
  B1_transmission_law -.-> M4_M6_torque_mode_bias
  M4_M6_position_mode_bound --> M4_M6_ex7_envelope
  M4_M6_torque_mode_bias --> M4_M6_ex7_envelope
  M8_X3_force_station -.-> M8_X3_simulator_readings
  M8_X3_simulator_readings -.-> M8_X3_typed_readings
  M8_X3_simulator_readings -.-> M8_X3_distal_legs
  M8_X3_typed_readings --> M8_X3_hardware_readback
  S5_S6_material_payout -.-> L1_L3_S3_S4_reeving_conversion
  classDef done fill:#1c2b27,stroke:#4f7f6f,color:#b0beb6
  classDef ready fill:#14302a,stroke:#8be3c5,stroke-width:2px,color:#f2f5ee
  classDef blocked fill:#2b2618,stroke:#e6c997,stroke-dasharray:5 4,color:#f2f5ee
  classDef deferred fill:#192321,stroke:#5a6b64,stroke-dasharray:2 3,color:#b0beb6
```

### Ready

Every need is done, so none waits for another milestone's result. Ready is not a promise that they can safely run at the same time: two may change the same code or contract. Milestones that address the same map gap are marked.

- B1 · Recover rope forces while the drum is held (1 downstream)
- M4/M6 · Bound position-mode error from disturbance torque through servo saturation (1 downstream)
- M4/M6 · Compare torque-mode force error over motor phases and a held-out reversal (1 downstream)
- M8/X3 · Carry individual distal-leg forces into Autocal, not only the mover total (1 downstream; coordinate with M8/X3 · Test simulator readings on held-out sweeps; populate M569.8 readings)
- M8/X3 · Test simulator readings on held-out sweeps; populate M569.8 readings (4 downstream, 4 of them deferred; coordinate with M8/X3 · Carry individual distal-leg forces into Autocal, not only the mover total)
- S5/S6 · Carry one home-span reference through fit, probe and VarPro (1 downstream, 1 of them deferred)
- S5/S6 · Record or flag winding across motion outside tracked commits
- S5/S6 · Resolve Q with K/V exclusion and align default opt-in gates
- M8/X3 · Replace the 1:1 benchmark conversion with the per-axis motor transform
- M8/X3 · Bound the alpha_split probe bias on held-out predictions for EX8
- M8/X3 · Test shared C against rope-only and per-axis baselines on held-out sweeps
- M8/X3 · Explain post-step probe relaxation and bound its EA bias
- L6/L7 · Restore per-path retention settings and base memory on local rope strain
- L1/L3/S3/S4 · Fix mixed rest-length startup load in the scene baker (coordinate with L1/L3/S3/S4 · Admit independent span, radius and strain limits on all applicable paths; L1/L3/S3/S4 · Verify ideal U²·N compliance conversion on a reduced route via shared payout)
- L1/L3/S3/S4 · Admit independent span, radius and strain limits on all applicable paths (coordinate with L1/L3/S3/S4 · Fix mixed rest-length startup load in the scene baker; L1/L3/S3/S4 · Verify ideal U²·N compliance conversion on a reduced route via shared payout)
- L1/L3/S3/S4 · Verify ideal U²·N compliance conversion on a reduced route via shared payout (coordinate with L1/L3/S3/S4 · Fix mixed rest-length startup load in the scene baker; L1/L3/S3/S4 · Admit independent span, radius and strain limits on all applicable paths)

### Waiting on other packages

- B1 · Recover worn top Z within 1.15 mm from observed forces, clean fit intact waits for Observed distal-leg forces in place of simulator truth (M8/X3 · Carry individual distal-leg forces into Autocal, not only the mover total, ready)
- B1 · Separate physical bearing loss with synchronized hardware force sensing waits for Synchronized proximal and platform-side force measurement (M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware, deferred)
- S5/S6 · Compare Hangprinter spool displacement and tension across reversals waits for Independent tension measured on the payout clock (M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware, deferred)
- S5/S6 · Collect home-load, slack and print-datum evidence for the EX6 decision waits for Synchronized hardware force measurement of home load (M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware, deferred)

### Blocking progress

- B1 · Recover rope forces while the drum is held (ready; 1 downstream). Needed by: B1 · Recover worn top Z within 1.15 mm from observed forces, clean fit intact needs Held-contact state or observable correction for reversals
- M4/M6 · Bound position-mode error from disturbance torque through servo saturation (ready; 1 downstream). Needed by: M4/M6 · Submit the measured disturbance envelope for the EX7 decision needs Position-mode saturation bound
- M4/M6 · Compare torque-mode force error over motor phases and a held-out reversal (ready; 1 downstream). Needed by: M4/M6 · Submit the measured disturbance envelope for the EX7 decision needs Torque-mode force-error comparison
- M8/X3 · Carry individual distal-leg forces into Autocal, not only the mover total (ready; 1 downstream). Needed by: B1 · Recover worn top Z within 1.15 mm from observed forces, clean fit intact needs Observed distal-leg forces in place of simulator truth
- M8/X3 · Test simulator readings on held-out sweeps; populate M569.8 readings (ready; 4 downstream, 4 of them deferred). Needed by: M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware needs Collector that records typed M569.8 readings
- M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware (deferred; 3 downstream, 3 of them deferred). Needed by: B1 · Separate physical bearing loss with synchronized hardware force sensing needs Synchronized proximal and platform-side force measurement; S5/S6 · Compare Hangprinter spool displacement and tension across reversals needs Independent tension measured on the payout clock; S5/S6 · Collect home-load, slack and print-datum evidence for the EX6 decision needs Synchronized hardware force measurement of home load
- S5/S6 · Carry one home-span reference through fit, probe and VarPro (ready; 1 downstream, 1 of them deferred). Needed by: S5/S6 · Collect home-load, slack and print-datum evidence for the EX6 decision needs Consistent home reference for comparing measured slack with the fitted intercept

### Satisfied dependencies

- B1 · Check each pulley's force transfer at matched loads in both directions: Shared material payout, so each contact drop is applied once, done in S5/S6 · One Autocal material-payout boundary below sweep, probe and VarPro
- B1 · Recover worn top Z within 1.15 mm from observed forces, clean fit intact: Validated per-contact force transfer, done in B1 · Check each pulley's force transfer at matched loads in both directions
- S5/S6 · One Autocal material-payout boundary below sweep, probe and VarPro: Typed force-station contract for the winding replay, done in M8/X3 · Typed force stations and command provenance in the Autocal winding replay
- S5/S6 · Carry one home-span reference through fit, probe and VarPro: Shared material replay boundary, done in S5/S6 · One Autocal material-payout boundary below sweep, probe and VarPro
- M4/M6 · Compare torque-mode force error over motor phases and a held-out reversal: Observation boundary separating drive torque from shaft losses, done in M8/X3 · Typed force stations and command provenance in the Autocal winding replay
- M4/M6 · Compare torque-mode force error over motor phases and a held-out reversal: Contact drop kept separate from motor friction, done in B1 · Shared passive-contact law with fixed-state parity in five layers
- M8/X3 · Fill typed proximal readings from the simulator snapshot in the collector: Typed reading contract, done in M8/X3 · Typed force stations and command provenance in the Autocal winding replay
- M8/X3 · Test simulator readings on held-out sweeps; populate M569.8 readings: Collector readings from the simulator snapshot, done in M8/X3 · Fill typed proximal readings from the simulator snapshot in the collector
- M8/X3 · Carry individual distal-leg forces into Autocal, not only the mover total: Collector readings from the simulator snapshot, done in M8/X3 · Fill typed proximal readings from the simulator snapshot in the collector
- L1/L3/S3/S4 · Verify ideal U²·N compliance conversion on a reduced route via shared payout: Shared Autocal material payout, done in S5/S6 · One Autocal material-payout boundary below sweep, probe and VarPro

### Deferred

- B1 · Separate physical bearing loss with synchronized hardware force sensing (still needs M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware)
- S5/S6 · Compare Hangprinter spool displacement and tension across reversals (still needs M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware)
- S5/S6 · Collect home-load, slack and print-datum evidence for the EX6 decision (still needs S5/S6 · Carry one home-span reference through fit, probe and VarPro; M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware)
- M8/X3 · Validate M569.8, proximal and distal forces and timing on hardware (still needs M8/X3 · Test simulator readings on held-out sweeps; populate M569.8 readings)
- L6/L7 · Identify hysteresis and creep in load-hold-unload cycles on hardware

## Metrics and baselines

| Metric | Reported reference | Direction | Evidence |
|---|---|---|---|
| Bearing-only top-Z bias | −5.84 mm | Toward zero | [ablation](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-01-timeseries-compliance-sysid/report.md), [b1-live-continued](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Compliance probe EA bias with worn wheels | +33.2% | Toward zero | [worn](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-03-pr149-worn-regression/report.md), [b1-live-continued](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Sim–autocal ideal winding parity | ≤10⁻⁹ mm | Preserve | [parity](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-03-pr149-autocal-fixes/report.md), [s5-s6-contract](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/tests/fixtures/kinematics/spool_history.json), [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| Archived HP5r winding correction error | 0.028 mm RMS | Reduce | [winding](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-02-s5-winding-history/report.md) |
| Closed-loop COPacabana K=0.25 RMS tracking error | 0.931 mm RMS (instantaneous) → 0.133 mm RMS (unified S5/S6 matched G1 H2; 0.290 mm native G1) | Reduce | [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| DaRUS-5171 WC180/DP75 held-out cyclic LSV error | −2057.6 ppm (instantaneous) → −41.5 ppm (RRF float64) | Toward zero | [spool-lab](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus5171_ropes.rs), [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| Realized-force probe bias | About ±4% | Measure and reduce | [probe](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/topics/autocal-stretch.md) |
| COPacabana payload sag discrepancy | 50–58% | Explain before fitting | [sag](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/tests/fixtures/reference_data/darus4614_planeA.csv), [sag-replay](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) |
| Position-mode motor-friction error | Unknown | Establish bound | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md) |
| Real Hangprinter hysteresis parameters | Unknown | Measure and identify | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/PHYSICS_implementation_map.md), [nuisance](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-02-a1-nuisance-audit/report.md) |
| Whole-run reflector error | CircPath 27.7 mm mean RMS; PlaneA 16.0 mm encoder-driven | Lower is closer | [circpath](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/tests/fixtures/reference_data/circpath/README.md), [planea-replay](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/scripts/reference_data/validate_4614_replay.mjs) |
| CircPath path error per case | 24.0–32.0 mm RMS | Lower is closer | [circpath](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/tests/fixtures/reference_data/circpath/README.md) |
| PlaneA settled pose error, ISO 9283 P1–P5 | 1.7 mm at P1, 16–20 mm at P2–P5 | Lower is closer | [planea-replay](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/scripts/reference_data/validate_4614_replay.mjs) |
| Recorded sweeps, undisturbed | Limit minus 0.5 mm | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with pushed lines and outliers | 1.2–1.8 mm limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.05 mm encoder noise | No limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.2 mm encoder noise | No rejected points | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.5 mm encoder noise | No limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/autocal/tools/robustness_benchmark.py) |

## Latest progress measurements

| Metric | Series | Revision | Value | Outcome |
|---|---|---|---|---|
| CircPath path error per case | 20_Std_Load13900 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 27.31 mm | passed |
| CircPath path error per case | 40_Apc_Load13900_V25 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 26.92 mm | passed |
| CircPath path error per case | 41_Apc_Load13900_V50 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 24.7 mm | passed |
| CircPath path error per case | 42_Apc_Load13900_V75 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 24 mm | passed |
| CircPath path error per case | 10_Std_Load29100 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 31.96 mm | passed |
| CircPath path error per case | 30_Apc_Load29100_V25 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 30.43 mm | passed |
| CircPath path error per case | 31_Apc_Load29100_V50 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 30.23 mm | passed |
| CircPath path error per case | 32_Apc_Load29100_V75 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 26.05 mm | passed |
| Whole-run reflector error | CircPath simulator, mean of 8 cases | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 27.7 mm | reported |
| Whole-run reflector error | CircPath rigid controller pose, mean of 8 cases | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 30.24 mm | reported |
| Whole-run reflector error | PlaneA encoder-driven replay | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 16.03 mm | passed |
| PlaneA settled pose error, ISO 9283 P1–P5 | P1 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 1.746 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P2 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 16.11 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P3 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 18.77 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P4 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 19.89 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P5 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 20.43 mm | reported |
| Whole-run reflector error | PlaneA firmware-commanded replay | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 25.52 mm | passed |
| Whole-run reflector error | PlaneA rigid controller pose | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 27.04 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_3 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 1.035 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_4 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 0.6919 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_5 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 1.029 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_5_pulley_reduced | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 1.594 mm | reported |
| Recorded sweeps with pushed lines and outliers | hangprinter_3 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 1.118 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_4 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 0.7385 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_5 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 0.8814 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_5_pulley_reduced | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 1.391 mm | passed |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_3 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 0.9392 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_4 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 1.316 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_5 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 1.992 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_5_pulley_reduced | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 3.134 mm | reported |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_3 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 3.508 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_4 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 4.665 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_5 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 5.99 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_5_pulley_reduced | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 8.522 mm | passed |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_3 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 9.189 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_4 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 11.23 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_5 | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 13.64 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_5_pulley_reduced | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | 19.42 mm | reported |

## Package benchmark history

| Series | Revision | Measurement | Outcome | Experiment |
|---|---|---|---|---|
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [ed618ea9](https://github.com/tobbelobb/hp-sim5/commit/ed618ea96b053d5fd705787745720c067b980f8f) | [13.5 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `5d3d9bd704cc` |
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [dcb3dc8f](https://github.com/tobbelobb/hp-sim5/commit/dcb3dc8f943bc5994f29b696c344c9e7c9e398d7) | [33.2 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `10ab7d7f482c` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7fe467a115e3` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a4c02c1b1de9` |
| HP5r worn wheels, seed 1, continued loading · Bearing-only top-Z bias | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [-2.33397 mm](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | failed | `91cfc1ca0e94` |
| HP5r worn wheels, seed 1, continued loading · Compliance probe EA bias with worn wheels | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [2.27 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | reported | `91cfc1ca0e94` |
| Autocal SpoolStack vs Rust SpoolEnd (451-step oscillatory) · Sim–autocal ideal winding parity | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [1.86162e-12 mm](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | passed | `79f8f71482b7` |
| COPacabana K=0.25 unified S5/S6 matched G1 H2 (rrf_simulator -> hp-sim-3d) · Closed-loop COPacabana K=0.25 RMS tracking error | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [0.132517 mm](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | reported | `4a4631b87363` |
| DaRUS-5171 WC180/DP75 compiled spool_history.h (RRF float64) · DaRUS-5171 WC180/DP75 held-out cyclic LSV error | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [-41.4672 ppm](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | reported | `f7c8a445673b` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `1da89553e6a8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ab0be3f3fb49` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [e34b5a23](https://github.com/tobbelobb/hp-sim5/commit/e34b5a23e21a77f1292a0910824fe352b9193745) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3f557837f0fa` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [e34b5a23](https://github.com/tobbelobb/hp-sim5/commit/e34b5a23e21a77f1292a0910824fe352b9193745) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `937921a4f60f` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c433ef56](https://github.com/tobbelobb/hp-sim5/commit/c433ef5674950d7874a9426ea6d36514d58c9548) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `369b98ff17b8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c433ef56](https://github.com/tobbelobb/hp-sim5/commit/c433ef5674950d7874a9426ea6d36514d58c9548) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `07a6d0e8245d` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c71ff0b7](https://github.com/tobbelobb/hp-sim5/commit/c71ff0b7cfeac5586ab0bfd6dd2b76bdc42eef4d) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4987d129b29c` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c71ff0b7](https://github.com/tobbelobb/hp-sim5/commit/c71ff0b7cfeac5586ab0bfd6dd2b76bdc42eef4d) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3f4c43de0f59` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a691c7f1](https://github.com/tobbelobb/hp-sim5/commit/a691c7f12e4d978a101393cb9c23a769eb4c73b4) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a19fb21db44d` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a691c7f1](https://github.com/tobbelobb/hp-sim5/commit/a691c7f12e4d978a101393cb9c23a769eb4c73b4) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a6f2ea16a2c1` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [092831d9](https://github.com/tobbelobb/hp-sim5/commit/092831d9d6b0574cef42f2005d34a60d5352d1a3) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `07a1cffd4b05` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [092831d9](https://github.com/tobbelobb/hp-sim5/commit/092831d9d6b0574cef42f2005d34a60d5352d1a3) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `86c290669d76` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [37de36db](https://github.com/tobbelobb/hp-sim5/commit/37de36db31fef7a34ca990af7781ee0497fc8ee8) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `57b50299176f` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [37de36db](https://github.com/tobbelobb/hp-sim5/commit/37de36db31fef7a34ca990af7781ee0497fc8ee8) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `74463437c033` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [db4f7425](https://github.com/tobbelobb/hp-sim5/commit/db4f74258e15fb329a61e822bd355d9d16bc3781) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `e4110b77a0c1` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [db4f7425](https://github.com/tobbelobb/hp-sim5/commit/db4f74258e15fb329a61e822bd355d9d16bc3781) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `afd2b3b1482d` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [358dacf3](https://github.com/tobbelobb/hp-sim5/commit/358dacf3b6559df81fd84e0b0fe5041915809d6a) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `37b30892b8a4` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [358dacf3](https://github.com/tobbelobb/hp-sim5/commit/358dacf3b6559df81fd84e0b0fe5041915809d6a) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `dab3bf7dc0a6` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [49f5d048](https://github.com/tobbelobb/hp-sim5/commit/49f5d048c7b7d1b65d783d4147c7368b5533dfb9) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `64b515e419bb` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [49f5d048](https://github.com/tobbelobb/hp-sim5/commit/49f5d048c7b7d1b65d783d4147c7368b5533dfb9) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7c4a27a4c831` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f4f39d18](https://github.com/tobbelobb/hp-sim5/commit/f4f39d1852d021e558571dc4d7cb3111c017e539) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `5af9c8b9aabb` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f4f39d18](https://github.com/tobbelobb/hp-sim5/commit/f4f39d1852d021e558571dc4d7cb3111c017e539) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0ecb9c87f230` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [470ead23](https://github.com/tobbelobb/hp-sim5/commit/470ead23f74d18be21b3032b3b5b9b91b8bf09ae) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `b2f24de18664` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [470ead23](https://github.com/tobbelobb/hp-sim5/commit/470ead23f74d18be21b3032b3b5b9b91b8bf09ae) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `f3ac09dbade3` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [88370f8f](https://github.com/tobbelobb/hp-sim5/commit/88370f8f5361a328235fe393b58d0ff2b4f33855) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `00ec5d69d590` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [88370f8f](https://github.com/tobbelobb/hp-sim5/commit/88370f8f5361a328235fe393b58d0ff2b4f33855) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `342c64a6f54e` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d12873c5](https://github.com/tobbelobb/hp-sim5/commit/d12873c5751f168cad5ee531a3a99bbf5805c7a6) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `259eff0fce43` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d12873c5](https://github.com/tobbelobb/hp-sim5/commit/d12873c5751f168cad5ee531a3a99bbf5805c7a6) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `c5743f9a87c7` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [8b01dd56](https://github.com/tobbelobb/hp-sim5/commit/8b01dd5667ca5089b232e0fa81d6f58b641e49d2) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `db419e971a94` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [8b01dd56](https://github.com/tobbelobb/hp-sim5/commit/8b01dd5667ca5089b232e0fa81d6f58b641e49d2) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ee1389433bb3` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `2b23f8ec1d92` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `e876c440f45b` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [99dde08b](https://github.com/tobbelobb/hp-sim5/commit/99dde08b92e786c8f2a487f78d4ff58a9d8bb9fe) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `454dcb1f4c67` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [99dde08b](https://github.com/tobbelobb/hp-sim5/commit/99dde08b92e786c8f2a487f78d4ff58a9d8bb9fe) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `87119520194e` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [b42c8999](https://github.com/tobbelobb/hp-sim5/commit/b42c89999d3b9301e77d0f88544677359d37060f) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ed9562586548` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [b42c8999](https://github.com/tobbelobb/hp-sim5/commit/b42c89999d3b9301e77d0f88544677359d37060f) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4302feeb3231` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [418e8599](https://github.com/tobbelobb/hp-sim5/commit/418e8599df412d42e4b6b63cd8244121e8b7c099) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `fdd2811c429e` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [418e8599](https://github.com/tobbelobb/hp-sim5/commit/418e8599df412d42e4b6b63cd8244121e8b7c099) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `eef64fd0c080` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f5632c7d](https://github.com/tobbelobb/hp-sim5/commit/f5632c7d5ffef27b5391571fdc205833a20e813c) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `aa312e7259ca` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f5632c7d](https://github.com/tobbelobb/hp-sim5/commit/f5632c7d5ffef27b5391571fdc205833a20e813c) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `61e6982c70a4` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [38c51326](https://github.com/tobbelobb/hp-sim5/commit/38c51326d09fd41e017a5cb4a5c3b3636150047d) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cec43bf47758` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [38c51326](https://github.com/tobbelobb/hp-sim5/commit/38c51326d09fd41e017a5cb4a5c3b3636150047d) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `d7fc0e925d68` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a6fe9800](https://github.com/tobbelobb/hp-sim5/commit/a6fe980096bf68868284ede9db18270ee7953396) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cfda5b19e26e` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a6fe9800](https://github.com/tobbelobb/hp-sim5/commit/a6fe980096bf68868284ede9db18270ee7953396) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3dcb33d480b0` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [fd4e957e](https://github.com/tobbelobb/hp-sim5/commit/fd4e957ebb03c4adb7906108ca72e1aa04573d1c) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `5b4d5bd5175d` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [fd4e957e](https://github.com/tobbelobb/hp-sim5/commit/fd4e957ebb03c4adb7906108ca72e1aa04573d1c) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `67ab0b631ff8` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [3230f661](https://github.com/tobbelobb/hp-sim5/commit/3230f66195ed67f09b27ebcb286950478cce3314) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `cda6378d2096` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [3230f661](https://github.com/tobbelobb/hp-sim5/commit/3230f66195ed67f09b27ebcb286950478cce3314) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `1047c78728c6` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c4147844](https://github.com/tobbelobb/hp-sim5/commit/c41478444c30a5e48ef379c7f1751140fd967a24) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `71fbfe73505d` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c4147844](https://github.com/tobbelobb/hp-sim5/commit/c41478444c30a5e48ef379c7f1751140fd967a24) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `f7313ecbef3b` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d5a9797b](https://github.com/tobbelobb/hp-sim5/commit/d5a9797b2054bfa2a74a0f641da48e309bec5624) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `6b42bbf46ed2` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d5a9797b](https://github.com/tobbelobb/hp-sim5/commit/d5a9797b2054bfa2a74a0f641da48e309bec5624) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0380996c3088` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [36dd731c](https://github.com/tobbelobb/hp-sim5/commit/36dd731c5c4eea41cc418c11ffef63f91414d184) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4d5b34de44c9` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [36dd731c](https://github.com/tobbelobb/hp-sim5/commit/36dd731c5c4eea41cc418c11ffef63f91414d184) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `6d781d9fb4f5` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5cde9769](https://github.com/tobbelobb/hp-sim5/commit/5cde976911813a994c23581c1bb27bc88d41d10e) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ed2147e17090` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5cde9769](https://github.com/tobbelobb/hp-sim5/commit/5cde976911813a994c23581c1bb27bc88d41d10e) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `880196f41b48` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `fa39ab036eaf` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [ce2e08d4](https://github.com/tobbelobb/hp-sim5/commit/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `8095a848e636` |
