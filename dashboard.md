# Physics Completion

[Motion transform and spaces](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/Kinematics_spaces_lists.md#the-implemented-motion-transform) · [Activation gates, tests and evidence](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/PHYSICS_implementation_map.md#overview-matrix)

## Phenomenon inventory

| ID | Phenomenon | Sim | Flex | Fwd | RRF | Klipper | Autocal |
|---|---|---|---|---|---|---|---|
| G1 | Anchor and attachment geometry | implemented | implemented | implemented | implemented | implemented | implemented |
| G2 | Reeving (U O N) | implemented | implemented | implemented | implemented | implemented | implemented |
| G3 | Guy wires and spring length (Y) | implemented | implemented | implemented | implemented | implemented | implemented |
| G4 | Swivel pulleys | gated | gated | gated | gated | gated | gated |
| G5 | Encoder origin: home-tension stretch | implemented | implemented | gated | gated | gated | implemented |
| G6 | Encoder origin: residual slack offset | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | implemented |
| G7 | Unequal strand sharing, slack strands on a shared spool | implemented | missing | missing | missing | missing | mitigation |
| L1 | Linear line flex (constant EA) | implemented | implemented | gated | gated | gated | implemented |
| L2 | Non-linear line flex (tension-dependent EA) | missing | missing | missing | missing | missing | diagnostic |
| L3 | Structural compliance | missing | missing | missing | missing | missing | mitigation |
| L4 | Static tension distribution | implemented | implemented | gated | gated | gated | implemented |
| L5 | Viscous line damping | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception |
| L6 | Line hysteresis | gated | missing | missing | missing | missing | mixed |
| L7 | Creep, permanent | gated | missing | missing | missing | missing | missing |
| L8 | Catenary sag | exception | exception | exception | exception | exception | exception |
| L9 | Thermal elongation | missing | missing | missing | missing | missing | missing |
| S1 | Spool radius and gearing | implemented | implemented | implemented | implemented | implemented | mixed |
| S2 | Buildup and layering (Q) | gated | gated | gated | gated | gated | gated |
| S3 | Radial flattening (K) | implemented | gated | gated | gated | gated | gated |
| S4 | Strained storage (V) | implemented | gated | gated | gated | gated | gated |
| S5 | Winding history (LIFO by winding tension) | implemented | missing | missing | missing | missing | implemented |
| S6 | Initial storage tension | gated | missing | missing | missing | missing | gated |
| S7 | Dynamic slip, unwind/rewind asymmetry | missing | missing | missing | missing | missing | missing |
| S8 | Rope-on-drum friction ΔF_V | missing | missing | missing | missing | missing | missing |
| S9 | Radial crushing | missing | missing | missing | missing | missing | missing |
| S10 | Fleet-angle drag | missing | missing | missing | missing | missing | missing |
| B1 | Bearing friction ΔT_sheave | gated | gated | gated | diagnostic | diagnostic | gated |
| B2 | Capstan friction at pinholes and rollers | gated | missing | missing | missing | missing | missing |
| B3 | Pulley inertia | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception |
| B4 | Pre-sliding friction (LuGre) | missing | missing | missing | missing | missing | missing |
| E1 | Gravity and mover weight | implemented | implemented | implemented | gated | gated | implemented |
| E2 | Effector rotation | implemented | mitigation | missing | missing | missing | missing |
| E3 | Effector inertia | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception |
| M1 | Open-loop stepper, missed steps | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | mitigation |
| M2 | Closed-loop servo | gated | proposed-exception | proposed-exception | proposed-exception | proposed-exception | missing |
| M3 | Torque-mode electromechanics | gated | not-applicable | not-applicable | interface | missing | diagnostic |
| M4 | Motor Coulomb friction and stiction | implemented | missing | missing | missing | missing | mitigation |
| M5 | Windage | implemented | missing | missing | missing | missing | missing |
| M6 | Cogging and force ripple | implemented | missing | missing | interface | missing | mixed |
| M7 | Rotor inertia and mounted motors | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception |
| M8 | Force realisation, commanded vs actual tension | implemented | not-applicable | not-applicable | missing | missing | diagnostic |
| X1 | Encoder angle, unwrap and origin | implemented | not-applicable | implemented | implemented | implemented | implemented |
| X2 | Encoder noise and quantisation | missing | not-applicable | not-applicable | not-applicable | not-applicable | diagnostic |
| X3 | Force readback (current → force) | implemented | not-applicable | not-applicable | gated | diagnostic | diagnostic |
| X4 | Motor-step quantisation | gated | implemented | implemented | implemented | implemented | not-applicable |

## Work packages

| Package | Sim | Flex | Fwd | RRF | Klipper | Autocal | Parity | Physical evidence | Held-out |
|---|---|---|---|---|---|---|---|---|---|
| [B1 · Sheave friction](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/physics/work_packages/B1.md) | gated | gated | gated | diagnostic | diagnostic | gated | partial | indirect | partial |
| [S5-S6 · Winding history](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/physics/work_packages/S5-S6.md) | mixed | missing | missing | missing | missing | mixed | partial | indirect | missing |
| [M4-M6 · Motor friction and cogging](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/physics/work_packages/M4-M6.md) | implemented | missing | missing | mixed | missing | mixed | missing | indirect | missing |
| [M8-X3 · Force realization and readback](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/physics/work_packages/M8-X3.md) | implemented | not-applicable | not-applicable | mixed | mixed | diagnostic | partial | indirect | missing |
| [L6-L7 · Line hysteresis and creep](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/physics/work_packages/L6-L7.md) | gated | missing | missing | missing | missing | mixed | missing | literature | missing |

## Current work

- [#159](https://github.com/tobbelobb/hp-sim5/issues/159) **B1** · Integration · Flex · Reduce the remaining −2.334 mm worn top-Z bias and independently validate contact-state estimation
- [#160](https://github.com/tobbelobb/hp-sim5/issues/160) **S5-S6** · Integration · Simulator · Bound the printing error of instantaneous storage
- [#161](https://github.com/tobbelobb/hp-sim5/issues/161) **M4-M6** · Investigation · Evidence · Establish a position-mode error bound
- [#162](https://github.com/tobbelobb/hp-sim5/issues/162) **M8-X3** · Integration · Simulator bridge · Compare current-derived force to synchronized proximal and distal measurements
- [#163](https://github.com/tobbelobb/hp-sim5/issues/163) **L6-L7** · Investigation · Evidence · Identify recoverable and permanent extension on real line

## Scientific baselines

| Metric | Reported reference | Direction | Evidence |
|---|---|---|---|
| Bearing-only top-Z bias | −5.84 mm | Toward zero | [ablation](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/session-2026-12-01-timeseries-compliance-sysid/report.md), [b1-live-continued](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Compliance probe EA bias with worn wheels | +33.2% | Toward zero | [worn](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/session-2026-12-03-pr149-worn-regression/report.md), [b1-live-continued](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Sim–autocal ideal winding parity | ≤10⁻⁹ mm | Preserve | [parity](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/session-2026-12-03-pr149-autocal-fixes/report.md) |
| Archived HP5r winding correction error | 0.028 mm RMS | Reduce | [winding](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/session-2026-12-02-s5-winding-history/report.md) |
| Realized-force probe bias | About ±4% | Measure and reduce | [probe](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/topics/autocal-stretch.md) |
| COPacabana payload sag discrepancy | 50–58% | Explain before fitting | [sag](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/tests/fixtures/reference_data/darus4614_planeA.csv), [sag-replay](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) |
| Position-mode motor-friction error | Unknown | Establish bound | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/PHYSICS_implementation_map.md) |
| Real Hangprinter hysteresis parameters | Unknown | Measure and identify | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/PHYSICS_implementation_map.md), [nuisance](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/session-2026-12-02-a1-nuisance-audit/report.md) |

## Benchmark history

| Series | Revision | Measurement | Outcome | Experiment |
|---|---|---|---|---|
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [ed618ea9](https://github.com/tobbelobb/hp-sim5/commit/ed618ea96b053d5fd705787745720c067b980f8f) | [13.5 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `5d3d9bd704cc` |
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [dcb3dc8f](https://github.com/tobbelobb/hp-sim5/commit/dcb3dc8f943bc5994f29b696c344c9e7c9e398d7) | [33.2 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `10ab7d7f482c` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7fe467a115e3` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a4c02c1b1de9` |
| HP5r worn wheels, seed 1, continued loading · Bearing-only top-Z bias | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [-2.33397 mm](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | failed | `91cfc1ca0e94` |
| HP5r worn wheels, seed 1, continued loading · Compliance probe EA bias with worn wheels | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [2.27 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | reported | `91cfc1ca0e94` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `1da89553e6a8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ab0be3f3fb49` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [e34b5a23](https://github.com/tobbelobb/hp-sim5/commit/e34b5a23e21a77f1292a0910824fe352b9193745) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3f557837f0fa` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [e34b5a23](https://github.com/tobbelobb/hp-sim5/commit/e34b5a23e21a77f1292a0910824fe352b9193745) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `937921a4f60f` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c433ef56](https://github.com/tobbelobb/hp-sim5/commit/c433ef5674950d7874a9426ea6d36514d58c9548) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `369b98ff17b8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c433ef56](https://github.com/tobbelobb/hp-sim5/commit/c433ef5674950d7874a9426ea6d36514d58c9548) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `07a6d0e8245d` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c71ff0b7](https://github.com/tobbelobb/hp-sim5/commit/c71ff0b7cfeac5586ab0bfd6dd2b76bdc42eef4d) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4987d129b29c` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c71ff0b7](https://github.com/tobbelobb/hp-sim5/commit/c71ff0b7cfeac5586ab0bfd6dd2b76bdc42eef4d) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3f4c43de0f59` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a691c7f1](https://github.com/tobbelobb/hp-sim5/commit/a691c7f12e4d978a101393cb9c23a769eb4c73b4) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a19fb21db44d` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a691c7f1](https://github.com/tobbelobb/hp-sim5/commit/a691c7f12e4d978a101393cb9c23a769eb4c73b4) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a6f2ea16a2c1` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [092831d9](https://github.com/tobbelobb/hp-sim5/commit/092831d9d6b0574cef42f2005d34a60d5352d1a3) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `07a1cffd4b05` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [092831d9](https://github.com/tobbelobb/hp-sim5/commit/092831d9d6b0574cef42f2005d34a60d5352d1a3) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `86c290669d76` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [37de36db](https://github.com/tobbelobb/hp-sim5/commit/37de36db31fef7a34ca990af7781ee0497fc8ee8) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `57b50299176f` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [37de36db](https://github.com/tobbelobb/hp-sim5/commit/37de36db31fef7a34ca990af7781ee0497fc8ee8) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/37de36db31fef7a34ca990af7781ee0497fc8ee8/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `74463437c033` |
