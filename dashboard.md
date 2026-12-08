# Physics Completion

[Motion transform and spaces](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/Kinematics_spaces_lists.md#the-implemented-motion-transform) · [Activation gates, tests and evidence](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/PHYSICS_implementation_map.md#overview-matrix)

Published dashboard with progress plots: https://tobbelobb.github.io/hp-sim5/physics/

## Coverage

| Defined | Sim | Flex | Fwd | RRF | Klipper | Autocal |
|---|---|---|---|---|---|---|
| 45 | 36 | 17 | 18 | 18 | 17 | 20 |

A layer counts a phenomenon when its overview-matrix cell is implemented (●) or gated (◐).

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
| L1 | Linear line flex (intrinsic rope EA) | implemented | implemented | gated | gated | gated | implemented |
| L2 | Non-linear line flex (tension-dependent EA) | missing | missing | missing | missing | missing | diagnostic |
| L3 | Structural compliance | gated | gated | gated | gated | gated | mixed |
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
| S5 | Winding history (LIFO by winding tension) | implemented | gated | gated | gated | gated | implemented |
| S6 | Initial storage tension | gated | gated | gated | gated | gated | gated |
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
| [B1 · Sheave friction](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/physics/work_packages/B1.md) | gated | gated | gated | diagnostic | diagnostic | gated | partial | indirect | partial |
| [S5-S6 · Winding history](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/physics/work_packages/S5-S6.md) | mixed | gated | gated | gated | gated | mixed | verified | indirect | partial |
| [M4-M6 · Motor friction and cogging](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/physics/work_packages/M4-M6.md) | implemented | missing | missing | mixed | missing | mixed | missing | indirect | missing |
| [M8-X3 · Force realization and readback](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/physics/work_packages/M8-X3.md) | implemented | not-applicable | not-applicable | mixed | mixed | diagnostic | partial | indirect | missing |
| [L6-L7 · Line hysteresis and creep](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/physics/work_packages/L6-L7.md) | gated | missing | missing | missing | missing | mixed | missing | literature | missing |

## Current work

- [#159](https://github.com/tobbelobb/hp-sim5/issues/159) **B1** · Integration · Flex · Reduce the remaining −2.334 mm worn top-Z bias and independently validate contact-state estimation
- [#160](https://github.com/tobbelobb/hp-sim5/issues/160) **S5-S6** · Physical validation · All layers · Validate spool storage history against independent Hangprinter hardware spool displacement and tension on a held-out load history
- [#161](https://github.com/tobbelobb/hp-sim5/issues/161) **M4-M6** · Investigation · Evidence · Establish a position-mode error bound
- [#162](https://github.com/tobbelobb/hp-sim5/issues/162) **M8-X3** · Integration · Simulator bridge · Compare current-derived force to synchronized proximal and distal measurements
- [#163](https://github.com/tobbelobb/hp-sim5/issues/163) **L6-L7** · Investigation · Evidence · Identify recoverable and permanent extension on real line

## Metrics and baselines

| Metric | Reported reference | Direction | Evidence |
|---|---|---|---|
| Bearing-only top-Z bias | −5.84 mm | Toward zero | [ablation](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-01-timeseries-compliance-sysid/report.md), [b1-live-continued](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Compliance probe EA bias with worn wheels | +33.2% | Toward zero | [worn](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-03-pr149-worn-regression/report.md), [b1-live-continued](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Sim–autocal ideal winding parity | ≤10⁻⁹ mm | Preserve | [parity](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-03-pr149-autocal-fixes/report.md), [s5-s6-contract](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/tests/fixtures/kinematics/spool_history.json), [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| Archived HP5r winding correction error | 0.028 mm RMS | Reduce | [winding](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-02-s5-winding-history/report.md) |
| Closed-loop COPacabana K=0.25 RMS tracking error | 0.931 mm RMS (instantaneous) → 0.133 mm RMS (unified S5/S6 matched G1 H2; 0.290 mm native G1) | Reduce | [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| DaRUS-5171 WC180/DP75 held-out cyclic LSV error | −2057.6 ppm (instantaneous) → −41.5 ppm (RRF float64) | Toward zero | [spool-lab](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus5171_ropes.rs), [s5-s6-unified](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| Realized-force probe bias | About ±4% | Measure and reduce | [probe](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/topics/autocal-stretch.md) |
| COPacabana payload sag discrepancy | 50–58% | Explain before fitting | [sag](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/tests/fixtures/reference_data/darus4614_planeA.csv), [sag-replay](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) |
| Position-mode motor-friction error | Unknown | Establish bound | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/PHYSICS_implementation_map.md) |
| Real Hangprinter hysteresis parameters | Unknown | Measure and identify | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/PHYSICS_implementation_map.md), [nuisance](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-02-a1-nuisance-audit/report.md) |
| Whole-run reflector error | CircPath 27.7 mm mean RMS; PlaneA 16.0 mm encoder-driven | Lower is closer | [circpath](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/tests/fixtures/reference_data/circpath/README.md), [planea-replay](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/scripts/reference_data/validate_4614_replay.mjs) |
| CircPath path error per case | 24.0–32.0 mm RMS | Lower is closer | [circpath](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/tests/fixtures/reference_data/circpath/README.md) |
| PlaneA settled pose error, ISO 9283 P1–P5 | 1.7 mm at P1, 16–20 mm at P2–P5 | Lower is closer | [planea-replay](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/scripts/reference_data/validate_4614_replay.mjs) |
| Recorded sweeps, undisturbed | Limit minus 0.5 mm | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with pushed lines and outliers | 1.2–1.8 mm limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.05 mm encoder noise | No limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.2 mm encoder noise | No rejected points | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.5 mm encoder noise | No limit | Lower is better | [recorded-robustness](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/autocal/tools/robustness_benchmark.py) |

## Latest progress measurements

| Metric | Series | Revision | Value | Outcome |
|---|---|---|---|---|
| CircPath path error per case | 20_Std_Load13900 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 27.31 mm | passed |
| CircPath path error per case | 40_Apc_Load13900_V25 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 26.92 mm | passed |
| CircPath path error per case | 41_Apc_Load13900_V50 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 24.7 mm | passed |
| CircPath path error per case | 42_Apc_Load13900_V75 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 24 mm | passed |
| CircPath path error per case | 10_Std_Load29100 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 31.96 mm | passed |
| CircPath path error per case | 30_Apc_Load29100_V25 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 30.43 mm | passed |
| CircPath path error per case | 31_Apc_Load29100_V50 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 30.23 mm | passed |
| CircPath path error per case | 32_Apc_Load29100_V75 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 26.05 mm | passed |
| Whole-run reflector error | CircPath simulator, mean of 8 cases | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 27.7 mm | reported |
| Whole-run reflector error | CircPath rigid controller pose, mean of 8 cases | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 30.24 mm | reported |
| Whole-run reflector error | PlaneA encoder-driven replay | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 16.03 mm | passed |
| PlaneA settled pose error, ISO 9283 P1–P5 | P1 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 1.746 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P2 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 16.11 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P3 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 18.77 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P4 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 19.89 mm | reported |
| PlaneA settled pose error, ISO 9283 P1–P5 | P5 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 20.43 mm | reported |
| Whole-run reflector error | PlaneA firmware-commanded replay | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 25.52 mm | passed |
| Whole-run reflector error | PlaneA rigid controller pose | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 27.04 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_3 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 1.035 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_4 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 0.6919 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_5 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 1.029 mm | reported |
| Recorded sweeps, undisturbed | hangprinter_5_pulley_reduced | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 1.594 mm | reported |
| Recorded sweeps with pushed lines and outliers | hangprinter_3 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 1.118 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_4 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 0.7385 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_5 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 0.8814 mm | passed |
| Recorded sweeps with pushed lines and outliers | hangprinter_5_pulley_reduced | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 1.391 mm | passed |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_3 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 0.9392 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_4 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 1.316 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_5 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 1.992 mm | reported |
| Recorded sweeps with 0.05 mm encoder noise | hangprinter_5_pulley_reduced | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 3.134 mm | reported |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_3 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 3.508 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_4 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 4.665 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_5 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 5.99 mm | passed |
| Recorded sweeps with 0.2 mm encoder noise | hangprinter_5_pulley_reduced | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 8.522 mm | passed |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_3 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 9.189 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_4 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 11.23 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_5 | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 13.64 mm | reported |
| Recorded sweeps with 0.5 mm encoder noise | hangprinter_5_pulley_reduced | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | 19.42 mm | reported |

## Package benchmark history

| Series | Revision | Measurement | Outcome | Experiment |
|---|---|---|---|---|
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [ed618ea9](https://github.com/tobbelobb/hp-sim5/commit/ed618ea96b053d5fd705787745720c067b980f8f) | [13.5 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `5d3d9bd704cc` |
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [dcb3dc8f](https://github.com/tobbelobb/hp-sim5/commit/dcb3dc8f943bc5994f29b696c344c9e7c9e398d7) | [33.2 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `10ab7d7f482c` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7fe467a115e3` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a4c02c1b1de9` |
| HP5r worn wheels, seed 1, continued loading · Bearing-only top-Z bias | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [-2.33397 mm](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | failed | `91cfc1ca0e94` |
| HP5r worn wheels, seed 1, continued loading · Compliance probe EA bias with worn wheels | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [2.27 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | reported | `91cfc1ca0e94` |
| Autocal SpoolStack vs Rust SpoolEnd (451-step oscillatory) · Sim–autocal ideal winding parity | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [1.86162e-12 mm](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | passed | `79f8f71482b7` |
| COPacabana K=0.25 unified S5/S6 matched G1 H2 (rrf_simulator -> hp-sim-3d) · Closed-loop COPacabana K=0.25 RMS tracking error | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [0.132517 mm](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | reported | `4a4631b87363` |
| DaRUS-5171 WC180/DP75 compiled spool_history.h (RRF float64) · DaRUS-5171 WC180/DP75 held-out cyclic LSV error | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [-41.4672 ppm](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | reported | `f7c8a445673b` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `1da89553e6a8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ab0be3f3fb49` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [e34b5a23](https://github.com/tobbelobb/hp-sim5/commit/e34b5a23e21a77f1292a0910824fe352b9193745) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3f557837f0fa` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [e34b5a23](https://github.com/tobbelobb/hp-sim5/commit/e34b5a23e21a77f1292a0910824fe352b9193745) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `937921a4f60f` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c433ef56](https://github.com/tobbelobb/hp-sim5/commit/c433ef5674950d7874a9426ea6d36514d58c9548) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `369b98ff17b8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c433ef56](https://github.com/tobbelobb/hp-sim5/commit/c433ef5674950d7874a9426ea6d36514d58c9548) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `07a6d0e8245d` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c71ff0b7](https://github.com/tobbelobb/hp-sim5/commit/c71ff0b7cfeac5586ab0bfd6dd2b76bdc42eef4d) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `4987d129b29c` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [c71ff0b7](https://github.com/tobbelobb/hp-sim5/commit/c71ff0b7cfeac5586ab0bfd6dd2b76bdc42eef4d) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `3f4c43de0f59` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a691c7f1](https://github.com/tobbelobb/hp-sim5/commit/a691c7f12e4d978a101393cb9c23a769eb4c73b4) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a19fb21db44d` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [a691c7f1](https://github.com/tobbelobb/hp-sim5/commit/a691c7f12e4d978a101393cb9c23a769eb4c73b4) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a6f2ea16a2c1` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [092831d9](https://github.com/tobbelobb/hp-sim5/commit/092831d9d6b0574cef42f2005d34a60d5352d1a3) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `07a1cffd4b05` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [092831d9](https://github.com/tobbelobb/hp-sim5/commit/092831d9d6b0574cef42f2005d34a60d5352d1a3) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `86c290669d76` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [37de36db](https://github.com/tobbelobb/hp-sim5/commit/37de36db31fef7a34ca990af7781ee0497fc8ee8) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `57b50299176f` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [37de36db](https://github.com/tobbelobb/hp-sim5/commit/37de36db31fef7a34ca990af7781ee0497fc8ee8) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `74463437c033` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [db4f7425](https://github.com/tobbelobb/hp-sim5/commit/db4f74258e15fb329a61e822bd355d9d16bc3781) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `e4110b77a0c1` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [db4f7425](https://github.com/tobbelobb/hp-sim5/commit/db4f74258e15fb329a61e822bd355d9d16bc3781) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `afd2b3b1482d` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [358dacf3](https://github.com/tobbelobb/hp-sim5/commit/358dacf3b6559df81fd84e0b0fe5041915809d6a) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `37b30892b8a4` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [358dacf3](https://github.com/tobbelobb/hp-sim5/commit/358dacf3b6559df81fd84e0b0fe5041915809d6a) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `dab3bf7dc0a6` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [49f5d048](https://github.com/tobbelobb/hp-sim5/commit/49f5d048c7b7d1b65d783d4147c7368b5533dfb9) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `64b515e419bb` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [49f5d048](https://github.com/tobbelobb/hp-sim5/commit/49f5d048c7b7d1b65d783d4147c7368b5533dfb9) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7c4a27a4c831` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f4f39d18](https://github.com/tobbelobb/hp-sim5/commit/f4f39d1852d021e558571dc4d7cb3111c017e539) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `5af9c8b9aabb` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [f4f39d18](https://github.com/tobbelobb/hp-sim5/commit/f4f39d1852d021e558571dc4d7cb3111c017e539) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `0ecb9c87f230` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [470ead23](https://github.com/tobbelobb/hp-sim5/commit/470ead23f74d18be21b3032b3b5b9b91b8bf09ae) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `b2f24de18664` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [470ead23](https://github.com/tobbelobb/hp-sim5/commit/470ead23f74d18be21b3032b3b5b9b91b8bf09ae) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `f3ac09dbade3` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [88370f8f](https://github.com/tobbelobb/hp-sim5/commit/88370f8f5361a328235fe393b58d0ff2b4f33855) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `00ec5d69d590` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [88370f8f](https://github.com/tobbelobb/hp-sim5/commit/88370f8f5361a328235fe393b58d0ff2b4f33855) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `342c64a6f54e` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d12873c5](https://github.com/tobbelobb/hp-sim5/commit/d12873c5751f168cad5ee531a3a99bbf5805c7a6) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `259eff0fce43` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [d12873c5](https://github.com/tobbelobb/hp-sim5/commit/d12873c5751f168cad5ee531a3a99bbf5805c7a6) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `c5743f9a87c7` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [8b01dd56](https://github.com/tobbelobb/hp-sim5/commit/8b01dd5667ca5089b232e0fa81d6f58b641e49d2) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `db419e971a94` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [8b01dd56](https://github.com/tobbelobb/hp-sim5/commit/8b01dd5667ca5089b232e0fa81d6f58b641e49d2) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ee1389433bb3` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `2b23f8ec1d92` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [69382615](https://github.com/tobbelobb/hp-sim5/commit/693826156721e50562d9a85c411b011764471a81) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/693826156721e50562d9a85c411b011764471a81/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `e876c440f45b` |
