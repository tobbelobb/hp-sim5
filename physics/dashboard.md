# Physics Completion

[Motion transform and spaces](../Kinematics_spaces_lists.md#the-implemented-motion-transform) · [Activation gates, tests and evidence](../PHYSICS_implementation_map.md#overview-matrix)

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
| G3 | Guy wires and spring length (Y) | implemented | implemented | implemented | implemented | implemented | implemented | [A11](../PHYSICS_implementation_map.md#a11) |
| G4 | Swivel pulleys | gated | gated | gated | gated | gated | gated | — |
| G5 | Encoder origin: home-tension stretch | implemented | implemented | gated | gated | gated | gated | [A7](../PHYSICS_implementation_map.md#a7), [A13](../PHYSICS_implementation_map.md#a13) |
| G6 | Encoder origin: residual physical slack | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | diagnostic | [A13](../PHYSICS_implementation_map.md#a13), [EX6](../PHYSICS_implementation_map.md#ex6) |
| G7 | Unequal strand sharing, slack strands on a shared spool | implemented | missing | missing | missing | missing | mitigation | [A8](../PHYSICS_implementation_map.md#a8) |
| L1 | Linear line flex (intrinsic rope EA) | implemented | implemented | gated | gated | gated | implemented | [A7](../PHYSICS_implementation_map.md#a7), [A9](../PHYSICS_implementation_map.md#a9), [A16](../PHYSICS_implementation_map.md#a16) |
| L2 | Non-linear line flex (tension-dependent EA) | missing | missing | missing | missing | missing | diagnostic | [A9](../PHYSICS_implementation_map.md#a9) |
| L3 | Structural compliance | gated | gated | gated | gated | gated | mixed | [A9](../PHYSICS_implementation_map.md#a9), [A16](../PHYSICS_implementation_map.md#a16) |
| L4 | Static tension distribution | implemented | implemented | gated | gated | gated | implemented | [A7](../PHYSICS_implementation_map.md#a7) |
| L5 | Viscous line damping | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](../PHYSICS_implementation_map.md#ex4) |
| L6 | Line hysteresis | gated | missing | missing | missing | missing | mixed | [A12](../PHYSICS_implementation_map.md#a12), [A4](../PHYSICS_implementation_map.md#a4) |
| L7 | Creep, permanent | gated | missing | missing | missing | missing | missing | [A12](../PHYSICS_implementation_map.md#a12), [A4](../PHYSICS_implementation_map.md#a4) |
| L8 | Catenary sag | exception | exception | exception | exception | exception | exception | [EX1](../PHYSICS_implementation_map.md#ex1) |
| L9 | Thermal elongation | missing | missing | missing | missing | missing | missing | [EX2](../PHYSICS_implementation_map.md#ex2) |
| S1 | Spool radius and gearing | implemented | implemented | implemented | implemented | implemented | mixed | — |
| S2 | Buildup and layering (Q) | gated | gated | gated | gated | gated | gated | [A5](../PHYSICS_implementation_map.md#a5) |
| S3 | Radial flattening (K) | implemented | gated | gated | gated | gated | gated | [A7](../PHYSICS_implementation_map.md#a7), [A16](../PHYSICS_implementation_map.md#a16), [EX5](../PHYSICS_implementation_map.md#ex5) |
| S4 | Strained storage (V) | implemented | gated | gated | gated | gated | gated | [A7](../PHYSICS_implementation_map.md#a7), [A16](../PHYSICS_implementation_map.md#a16) |
| S5 | Winding history (LIFO by winding tension) | implemented | gated | gated | gated | gated | implemented | [A7](../PHYSICS_implementation_map.md#a7), [A14](../PHYSICS_implementation_map.md#a14), [A15](../PHYSICS_implementation_map.md#a15) |
| S6 | Initial storage tension | gated | gated | gated | gated | gated | gated | [A7](../PHYSICS_implementation_map.md#a7), [A13](../PHYSICS_implementation_map.md#a13), [A14](../PHYSICS_implementation_map.md#a14), [A15](../PHYSICS_implementation_map.md#a15) |
| S7 | Dynamic slip, unwind/rewind asymmetry | missing | missing | missing | missing | missing | missing | — |
| S8 | Rope-on-drum friction ΔF_V | missing | missing | missing | missing | missing | missing | — |
| S9 | Radial crushing | missing | missing | missing | missing | missing | missing | — |
| S10 | Fleet-angle drag | missing | missing | missing | missing | missing | missing | — |
| B1 | Bearing friction ΔT_sheave | gated | gated | gated | diagnostic | diagnostic | gated | [A2](../PHYSICS_implementation_map.md#a2), [A4](../PHYSICS_implementation_map.md#a4) |
| B2 | Capstan friction at pinholes and rollers | gated | missing | missing | missing | missing | missing | [A10](../PHYSICS_implementation_map.md#a10) |
| B3 | Pulley inertia | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](../PHYSICS_implementation_map.md#ex4) |
| B4 | Pre-sliding friction (LuGre) | missing | missing | missing | missing | missing | missing | — |
| E1 | Gravity and mover weight | implemented | implemented | implemented | gated | gated | implemented | [A7](../PHYSICS_implementation_map.md#a7) |
| E2 | Effector rotation | implemented | mitigation | missing | missing | missing | missing | [A8](../PHYSICS_implementation_map.md#a8) |
| E3 | Effector inertia | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](../PHYSICS_implementation_map.md#ex4) |
| M1 | Open-loop stepper, missed steps | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | mitigation | [EX3](../PHYSICS_implementation_map.md#ex3) |
| M2 | Closed-loop servo | gated | proposed-exception | proposed-exception | proposed-exception | proposed-exception | missing | [EX3](../PHYSICS_implementation_map.md#ex3) |
| M3 | Torque-mode electromechanics | gated | not-applicable | not-applicable | interface | missing | diagnostic | — |
| M4 | Motor Coulomb friction and stiction | implemented | missing | missing | missing | missing | mitigation | [EX7](../PHYSICS_implementation_map.md#ex7), [A4](../PHYSICS_implementation_map.md#a4) |
| M5 | Windage | implemented | missing | missing | missing | missing | missing | [A10](../PHYSICS_implementation_map.md#a10) |
| M6 | Cogging and force ripple | implemented | missing | missing | interface | missing | mixed | [EX7](../PHYSICS_implementation_map.md#ex7) |
| M7 | Rotor inertia and mounted motors | implemented | proposed-exception | proposed-exception | proposed-exception | proposed-exception | proposed-exception | [EX4](../PHYSICS_implementation_map.md#ex4) |
| M8 | Force realisation, commanded vs actual tension | implemented | not-applicable | not-applicable | missing | missing | diagnostic | [A3](../PHYSICS_implementation_map.md#a3), [EX8](../PHYSICS_implementation_map.md#ex8) |
| X1 | Encoder angle, unwrap and origin | implemented | not-applicable | implemented | implemented | implemented | implemented | — |
| X2 | Encoder noise and quantisation | missing | not-applicable | not-applicable | not-applicable | not-applicable | diagnostic | [A6](../PHYSICS_implementation_map.md#a6) |
| X3 | Force readback (current → force) | implemented | not-applicable | not-applicable | gated | diagnostic | diagnostic | [A3](../PHYSICS_implementation_map.md#a3) |
| X4 | Motor-step quantisation | gated | implemented | implemented | implemented | implemented | not-applicable | — |

## Work packages

| Package | Sim | Flex | Fwd | RRF | Klipper | Autocal | Parity | Physical evidence | Held-out |
|---|---|---|---|---|---|---|---|---|---|
| [B1 · Sheave friction](../physics/work_packages/B1.md) | gated | gated | gated | diagnostic | diagnostic | gated | partial | indirect | partial |
| [S5-S6 · Winding history](../physics/work_packages/S5-S6.md) | mixed | gated | gated | gated | gated | mixed | verified | indirect | partial |
| [M4-M6 · Motor friction and cogging](../physics/work_packages/M4-M6.md) | implemented | missing | missing | mixed | missing | mixed | missing | indirect | missing |
| [M8-X3 · Force realization and readback](../physics/work_packages/M8-X3.md) | implemented | not-applicable | not-applicable | mixed | mixed | diagnostic | partial | indirect | missing |
| [L6-L7 · Line hysteresis and creep](../physics/work_packages/L6-L7.md) | gated | missing | missing | missing | missing | mixed | missing | literature | missing |
| [L1-L3-S3-S4 · Independent span, radius and strain limits](../physics/work_packages/L1-L3-S3-S4.md) | mixed | mixed | gated | gated | gated | mixed | partial | indirect | missing |

## Work package overview

### [Sheave friction · B1](../physics/work_packages/B1.md)

- **Established:** Shared passive-contact transmission law; fixed-state parity across simulator, Flex, Forward, RRF and Klipper.
- **Remaining:** Meet the 1.15 mm worn top-Z target with matched held-contact reversals.
- **Prerequisite:** Typed force observations from M8/X3
- **Prerequisite:** Shared Autocal material payout from S5/S6
- **Evidence:** Analytic reference, cross-layer parity and held-out validation partial; physical evidence indirect.

### [Winding history · S5/S6](../physics/work_packages/S5-S6.md)

- **Established:** Independent storage and home tension; shared numerical winding law.
- **Remaining:** Unify material payout across Autocal paths.
- **Prerequisite:** Typed force observations from M8/X3
- **Evidence:** Analytic reference and cross-layer parity verified; held-out validation partial; physical evidence indirect.

### [Motor friction and cogging · M4/M6](../physics/work_packages/M4-M6.md)

- **Established:** Simulated friction and cogging in every mode; firmware compensation omitted under provisional EX7.
- **Remaining:** Bound position-mode error through servo saturation, separately from torque-mode force bias.
- **Evidence:** Analytic reference partial; physical evidence indirect; cross-layer parity and held-out validation missing.

### [Force realization and readback · M8/X3](../physics/work_packages/M8-X3.md)

- **Established:** Typed force stations and command provenance through the Autocal winding replay.
- **Remaining:** Populate typed readings from the simulator and M569.8, then test them on held-out sweeps.
- **Evidence:** Analytic reference and cross-layer parity partial; physical evidence indirect; held-out validation missing.

### [Line hysteresis and creep · L6/L7](../physics/work_packages/L6-L7.md)

- **Established:** Simulated retained strain as a robustness case; Autocal hysteresis and transient fits stay diagnostic.
- **Remaining:** Restore per-path hysteresis settings and base retained strain on local rope strain.
- **Evidence:** Physical evidence from literature; analytic reference partial; cross-layer parity and held-out validation missing.

### [Independent span, radius and strain limits · L1/L3/S3/S4](../physics/work_packages/L1-L3-S3-S4.md)

- **Established:** Direct-line span, radius and strain fixtures are valid within their tested scope.
- **Remaining:** Fix mixed rest-length startup load and admit independent span and drum limits on all applicable paths.
- **Prerequisite:** Shared Autocal material payout from S5/S6
- **Evidence:** Analytic reference and cross-layer parity partial; physical evidence indirect; held-out validation missing.

## Metrics and baselines

| Metric | Reported reference | Direction | Evidence |
|---|---|---|---|
| Bearing-only top-Z bias | −5.84 mm | Toward zero | [ablation](../research/output/session-2026-12-01-timeseries-compliance-sysid/report.md), [b1-live-continued](../research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Compliance probe EA bias with worn wheels | +33.2% | Toward zero | [worn](../research/output/session-2026-12-03-pr149-worn-regression/report.md), [b1-live-continued](../research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) |
| Sim–autocal ideal winding parity | ≤10⁻⁹ mm | Preserve | [parity](../research/output/session-2026-12-03-pr149-autocal-fixes/report.md), [s5-s6-contract](../tests/fixtures/kinematics/spool_history.json), [s5-s6-unified](../research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| Archived HP5r winding correction error | 0.028 mm RMS | Reduce | [winding](../research/output/session-2026-12-02-s5-winding-history/report.md) |
| Closed-loop COPacabana K=0.25 RMS tracking error | 0.931 mm RMS (instantaneous) → 0.133 mm RMS (unified S5/S6 matched G1 H2; 0.290 mm native G1) | Reduce | [s5-s6-unified](../research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| DaRUS-5171 WC180/DP75 held-out cyclic LSV error | −2057.6 ppm (instantaneous) → −41.5 ppm (RRF float64) | Toward zero | [spool-lab](../src/wasm/cable_solver/tests/darus5171_ropes.rs), [s5-s6-unified](../research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |
| Realized-force probe bias | About ±4% | Measure and reduce | [probe](../research/topics/autocal-stretch.md) |
| COPacabana payload sag discrepancy | 50–58% | Explain before fitting | [sag](../tests/fixtures/reference_data/darus4614_planeA.csv), [sag-replay](../src/wasm/cable_solver/tests/darus4614_copacabana.rs) |
| Position-mode motor-friction error | Unknown | Establish bound | [exceptions](../PHYSICS_implementation_map.md) |
| Real Hangprinter hysteresis parameters | Unknown | Measure and identify | [exceptions](../PHYSICS_implementation_map.md), [nuisance](../research/output/session-2026-12-02-a1-nuisance-audit/report.md) |
| Whole-run reflector error | CircPath 27.7 mm mean RMS; PlaneA 16.0 mm encoder-driven | Lower is closer | [circpath](../tests/fixtures/reference_data/circpath/README.md), [planea-replay](../scripts/reference_data/validate_4614_replay.mjs) |
| CircPath path error per case | 24.0–32.0 mm RMS | Lower is closer | [circpath](../tests/fixtures/reference_data/circpath/README.md) |
| PlaneA settled pose error, ISO 9283 P1–P5 | 1.7 mm at P1, 16–20 mm at P2–P5 | Lower is closer | [planea-replay](../scripts/reference_data/validate_4614_replay.mjs) |
| Recorded sweeps, undisturbed | Limit minus 0.5 mm | Lower is better | [recorded-robustness](../autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with pushed lines and outliers | 1.2–1.8 mm limit | Lower is better | [recorded-robustness](../autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.05 mm encoder noise | No limit | Lower is better | [recorded-robustness](../autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.2 mm encoder noise | No rejected points | Lower is better | [recorded-robustness](../autocal/tools/robustness_benchmark.py) |
| Recorded sweeps with 0.5 mm encoder noise | No limit | Lower is better | [recorded-robustness](../autocal/tools/robustness_benchmark.py) |

## Package benchmark history

| Series | Revision | Measurement | Outcome | Experiment |
|---|---|---|---|---|
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [ed618ea9](https://github.com/tobbelobb/hp-sim5/commit/ed618ea96b053d5fd705787745720c067b980f8f) | [13.5 %](../research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `5d3d9bd704cc` |
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [dcb3dc8f](https://github.com/tobbelobb/hp-sim5/commit/dcb3dc8f943bc5994f29b696c344c9e7c9e398d7) | [33.2 %](../research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `10ab7d7f482c` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [49.8279 %](../src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7fe467a115e3` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [57.9742 %](../src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a4c02c1b1de9` |
| HP5r worn wheels, seed 1, continued loading · Bearing-only top-Z bias | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [-2.33397 mm](../research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | failed | `91cfc1ca0e94` |
| HP5r worn wheels, seed 1, continued loading · Compliance probe EA bias with worn wheels | [b577f3cc](https://github.com/tobbelobb/hp-sim5/commit/b577f3ccc7951520b84dd16adb7ae650a0aea274) | [2.27 %](../research/output/program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md) | reported | `91cfc1ca0e94` |
| Autocal SpoolStack vs Rust SpoolEnd (451-step oscillatory) · Sim–autocal ideal winding parity | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [1.86162e-12 mm](../research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | passed | `79f8f71482b7` |
| COPacabana K=0.25 unified S5/S6 matched G1 H2 (rrf_simulator -> hp-sim-3d) · Closed-loop COPacabana K=0.25 RMS tracking error | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [0.132517 mm](../research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | reported | `4a4631b87363` |
| DaRUS-5171 WC180/DP75 compiled spool_history.h (RRF float64) · DaRUS-5171 WC180/DP75 held-out cyclic LSV error | [7230933e](https://github.com/tobbelobb/hp-sim5/commit/7230933e51a199fe5d6748967ea29a8dde529898) | [-41.4672 ppm](../research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) | reported | `f7c8a445673b` |
