# Physics Completion

Work-package assessments cover the active investigations. The JSON includes every phenomenon in the implementation map.

| Package | Sim | Flex | Fwd | RRF | Klipper | Autocal | Parity | Physical evidence | Held-out |
|---|---|---|---|---|---|---|---|---|---|
| [B1 · Sheave friction](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/physics/work_packages/B1.md) | gated | missing | missing | missing | missing | gated | missing | indirect | missing |
| [S5-S6 · Winding history](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/physics/work_packages/S5-S6.md) | mixed | missing | missing | missing | missing | mixed | partial | indirect | missing |
| [M4-M6 · Motor friction and cogging](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/physics/work_packages/M4-M6.md) | implemented | missing | missing | mixed | missing | mixed | missing | indirect | missing |
| [M8-X3 · Force realization and readback](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/physics/work_packages/M8-X3.md) | implemented | not-applicable | not-applicable | mixed | missing | mixed | missing | indirect | missing |
| [L6-L7 · Line hysteresis and creep](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/physics/work_packages/L6-L7.md) | gated | missing | missing | missing | missing | mixed | missing | literature | missing |

## Current work

- [#159](https://github.com/tobbelobb/hp-sim5/issues/159) **B1** · Implementation · Flex · Shared force-transmission contract
- [#160](https://github.com/tobbelobb/hp-sim5/issues/160) **S5-S6** · Integration · Simulator · Bound the printing error of instantaneous storage
- [#161](https://github.com/tobbelobb/hp-sim5/issues/161) **M4-M6** · Investigation · Evidence · Establish a position-mode error bound
- [#162](https://github.com/tobbelobb/hp-sim5/issues/162) **M8-X3** · Investigation · Simulator bridge · Carry realized drive readback through collection
- [#163](https://github.com/tobbelobb/hp-sim5/issues/163) **L6-L7** · Investigation · Evidence · Identify recoverable and permanent extension on real line

## Scientific baselines

| Metric | Reported reference | Direction | Evidence |
|---|---|---|---|
| Bearing-only top-Z bias | −5.84 mm | Toward zero | [ablation](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/research/output/session-2026-12-01-timeseries-compliance-sysid/report.md) |
| Compliance probe EA bias with worn wheels | +33.2% | Toward zero | [worn](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/research/output/session-2026-12-03-pr149-worn-regression/report.md) |
| Sim–autocal ideal winding parity | ≤10⁻⁹ mm | Preserve | [parity](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/research/output/session-2026-12-03-pr149-autocal-fixes/report.md) |
| Archived HP5r winding correction error | 0.028 mm RMS | Reduce | [winding](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/research/output/session-2026-12-02-s5-winding-history/report.md) |
| Realized-force probe bias | About ±4% | Measure and reduce | [probe](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/research/topics/autocal-stretch.md) |
| COPacabana payload sag discrepancy | 50–58% | Explain before fitting | [sag](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/tests/fixtures/reference_data/darus4614_planeA.csv), [sag-replay](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/src/wasm/cable_solver/tests/darus4614_copacabana.rs) |
| Position-mode motor-friction error | Unknown | Establish bound | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/PHYSICS_implementation_map.md) |
| Real Hangprinter hysteresis parameters | Unknown | Measure and identify | [exceptions](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/PHYSICS_implementation_map.md), [nuisance](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/research/output/session-2026-12-02-a1-nuisance-audit/report.md) |

## Benchmark history

| Series | Revision | Measurement | Outcome | Experiment |
|---|---|---|---|---|
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [ed618ea9](https://github.com/tobbelobb/hp-sim5/commit/ed618ea96b053d5fd705787745720c067b980f8f) | [13.5 %](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `5d3d9bd704cc` |
| HP5r worn wheels, seed 1, matched pairs · Compliance probe EA bias with worn wheels | [dcb3dc8f](https://github.com/tobbelobb/hp-sim5/commit/dcb3dc8f943bc5994f29b696c344c9e7c9e398d7) | [33.2 %](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/research/output/session-2026-12-03-pr149-worn-regression/report.md) | reported | `10ab7d7f482c` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `7fe467a115e3` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [2eb5acf7](https://github.com/tobbelobb/hp-sim5/commit/2eb5acf779e9f82add6a2fffd3ecf36043f5a712) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `a4c02c1b1de9` |
| COPacabana PlaneA P1 prediction vs P0 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [49.8279 %](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `1da89553e6a8` |
| COPacabana PlaneA P1 prediction vs P1 measurement, blind EA v1 · COPacabana payload sag discrepancy | [5a22b7c1](https://github.com/tobbelobb/hp-sim5/commit/5a22b7c19921bf1604e89421de362ec1f8b4dd78) | [57.9742 %](https://github.com/tobbelobb/hp-sim5/blob/5a22b7c19921bf1604e89421de362ec1f8b4dd78/src/wasm/cable_solver/tests/darus4614_copacabana.rs) | passed | `ab0be3f3fb49` |
