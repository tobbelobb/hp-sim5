# Physics implementation map

[Live Physics Completion dashboard](https://tobbelobb.github.io/hp-sim5/physics/) · [Registry snapshot](https://github.com/tobbelobb/hp-sim5/blob/physics-benchmark-history/dashboard.md) · [Work packages and benchmark history](physics/README.md)

This map lists every phenomenon in [PHYSICS.md](PHYSICS.md#physical-phenomena). For each one it shows:
- how each implementation level handles it;
- what turns it on;
- how its parameters are handled;
- what evidence and tests support it;
- what it costs.

The levels follow the implementation order in [PHYSICS.md](PHYSICS.md#implementation-strategy).

The [semantic registry](physics/semantic_registry.md) defines the meanings that
cross layers. This map tracks the models, their fidelity and their evidence.
Layers can use different models within the same physical contract and its
agreed operating envelope. An in-scope omission or mismatch in activation
requires explicit maintainer approval of a bounded
[exception](#explicit-exceptions) (EX*n*). Until then, record it as an
[open gap](#asymmetries-ossification-findings) (A*n*) or proposed exception.
Numerical parity remains evidence for the inputs and entry points tested,
even when a wider integration gap is open.

Structural issues that callers work around belong in [OSSIFICATION.md](OSSIFICATION.md). Open research tasks (P1–P6) belong in [research/topics/cdpr-physics-gaps.md](research/topics/cdpr-physics-gaps.md).

**Audited revisions, 2026-12-02:**

| Repository | Revision |
| --- | --- |
| hp-sim5 | `f0500924`; A1 rows at `2a5be1fd`; S5, S6, A2 and A10 at `c1abb843`; A1, A2, A10, A12, L7, S5, S6, B1 and EX7–EX8 at `29874e56` (2026-12-03); CircPath simulator baseline at `aeb93260` |
| RRF/ReprapFirmware | `701a3f3a` |
| klipper | `387aa57c` |
| hangprinter-flex-compensation | `ab3b4fe` |
| hangprinter-forward-transform | `7d65e37` |

The B1 numerical contract extends the hp-sim5 audit at `7bfc119a`. The updated parity tests cover RRF at `452a6a3c`, Klipper at `c60e0861`, Flex at `d65dafc` and Forward at `b8f6f051`. [B1 integration checks](physics/work_packages/B1.md)

The S5/S6 unified winding history and G5/S6 decoupling implementation extends the hp-sim5 audit at `7230933e` (2026-12-07), with RRF at `65a26db34`, Klipper at `b00ab39fd`, Flex at `5494c96` and Forward at `2dbebe0`. [S5/S6 work package](physics/work_packages/S5-S6.md)

The L1/L3/S4 decoupling (intrinsic rope `EA` vs per-axis series structural compliance `C_struct`, excluded from S4 drum storage) extends the hp-sim5 audit on `physics/l1-l3-s4-decoupling` (2026-12-08), with RRF at `ba0c3be7a`, Klipper at `3a8324fb3`, Flex at `04fea52` and Forward at `498886a`.

The [semantic integrity audit](research/output/session-2026-12-08-physics-semantic-integrity-audit/report.md) traces the added gaps at `69382615`. Its source probes are historical evidence.

The [scene initialization regression](physics/work_packages/L1-L3-S3-S4.md#scene-initialization) follows up on A16 with solved startup forces in native and WebAssembly and a local drum load check for inextensible rope.

When a change touches a phenomenon at any level, update its row, its section and these revisions in the same PR.

## Executable hardware references

The simulator’s [calibrated held-out COPacabana benchmark](tests/benchmark/copacabana_calibrated.test.mjs) (`scripts/reference_data/calibrate_4614_copacabana.mjs`) is the headline ISO 9283 progress score: it fits frame scale, home offset and encoder scale on `20_Std_Load13900` PlaneA directly against the WASM solver while keeping all scene physics untouched, then evaluates blind on the 7 unseen PlaneA runs and all 8 unseen CircPath trajectories. The uncalibrated [PlaneA replay](tests/js/hp-sim-3d/copacabanaPlaneAReplay.test.js) covers commanded and measured spool motion through five settled poses, and the uncalibrated [CircPath contract](tests/fixtures/reference_data/circpath/contract.json) tests the moving reflector against FARO across two masses and four preload modes. Each linked row contributes to this system-level prediction. A single reflector trajectory cannot identify an individual row’s parameter. The [fixture guide](tests/fixtures/reference_data/circpath/README.md) defines the physical inputs, coordinate frame, scorer and simulator error limits. A new implementation can submit its own prediction on the same clock.

Run `npm run test:kinematics` when changing a transform. The [shared specifications and case guide](tests/fixtures/kinematics/README.md) connects G1/G4 routed geometry to the simulator scene baker, Rust physics, autocal, Klipper and the standalone forward solver. The runner also reads the six logged PlaneA controller targets and checks measured APC force changes and payload sag. Add `-- --firmware` to compare RRF motor counts against those targets and check the firmware’s S3/S4/S5/S6 storage transform and inverse. A separate autocal dataset test exercises S5 winding history across reversals.

The [motion transform contract](Kinematics_spaces_lists.md#the-implemented-motion-transform)
defines the routed length, direction force, relative payout and motor coordinates
used by Flex, Fwd and both firmwares. Its [executable payout cases](tests/python/test_line_transforms.py)
cover reeving, parallel lines, home tension and drum storage together.
A [cross-firmware round trip](tests/python/test_swivel_pulleys.py) compares both
firmwares' motor commands with an independent fixed-tension reference. Each
firmware then recovers the [reference poses](tests/fixtures/kinematics/rigid_poses.csv) from the other's motor commands within
0.1 mm per axis. The cases cover rigid geometry, loaded home, reeved parallel
lines, drum storage and nonlinear buildup on COPacabana geometry.

## Levels and legend

| Level | Where |
| --- | --- |
| **Evid.** Evidence | [ai_docs/externally_captured_reference_data](ai_docs/externally_captured_reference_data), [research/catalog.md](research/catalog.md), research reports |
| **Sim** Simulator | Rust engine [engine.rs](src/wasm/cable_solver/src/engine.rs); scenes in [public/usd_scenes](public/usd_scenes); host code in [src/js/cable_joints_3d](src/js/cable_joints_3d) and [hp-sim-3d/app](hp-sim-3d/app) |
| **Flex** Static force and flex transform | [hangprinter-flex-compensation](flex-compensation-dev/hangprinter-flex-compensation) |
| **Fwd** Forward transform | [hangprinter-forward-transform](forward-transform-dev/hangprinter-forward-transform). It uses the Flex configuration. |
| **RRF** | [HangprinterKinematics.cpp](RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp) (`M666`, `M669`) |
| **Klip.** Klipper | [winch.py](klipper/klippy/kinematics/winch.py), [kin_winch.c](klipper/klippy/chelper/kin_winch.c), [hangprinter_m569.py](klipper/klippy/extras/hangprinter_m569.py) |
| **Autocal** | [autocal/](autocal) |

**Implementation marks**

| Mark | Meaning |
| --- | --- |
| ● | Modelled with a physical parameter and active by default |
| ◐ | Modelled, but active only through a gate. The gate is named in the cell, for example a flag, scene, mode or nonzero parameter. |
| ≈ | Indirect compensation or mitigation, including effects absorbed into another fitted parameter. |
| ↗ | Interface to an external implementation, such as a driver command. |
| ◇ | Diagnostic or nuisance estimate without an independently exported physical model. |
| ○ | Not handled |
| ⊘ | Not handled, covered by an exception |
| — | Not applicable at this level |

Two activation gates recur:
- **flex**: flex compensation is on. Each level has its own switch:
  - Flex: `flexEnabled`, default true, can be switched off with `SetFlexEnabled`.
  - Fwd: its flex-enable flag.
  - RRF: `M666 F1`/`F2`, default off.
  - Klipper: `M666 F1`, default off (`winch.py`). `flex_compensation_algorithm` only picks the solver (`qp` by default).
  - Bare RRF and Klipper start with flex off. Calibrated configurations enable supported compensation ([A7](#a7)).
- Separate overrides switch off parts of the force model while flex is on: RRF `M666 B` and `P` (ignore gravity, ignore pretension) and Klipper `ignore_gravity`/`ignore_pretension`. They appear in rows L4 and E1.
- **torque**: the simulator motor is in torque mode, which autocal collection uses through `M569.4`. Printing uses position mode.

**Parameter handling** (Autocal column): *cfg* = read from config; *fit* = identified; *exp* = written to the firmware config; *diag* = reported only.

**Evidence labels**

| Label | Meaning |
| --- | --- |
| **M** | Physical measurement |
| **R** | A parameter inferred by fitting real data |
| **S** | Simulation experiment. This is not physical evidence. |
| **L** | Literature or analysis |

**Proposed test tiers** (PHYSICS.md does not define tiers yet)

| Tier | Contents |
| --- | --- |
| T0 | Unit tests under about 1 s: `cargo test` unit tests, `autocal/tests`, `test_winch.py` |
| T1 | Dataset replays and physics contracts, seconds: `darus*.rs`, `cable_physics.rs`, `spool_physics.rs` |
| T2 | Headless machine benchmarks, minutes: `tests/benchmark/*.test.mjs` |
| T3 | Full headless autocal CI benchmarks, fingerprinted. Run from [nodejs.yml](.github/workflows/nodejs.yml) through [autocal_benchmark_ci.py](scripts/autocal_benchmark_ci.py). |

## Overview matrix

Read this inventory alongside the [implemented motion transform](Kinematics_spaces_lists.md#the-implemented-motion-transform). L1 supplies its elastic correction. L2 is a candidate law at that same step, and L3 describes compliance elsewhere in the load path. A9 records the measurement needed to distinguish them. Package assignment schedules work on a row and has no bearing on whether the row appears here.

| ID | Phenomenon | Evid. | Sim | Flex | Fwd | RRF | Klip. | Autocal | Tests | Link |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| G1 | Anchor and attachment geometry | M | ● | ● | ● | ● | ● | ● fit anchors, cfg attachments, exp | T0–T3, [print installation](tests/js/hp-sim-3d/printInstallation.test.js) | [A25](#a25) |
| G2 | Reeving (U O N) | M | ● geometry | ● | ● | ● | ● | ● cfg | T0, T3 | — |
| G3 | Guy wires and spring length (Y) | S | ● geometry | ● | ● | ● | ● | ● cfg | T0 | [A11](#a11) |
| G4 | Swivel pulleys | R DaRUS-4614 | ◐ `SWIVEL` flag from `swivel:axis`, COPacabana only | ◐ radius > 0, valid axis | ◐ same | ◐ same | ◐ same | ◐ cfg | T0, T1 [CircPath](tests/fixtures/reference_data/circpath/contract.json) | — |
| G5 | Encoder origin: home-tension stretch | S | ● emerges (`initialTension`) | ● (`homeTension`) | ◐ flex flag | ◐ flex (`M666 T`, home-span only) | ◐ flex (`winch_home_tension`, home-span only) | ◐ configured home-load correction in point fit; legacy four-anchor measurement extension on eligible data | T0 | [A7](#a7), [A13](#a13) |
| G6 | Encoder origin: residual physical slack | S | ● emerges | ⊘? | ⊘? | ⊘? | ⊘? | ◇ additive range intercept, fitted subset and diagnostic export | T0, T3 | [A13](#a13), [EX6](#ex6)? |
| G7 | Unequal strand sharing, slack strands on a shared spool | S HP4, before `8aa519dc` | ● emerges | ○ | ○ | ○ | ○ | ≈ per-strand equal-strain target in measurement planning; fit assumes equal sharing | T3 | [A8](#a8) |
| L1 | Linear line flex (intrinsic rope EA) | M, R DaRUS-5171 | ● | ● | ◐ flex flag | ◐ flex (`M666 S`) | ◐ flex (`winch_spring_constant`) | ● fit effective span compliance for anchors (probe or VarPro); export `M666 S` only when L1/L3 separated (`export_m666_s`); provenance tracked (`intrinsic_known`/`legacy_effective`/`unverified`); intrinsic EA governs S4 | T0–T3 [CircPath](tests/fixtures/reference_data/circpath/contract.json) | [A7](#a7), [A9](#a9), [A16](#a16), [A17](#a17) |
| L2 | Non-linear line flex (tension-dependent EA) | M COPacabana sag, cause unresolved | ○ | ○ | ○ | ○ | ○ | ◇ diag | T0 synthetic, T1 error | [A9](#a9) |
| L3 | Structural compliance | S startup | ◐ `cablePath:seriesCompliance` (default 0) | ◐ `structuralCompliance` (default 0) | ◐ flex flag, `L3` snapshot | ◐ flex (`M666.1 C`, default 0) | ◐ flex (`winch_structural_compliance`, default 0) | ◐ cfg `M666.1 C`; ◇ joint L1/L3 diag (collinear on uniform workspace without independent rope EA); excluded from S4 | T0, T1 [line transforms](tests/python/test_line_transforms.py), [cross-layer parity](tests/python/test_swivel_pulleys.py), [startup](physics/work_packages/L1-L3-S3-S4.md#scene-initialization) | [A9](#a9), [A16](#a16) |
| L4 | Static tension distribution | M DaRUS-4614 preload trials | ● emerges | ● | ◐ flex flag | ◐ flex; `P` drops the pretension target | ◐ flex; `ignore_pretension` drops it | ● force profile | T0, T2, T1 preload and [CircPath](tests/fixtures/reference_data/circpath/contract.json) | [A7](#a7) |
| L5 | Viscous line damping | — | ● scene value 5 in machine scenes | ⊘ | ⊘ | ⊘ | ⊘ | ⊘ | none found | [EX4](#ex4) |
| L6 | Line hysteresis | L | ◐ world-global; CI injection only | ○ | ○ | ○ | ○ | ◇ VarPro `hyst` ([gates](#varpro-selection-gates)); ◐ transient estimator | T0, T3 | [A12](#a12), [A4](#a4) |
| L7 | Creep, permanent | L | ◐ hysteresis with recovery 0 | ○ | ○ | ○ | ○ | ○ VarPro `creep` removed (made anchors worse) | T0, T3 | [A12](#a12), [A4](#a4) |
| L8 | Catenary sag | L | ⊘ massless lines | ⊘ | ⊘ | ⊘ | ⊘ | ⊘ | — | [EX1](#ex1), [A25](#a25) |
| L9 | Thermal elongation | L | ○ | ○ | ○ | ○ | ○ | ○ | — | [EX2](#ex2)? |
| S1 | Spool radius and gearing | M | ● | ● | ● | ● | ● | ● configured input | T0–T3 | — |
| S2 | Buildup and layering (Q) | — | ◐ layering, see S2; combines with K/V | ◐ Q ≠ 0, excludes K/V | ◐ same as Flex | ◐ Q ≠ 0, excludes K/V | ◐ same | ◐ configured Q with O1 and K0 V0, anchor writes only | T0, T1 [moving tangent on a layer ramp](src/wasm/cable_solver/tests/spool_physics.rs), [winch motor coordinates](klipper/test/klippy/test_winch.py) | [A5](#a5) |
| S3 | Radial flattening (K) | M, R DaRUS-5171 | ◐ explicit K works with elastic or rigid rope, default 0 | ◐ `flexEnabled`, K > 0 (default 0) | ◐ flex flag, K > 0 | ◐ flex, K > 0, S > 0 | ◐ flex, K > 0, EA > 0 | ◐ cfg K > 0, S > 0, Q = 0, R > 0; not fit | T0, T1 [payout cases](tests/fixtures/kinematics/relative_payout.csv), [local drum load](src/wasm/cable_solver/tests/spool_physics.rs) | [A7](#a7), [A16](#a16), [EX5](#ex5) |
| S4 | Strained storage (V) | M, R DaRUS-3600/5171 | ● elastic cables (intrinsic EA only) | ◐ `flexEnabled`, V (default off, intrinsic EA only) | ◐ flex flag, V | ◐ flex, V1, positive intrinsic S, Q = 0 | ◐ defaults on with configured intrinsic EA and zero buildup | ◐ configured V or independently established EA, Q = 0 (excludes L3 and `spring_k_multiplier`) | T0, T1 [payout cases](tests/fixtures/kinematics/relative_payout.csv), [line transforms](tests/python/test_line_transforms.py) | [A7](#a7), [A16](#a16) |
| S5 | Winding history (LIFO by winding tension) | R DaRUS-5171 | ● general coil stack | ◐ LIFO coil stack (`spool_history.h`), `flexEnabled` + K/V | ◐ read-only spool snapshot (`spool_snapshot.hpp`, `S5`), flex + K/V | ◐ dual executed/planned LIFO stack (`spool_history.h`, 64-coil `float`), flex + K/V | ◐ main-thread timeline LIFO stack (`spool_history.h`, 256-coil `double`), flex + K/V | ● LIFO coil stack (`SpoolStack`, 256-coil, `closest_rho` merge) behind one replay (`replay_spool_material`) for pose fit, VarPro and traced compliance probes; untraced probes use a bounded local fallback | T0, T1 [spool history](tests/fixtures/kinematics/spool_history.json), [RRF lifecycle](tests/python/test_rrf_spool_history.py), [Klipper winch](klipper/test/klippy/test_winch.py) | [A7](#a7), [A15](#a15) |
| S6 | Initial storage tension | — | ◐ per path, default 0 | ◐ `initialStorageTension`/(U·N) base (default 0) with K/V | ◐ snapshot base `one_minus_rho_init` (`S5`) with K/V | ◐ `M666 Z`/(U·N) base (`rho_init`, default 0) with flex + K/V | ◐ `winch_initial_storage_tension`/(U·N) base (`rho_init`, default 0) with flex + K/V | ◐ from `M666 Z` (default 0 N), with K/V | T0, T1 [spool history](tests/fixtures/kinematics/spool_history.json) | [A7](#a7), [A13](#a13), [A15](#a15) |
| S7 | Dynamic slip, unwind/rewind asymmetry | M DaRUS-3600/5171 | ○ steady state only | ○ | ○ | ○ | ○ | ○ | — | P4 |
| S8 | Rope-on-drum friction ΔF_V | L Reichenbach | ○ | ○ | ○ | ○ | ○ | ○ | — | P3 |
| S9 | Radial crushing | L | ○ | ○ | ○ | ○ | ○ | ○ | — | P5 |
| S10 | Fleet-angle drag | L | ○ | ○ | ○ | ○ | ○ | ○ | — | P5 |
| B1 | Bearing friction ΔT_sheave | R COPacabana guidance loss; S HP5r | ◐ `bearing:frictionTorque`, band min(Δ, (e^{μθ}−1)T_lo) on the step's tensions: hp4_worn_bearings, CI injection | ◐ frozen contact route | ◐ fixed branch in pose solve | ◇ fixed-state payout query | ◇ fixed-state payout query | ◐ `--matched-pairs`: Δ from pair gaps, carried through fit, VarPro and planning; its error widens the anchor covariance; D per axis in the summary | T0, T1, T2, T3 | [A2](#a2), [A4](#a4) |
| B2 | Capstan friction at pinholes and rollers | — | ◐ per-material μ; HP5r pinholes μ = 0 | ○ | ○ | ○ | ○ | ○ | T0 | [A10](#a10) |
| B3 | Pulley inertia | — | ● | ⊘ | ⊘ | ⊘ | ⊘ | ⊘ | T0, negligible inertia only | [EX4](#ex4) |
| B4 | Pre-sliding friction (LuGre) | M DaRUS-5171 | ○ | ○ | ○ | ○ | ○ | ○ | — | P3 |
| E1 | Gravity and mover weight | M | ● | ● | ● | ◐ flex, not `B` | ◐ flex, not `ignore_gravity` | ● cfg; VarPro `alpha_split` ([gates](#varpro-selection-gates)) | T0–T3 [CircPath](tests/fixtures/reference_data/circpath/contract.json) | [A7](#a7), [A24](#a24) |
| E2 | Effector rotation | S HP4, before `8aa519dc` | ● 6-DOF | ≈ moment balance, no rotation | ○ 3T | ○ 3T | ○ 3T | ○ 3T | T3 indirectly, T1 [CircPath](tests/fixtures/reference_data/circpath/contract.json) | [A8](#a8), [A24](#a24), [A25](#a25) |
| E3 | Effector inertia | — | ● | ⊘ | ⊘ | ⊘ | ⊘ | ⊘ | T2 | [EX4](#ex4), [A24](#a24) |
| E4 | Bed and deposited-bead contact with Coulomb sticking and sliding friction | — | ◐ `printContact` (`collisionsEnabled`, illustrative unvalidated parameters) | ○ | ○ | ○ | ○ | ○ | T0 (`contact.rs`, `line_contact.rs`, `print_contact.rs`, `printContact.test.js`, `lineContact.test.js`, `linePrint.test.js`, `headlessWorld.test.js`) | [A23](#a23), [A24](#a24), [A25](#a25) |
| M1 | Open-loop stepper, missed steps, pull-out torque falling with speed | — | ● position mode; ◐ windings, driver voltage and iron losses (ideal fast-decay chopper) | ⊘? | ⊘? | ⊘? | ⊘? | ≈ slip recovery | T2 | [EX3](#ex3)?, [A26](#a26) |
| M2 | Closed-loop servo | — | ◐ servo drive (`servo:*`, HP4's ODrive) with a tracking setting, perfect by default | ⊘? | ⊘? | ⊘? model; ODrive driver passthrough | ⊘? | ○ | T2 | [EX3](#ex3)? |
| M3 | Torque-mode electromechanics | — | ◐ `torqueMode` | — | — | ↗ `M569.4` command | ○ `M569.4` placeholder | ◇ VarPro `alpha_split` | T0, T2 | — |
| M4 | Motor Coulomb friction and stiction | R COPacabana 56–119 N | ● 0.2%/0.3% hold, all modes | ○ | ○ | ○ | ○ | ≈ collection force is tuned above the measured breakaway | T0, T2, T3 | [A21](#a21), [EX7](#ex7) |
| M5 | Windage | — | ● all modes | ○ | ○ | ○ | ○ | ○ | T0 | [A10](#a10) |
| M6 | Cogging and force ripple | S HP3/HP4 | ● 1% hold at the configured pole pairs, all modes | ○ | ○ | ↗ ODrive anticogging passthrough | ○ | ◇ VarPro `ripple` ([gates](#varpro-selection-gates)); ◐ `--fit-force-ripple` (HP3, needs home offsets) | T0, T2, T3 | [EX7](#ex7) |
| M7 | Rotor inertia and mounted motors | — | ● | ⊘ | ⊘ | ⊘ | ⊘ | ⊘ | T2 | [EX4](#ex4) |
| M8 | Force realisation, commanded vs actual tension | S probe bias ±4% (COPacabana √2 is X3) | ● emerges | — | — | ○ | ○ | ◇ `alpha_split` | T0, T3 | [A3](#a3), [EX8](#ex8) |
| X1 | Encoder angle, unwrap and origin | M | ● exact | — | ● | ● | ● `M569.3` via simulator bridge | ● cfg; `--theta0-mode` | T0 | — |
| X2 | Encoder noise and quantisation | M | ○ | — | — | — | — | ◇ measures encoder noise | T0 synthetic | [A6](#a6) |
| X3 | Force readback (current → force) | M; R COPacabana √2 sensor gain | ● drive torque and strand snapshot | — | — | ◐ hardware `M569.8`, sim snapshot | ◇ sim bridge snapshot | ◇ sampled sweep and probe readback | T0 | [A3](#a3) |
| X4 | Motor-step quantisation | — | ◐ open-loop steps | ● integer steps | ● via Flex rounded `CartesianToMotorSteps` | ● | ● | — | T0 | — |

A "?" after an exception or a ⊘ means it is only proposed. Until a human approves it, treat the cell as an asymmetry. Each open gap has an owner level in [Asymmetries](#asymmetries-ossification-findings).

## Per-phenomenon detail

Paths are relative to the repo root. Numbers come from the cited sources. Wherever a source's provenance is unknown, the entry says so. Code locations are given by symbol name.

### VarPro selection gates

Hangprinter and Slideprinter runs use [joint range closure](autocal/closure_fit.py) at every acquisition density. Compatible earlier profiled recordings use the same fit and checks during replay. See the [replay and disturbance comparison](research/output/session-2026-12-13-joint-consolidation/report.md).

In joint closure calibration, [closure_fit.py](autocal/closure_fit.py) and [closure_history.py](autocal/closure_history.py) fit shared extension and load history and motor phase effects alongside the anchors. The table below records the selection rules of the retired VarPro estimator.

| Block | Phenomena it absorbs | Selected when |
| --- | --- | --- |
| `ripple` | M6 | `_detect_ripple_period()` scans 1–400 periods per turn. It needs at least one sensor motor with finite angles, ≥ 4 kept sweeps, ≥ 35% in-sample gain, leave-one-sweep-out folds that agree (all of them up to 10 folds, at most one dissent above that), and ≥ 65% held-out SSE improvement. Uncertainty replay (`anchor_uncertainty.py`) turns detection off but can reuse an already selected fixed period. |
| `hyst` | L6 | Real-world nuisances allowed (the default), ≥ 4 sweeps, linearised rms > 0.015 mm, and an SSE drop ≥ 25% |
| `alpha_split` | M8, M3, E1 | Run with gravity, and either gravity makes EA identifiable (`ea_grav_std < 0.10`) or the split drops the SSE ≥ 25% (rms > 0.015 mm). If identifiability appears only after the anchors converge, a post-fit retry with the split runs and is adopted only if it succeeds. |

- **Use and benefit** (2026-12-02 audit, [REPORT](research/output/session-2026-12-02-a1-nuisance-audit/REPORT.md)). Logged live fits in the preserved experiments selected `k` 165 times, `k,ripple` 110, `k,creep` 54, `k,ripple,alpha_split` 20, `k,hyst` 16 and `k,ripple,dir_fric,creep` once. An offline replay that drops one selected block at a time changes the worst-anchor error as follows:
  - `ripple`: better in 7 of 11 fits, with a median change of −0.09 mm. The sweep rms drops about 5×.
  - `hyst`: better in 3 of 3, by about 1 mm (for example 2.26 → 1.28 mm).
  - `creep`: the block increases the worst-anchor error in 5 of 7 replay fits, with a median change of +0.64 mm. Every replayed dataset injects *recoverable* hysteresis (90 s); none has permanent creep.
  - `alpha_split`: one fit, 1.14 → 1.24 mm.
  - `dir_fric` and `rw_creep` were removed in A1, and `creep` after this audit (2026-12-03, maintainer decision). `dir_fric` was selected once and cost 0.74 mm. `rw_creep` was never selected.
- The retired HP3 `--fit-force-ripple` option used a separate fit with home offsets.
- None of these blocks has a firmware parameter of its own. `ripple` and `alpha_split` are provisionally approved measurement-only nuisances ([EX7](#ex7), [EX8](#ex8)); `hyst` stays until a line model exists ([A12](#a12)). `resolve_measured_stiffness` treats the unseparated gravity fit as effective span stiffness. Report command-based fits as effective unless the property is independently established.

### Geometry and reeving

**G1 Anchors and attachments.**
- Simulator: USD prim positions; the effector is a rigid body.
- Firmware: anchors are set with `M669`. Attachments are `M666 E` in RRF and `attachment_*` in Klipper.
- Flex: the force solve balances the attachment moments (`test_attachments_balance_moments_on_the_mover`).
- Autocal: fits anchors from encoder sweeps. Winding and probe collection infer geometry from those observations. Configured anchor positions are excluded until verification of the final write. Attachment offsets remain a firmware model input. [Observation contract](physics/autocal_observation.md)
- Injection: `imperfect_machine.py` perturbs the anchors. `--top-offset-mm` and `--low-dz-mm` set them; otherwise they are drawn up to `--top-offset-max-mm` (default 50) and `--low-dz-max-mm` (default 30).

**G2 Reeving.**
- Firmware: `M666 U O N`; Klipper `winch_mechanical_advantage` and `winch_lines_per_axis`.
- Simulator: real pulley geometry in `hp5_pulley_reduced.usda` (U2:2:2:2:4).
- Tests: `test_buildup_model_scales_with_mechanical_advantage`, plus the HP5r T3 benchmarks.
- Each added sheave also adds B1 loss.

**G3 Guy wires and spring length.**
- Firmware's spring length is `U·d + Y` (`M666 Y`, `winch_guy_wire_lengths`, Flex `guyWireLengths`).
- On HP5r that expression omits 85.5 mm of effector-side reeving per path. That makes stretch per realised tension 2% wrong ([autocal-stretch.md](research/topics/autocal-stretch.md)).
- ⚠ [A11](#a11): the firmware spring length has no term for effector-side reeving.

**G4 Swivel pulleys.** This is a full-chain example.
- Evidence: DaRUS-4614 statics (`darus4614_copacabana.rs`: "swivel pulleys follow IK", "swivel statics").
- Code: `swivel()` in `engine.rs`; `swivel_pulley.h` in Flex, RRF and Klipper; `autocal/swivel_pulley.py`, which matches the firmware.
- Activation: every level defaults the axis or radius to zero, and only `copacabana.usda` authors `swivel:axis`. Consistent opt-in at every level is fine.

**G5 Home-tension stretch at the encoder origin.**
- The simulator baker uses `initialTension` to derive free-span rest lengths at the reference pose. Support deflection is shared over the full path, and the baked scene records the origin of each rest length. [Startup force evidence](physics/work_packages/L1-L3-S3-S4.md#scene-initialization)
- RRF `M666 T` and Klipper `winch_home_tension` supply modeled home direction load when flex is enabled. These are independent of X1 encoder zero and S6 initial storage. Stock HP3/HP5/HP5r default to zero home load.
- Autocal's legacy four-anchor equal-strain fit approximates **measurement** extension relative to an assumed unloaded origin. The per-point path handles current extension and configured home extension, including on eligible HP3 data. Ordinary profiled HP5/HP5r take that path. The default paths do not stack the two corrections. The current-only VarPro stiffness column is inconsistent with perturbing both elastic terms when `T > 0`. [Source trace and executable contrast](research/output/session-2026-12-08-physics-semantic-integrity-audit/home-reference.md) · [A13](#a13)

**G6 Residual physical slack at the encoder origin.**
- Autocal `home_offsets_mm` are additive range intercepts. The point fit can vary only the redundant subset, with prior and observability gates. Projected data and spool fitting disable the fit. The intercepts appear in diagnostics and a G-code comment. The applied firmware config contains no corresponding G6 parameter.
- Physical slack and the mechanical print datum remain unverified. Keep the intercept diagnostic. [A13](#a13) owns the software correction. [EX6](#ex6) stays proposed pending a measured bound and maintainer approval.

**G7 Unequal strand sharing.** When several strands share one spool, only the taut strand sets the encoder reading.
- Evidence (S), from the HP4 scene **before commit `8aa519dc`** ("Make HP4 and HP5 pulley-reduced top-line reeving non-chiral"): the effector rolled (E2), and at 0.99 N per strand one of each A/B/C parallel pair was below 0.1 N in 51–54% of poses. Feeding taut-line lengths into the production fit with zero stretch reproduced −7.02 mm D.z ([HP4 report](research/output/session-2026-11-18-hp4-autocal-dz-bias/report.md)).
- After `8aa519dc` the roll is about 0.008°/m on HP4 and 0.003°/m on HP5r. Slack incidence and the resulting anchor error have not been re-measured on the current scenes. Hardware is unverified.
- Autocal mitigates this through force planning (`equal_strain.py`): the equal-strain target is `/ min(N)` per strand rather than `/ min(N·U)`. In single runs that took HP4 from 4.57 to 1.52 mm and HP5r from 2.57 to 1.34 mm. The fit model itself assumes equal sharing.
- No transform models it. ⚠ [A8](#a8).

### Line mechanics

**L1 Intrinsic linear rope EA.** This is the best-supported phenomenon.
- Evidence: DaRUS-5171 EA (D-Pro 118.5 kN, Vectran 139.2 kN, PolyTropFOX 72.1 kN).
- Physical meaning: intrinsic axial stiffness `EA` (N) of one rope strand, shared by length-dependent span stretch `(U·d + Y)/(EA·U²·N)` and S4 strained spool storage `T_strand / EA`. Separate from L3 series structural compliance (`M666.1 C`).
- Simulator: `cablePath:stiffnessPerUnitLength`, always on.
- Flex: a linear spring (`FlexConfig::springKPerUnitLength`). Fwd applies flex only with its flex-enable flag.
- Firmware: `M666 S` and `winch_spring_constant`, used only with flex.
- Autocal:
  - Compliance probes measure span compliance holding any configured L3 `structural_compliance` unscaled (`c_total(λ) = λ·c_rope + c_struct`). They are on by default in simulation for flex machines and opt-in on hardware, and take about 150 s simulated per probe.
  - VarPro `k` is always active; `compliance_basis_components()` separates `g_rope`, `g_struct`, and `g_total = g_rope + g_struct` so rope stiffness (`dk_grav` / `dk_common`) and rope hysteresis (`hyst`) act strictly on `g_rope`, while force-driven perturbations (`dalpha_scale`, ripple, friction leverage) act on `g_total`.
  - `resolve_measured_stiffness()` separates effective span calibration (`interpretation = "effective_span_stiffness"`, `export_m666_s = False`) from intrinsic rope identification (`export_m666_s = True` only when joint L1/L3 separation is identifiable) and tracks configured `M666 S` provenance (`intrinsic_known`, `legacy_effective`, or default `unverified`). With `--known-rope-ea` (`stiffness_provenance = "intrinsic_known"`), independently supplied `M666 S` survives effective-compliance calibration and `M666.1 C` is exported instead.
  - `FlexModel.spool_rho` / `spool_rho_matrix` / `rho_init` strictly use intrinsic `rope_stiffness_n` (`spring_k_per_unit_length`), never `effective_stiffness_n` (`spring_k_multiplier`) or L3 `structural_compliance_mm_per_n`.
  - The [stiffness acceptance result](autocal/stiffness_acceptance.py) keeps the exact parameters used by the accepted geometry. Firmware export uses those values, including an explicit zero when clearing stale series compliance. A failed corrective fit propagates to acquisition without writing firmware parameters. [Fit and export tests](autocal/tests/test_compliance.py) · [Joint calibration tests](autocal/tests/test_joint_sweeps.py)
  - The probe is biased by ±4% because of force realisation (M8).
- Injection: `--stiffness-scale` sets the true/configured EA ratio (0.9 in the stick-slip CI); otherwise it is drawn within `--stiffness-error` (default ±0.2).
- Tests: `cable_physics.rs` (EA/L independent of guide count), `test_flex_reels_the_elastic_stretch_of_each_line`, `test_compliance.py`, `test_flex.py`, `test_line_transforms.py`, T3.

**L2 EA(F).**
- Evidence (R): the COPacabana P1 prediction of −1.85 mm under-predicts FARO sag at P1 (−4.40 mm) by 58%. Comparing that same prediction to FARO at P0 (−3.69 mm) gives a 50% cross-pose discrepancy (`copacabana_blind_payload_sag_quantifies_prediction_error`).
- The sag test holds simulated rest lengths fixed across payloads. The two STD hardware runs used separate homing preloads. At P0, for example, the first logged winch force changes from 64.0 to 119.6 N. Resolve the initial state before attributing the residual to L2 or L3 ([PlaneA fixture](tests/fixtures/reference_data/darus4614_planeA.csv)).
- Hangprinter runs at 2–30 N.
- Autocal: only the `force_dependent_stiffness` diagnostic in `compliance_sysid.py`. A synthetic load-stiffening identification test exists (`test_force_dependent_stiffness_detects_load_stiffening`).
- L3 competes as an explanation (P2). ⚠ [A9](#a9).

**L3 Structural compliance.**
- Modelled across all six layers as a constant per-axis series compliance `C_struct >= 0` (mm/N, effector-equivalent displacement per unit direction force, default `0.0`), so total span compliance `c_total(d) = (U·d + Y)/(EA·U²·N) + C_struct` is a derived quantity and structural compliance never enters S4 strained spool storage:
  - Shared header: `hp_total_span_extension` in `line_transforms.h` (byte-identical across Flex, RRF, and Klipper; handles both finite `EA` and strictly inextensible rope `spring_rate = 0`).
  - Simulator: `cablePath:seriesCompliance` (m/N per cable path, `c_path = 1e-3 · U² · N · C_struct`; default `0.0`), added to XPBD row compliance in `engine.rs` and `initialTension` rest-length baking in `cable_scene_baker.js`, excluded from `spool_rho` (`structural_series_compliance_extends_span_without_winding_onto_spool`). The baker allocates home deflection by geometric span length over every free span and applies each share when deriving that span's rest length. [Scene initialization reference](physics/work_packages/L1-L3-S3-S4.md#scene-initialization)
  - Flex & Forward: `FlexConfig::structuralCompliance` (mm/N per axis, default `0.0`) and `L3` snapshot tag in `spool_snapshot.hpp`.
  - RRF: `M666.1 C<c0:c1:...>` (`structuralCompliance`, mm/N, default `0.0`, exposed in `M409 K"move.kinematics"` and `WriteCalibrationParameters`), shared by `PayoutCorrections()` and `RebaseSinglePhysicsStateToPose()` (`ComputeSpanElasticCorrections()`). Updating `M666.1 C` preserves spool coils and uncertainty (`storageLawChanged = false`).
  - Klipper: `winch_structural_compliance` (mm/N per axis, default `0.0`, `winch_flex_set_structural_compliance`). Updating preserves spool coils and uncertainty.
  - Autocal: `FlexModel.structural_compliance_mm_per_n` (parsed from `M666.1 C` via `parseM666_1` / `m666["structural_compliance"]`), used by the loaded-range law in [flex.py](autocal/flex.py), the shared fit and planning sensitivities in [range_model.py](autocal/range_model.py), and the probe estimator in [compliance.py](autocal/compliance.py), and strictly excluded from `spool_rho` / `spool_rho_matrix` / `rho_init`. `estimate_rope_and_structural_compliance()` reevaluates S4 drum storage at candidate rope `EA` during joint `(L1, L3)` optimization and shows that on uniform-reeving Hangprinter workspaces in-situ fixed-pose probes alone exhibit strong L1–L3 collinearity (`|corr| > 0.99`), whereas holding an independently supplied intrinsic rope `EA` (`--known-rope-ea` / `fixed_rope_ea=True`) gives a conditional shared-C fit. The solver can export it as a vector without overwriting `M666 S` when its checks pass. The shared fitted scalar is an approved simplification, and per-axis configuration remains available.
- Physical evidence for Hangprinter/COPacabana L3 vs L2 remains open under P2. ⚠ [A9](#a9).

**L4 Static tension distribution.**
- COPacabana’s adaptive preload controller adjusts bounded cable-force targets in the wrench nullspace and feeds winch force error back into motor velocity. At 75% preload the main benefit appeared on the moving circle. The five settled poses showed no clear preload trend. The executable CircPath replay serves as a held-out check of the existing plant with recorded encoder motion before considering controller changes. The paper’s Eq. 14 computes geometric stiffness from pose and forces; it provides no independent rope modulus ([Reichenbach et al., §§2–4](https://doi.org/10.1007/978-3-031-94608-0_17)).
- Firmware and Flex solve for tensions with QP or Tikhonov. QP keeps them within `M666 I X` (`winch_min_force`/`winch_max_force`); Tikhonov treats `I` as a soft target. Firmware uses this only with flex.
- RRF `M666 P` and Klipper `ignore_pretension` drop the pretension target or lower bound. The gravity force solve still runs.
- Simulator: tensions emerge from the motors.
- Autocal: `equal_strain.py` builds the force profile from mover weight, reeving and gravity.
- Tests: `test_forces.py`, the Tikhonov tests in `test_winch.py`, the `hp4/hp5_pretension` benchmarks.

**L5 Viscous line damping.**
- Simulator: Kelvin–Voigt `cablePath:dampingPerUnitLength`. The code default is 0. All catalog machine scenes and `hp4_worn_bearings` author 5.
- No evidence sets the value.
- `tests/solver.rs` checks the damping law: a slack rope carries no damping force, and a rope that becomes taut damps only its newly stretched length. No test checks the authored value. `cable_physics.rs`'s pendulum energy test deliberately uses zero damping.
- Left out under [EX4](#ex4).

**L6 Line hysteresis.**
- Simulator: `elongation_hysteresis()` in `engine.rs` relaxes a retained elongation towards `h·ε_el`.
  - Loading uses τ_load = 0.25 s, hard-coded. Unloading uses `hysteresisRecoveryTime`; 0 makes it permanent.
  - It is world-global (`options[11..12]`, see [OSSIFICATION.md](OSSIFICATION.md)) and off in every scene.
- CI: the `*_hyst_stickslip` benchmarks inject h = 0.35 with 90 s recovery through `imperfect_machine.py --hysteresis-fraction --hysteresis-recovery-s` ([benchmark_history.py](autocal/tools/benchmark_history.py)). The sources do not say how these values were chosen. ⚠ [A4](#a4).
- Autocal:
  - VarPro may select `hyst` ([gates](#varpro-selection-gates)).
  - `compliance_sysid.py` fits a Zener model and reports the transient as "unidentified".
  - `--compliance-estimator transient` is an opt-in diagnostic. It was used in the #146 runs; its best HP5r run reached 2.18 mm in 12 sweeps, against 1.67–1.86 mm in 9 for `settled`.
  - #143 adds separate loading and unloading stiffness. It is a diagnostic, and so far it has only seen simulated probe data.
- Evidence: Reichenbach (L). No Hangprinter measurement. The retrospective says identification is "not achieved reliably".
- Tests: `cable_elongation_hysteresis_loads_retains_and_recovers` (T0), native parity, T3.
- Hysteresis is a line property, so it also acts while printing. That rules out a measurement-only exception. ⚠ [A12](#a12).

**L7 Creep.**
- Simulator: L6 with recovery 0 (`cable_elongation_hysteresis_loads_retains_and_recovers` asserts permanent retention).
- Injection: `--hysteresis-recovery-s 0`.
- Autocal: none. VarPro `creep` (one linear drift per anchor across sweeps) was removed on 2026-12-03: on the recorded runs it mostly absorbed recoverable hysteresis and made anchors worse ([gates](#varpro-selection-gates)). No run has injected permanent creep yet.
- No firmware term. Creep is a line property that acts while printing. ⚠ [A12](#a12).

**L8 Catenary sag.** The approved [EX1](#ex1) bound concerns payout error ΔL ≈ w²L³/(24H²). Print clearance depends on transverse displacement. [A25](#a25) needs a separate bound even inside the payout envelope.

**L9 Thermal elongation.** Proposed [EX2](#ex2), which is reopened:
- The cited evidence bounds *operational heating*: ≤ 9 K at 5 m/s and 180 N, with negligible slip impact (Reichenbach 2026).
- It does not bound *ambient* drift. HMPE has a negative axial CTE of roughly −10 ppm/K (literature value, not verified in-repo). That is about −0.15 mm on 3 m per 5 K.
- The exception needs a measured or literature bound against a Hangprinter error budget.

### Spool and drum

**S1 Spool radius and gearing.**
- Firmware: `M666 R L H J`.
- Autocal uses the configured radii and gearing. Establish those settings independently of the anchor fit.

**S2 Buildup and layering.**
- Klipper evaluates the buildup conversion in a cancellation-resistant form in both directions. An immediate flex-mode transition commands the difference between stepper motor coordinates at the same pose. The small-buildup and flex-transition regressions are in `test_winch.py`.
- The simulator's geometric layering and firmware's `Q` buildup approximation are different models of the same thing.
- Default by entry point:

| Entry point | Default |
| --- | --- |
| Catalog `hp3/hp4/hp5/hp5_pulley_reduced/copacabana` | No layering; the `*_w_line_layers` variants have it |
| Raw `createHeadlessWorld` | `lineLayeringEnabled = true` |
| Autocal | An explicit `--line-layering` collector option selects a catalogued layered preset where available. |
| Bare RRF and Klipper | RRF keeps `Q0.007`. Klipper starts at 0. |

- Flex rejects `Q ≠ 0` together with K or V (`ApplyConfig` in `flex.cpp`), and Fwd inherits that rule, as do RRF and Klipper. Joint calibration uses the configured positive Q at encoder zero with one line per spool and K0 V0. An accepted fit applies anchors only.
- The calculator uses a squared-radius law. RRF, Flex, Forward and Autocal use `R² = R₀² − U·O·Q·x` for positive payout `x` in axis-equivalent mm. Klipper uses `R² = R₀² − U·winch_buildup_factor·x`. Both coefficients have units of mm. Matching RRF on one Klipper axis requires multiplying `Q` by `O`. Simulator layering can run with K/V. The combined firmware model still needs verification. [A5](#a5)

**S3 Radial flattening.**
- The DaRUS-5171 D-Pro measurement was 0.299 µm/N at a 50.18 mm drum radius, equivalent to `K ≈ 0.015 mm²/N` on that rig. The lab test supplies the measured value explicitly.
- The simulator, firmware, and standalone transforms default to zero flattening. Explicit simulator flattening uses drum-side tension, including zero tension and inextensible rope. Startup and replacement spans use a static estimate until a matching reaction is available. [Drum tests](src/wasm/cable_solver/tests/spool_physics.rs)
- Autocal uses a configured machine value with positive finite S, positive radius and Q = 0. It has no estimator for K. RRF and Klipper currently require a positive finite EA to configure K, even when V is off. [EX5](#ex5)

**S4 Strained storage.**
- The simulator uses the configured intrinsic rope EA. The standalone transforms retain their explicit V setting. Standard RRF profiles use `V1` on constant-radius drums with known EA, and Klipper enables it when its existing spring setting explicitly declares intrinsic EA. Legacy numeric settings keep their previous startup behavior.
- Autocal honors the configured winding model. Autocal enables storage when applying an accepted fit that used independently known EA. A traced fit that identifies intrinsic EA replays winding with its candidate EA before saving updated geometry. Effective span stiffness and structural compliance stay out of the storage law. [A7](#a7)
- Tests: `spool_physics.rs` (including `structural_series_compliance_extends_span_without_winding_onto_spool`), `darus3600_rig.rs`, `darus5171_ropes.rs` (blind held-out 158/155 ppm), `test_spool_storage_pays_out_strained_flattened_line`, `test_line_transforms.py`, `test_flex.py`, `test_rrf_spool_history.py`, `test_swivel_pulleys.py`, `test_winch.py`, Fwd `test_forward.py`.
- Benefit in simulation: with strained storage alone, Print Squares HP4 RRF rose from 85.9 to 93.5 (PR #132). The reported 95.2 and COPacabana 45.2 → 67.1 also enabled K against a plant that then had the same flattening constant built in, so they measured model agreement rather than hardware accuracy.

**S5 Winding history.**
- All six layers now use a unified LIFO `(geom_mm, deficit_mm)` coil stack over an independent S6 prewound baseline (`rho_init` from `initialStorageTension` / `M666 Z` / `winch_initial_storage_tension`, default `0 N`; decoupled from G5 `initialTension` / `homeTension` / `M666 T` / `winch_home_tension`):
  - Simulator: `SpoolEnd` (`src/wasm/cable_solver/src/engine.rs`, 256-coil cap with `closest_rho` merge; tested by `spool_physics.rs` including `home_span_initial_tension_and_initial_storage_tension_are_independent` and `darus5171_ropes.rs`).
  - Shared headers & 6-operation lifecycle: Flex, RRF, and Klipper share pure-C99 `spool_history.h` and generic per-machine lifecycle container `physics_state.h` (`INIT`, `PREVIEW`, `PLAN`, `COMMIT`, `REBASE`, `UNCERTAIN`; `float`/`64`-coil in RRF via `PhysicsStateConfig.h`, `4,432 B` per `hp_physics_state` + `44 B` per `DDA` `physicsTransition`; `double`/`256`-coil in Flex and Klipper, `4,136 B` per axis). Header parity across Flex, Fwd, RRF, and Klipper (including `sheave_route.h`, `line_transforms.h`, `spool_history.h`, `physics_state.h`) is CI-enforced via `test_swivel_pulleys.py` and `.github/workflows/nodejs.yml`.
  - Read-only / speculative separation & `F0` tracking: Flex `--mode-position` and solver queries use non-mutating previews (`hp_spool_preview_*`), while sequential poses advance via `--trajectory` (`commit_pose`). Forward (`spool_snapshot.hpp`) reads explicit frozen `S5` spool snapshots (`<home_tension_N>` for G5 alongside `<omr_init>` for S6) for forward evaluation. `M666 F0` disables compensation output while continuing to track physical winding (`IsSpoolHistoryTracked`), and `F0 <-> F1` toggles reconcile executed endpoints (`hp_spool_state_sync_end`) without discarding coils.
  - Firmware lifecycles: RRF keeps separate `executedState` and `plannedState` in `HangprinterKinematics`, synchronized across `DDARing::CommitExecutedMove`, `DDARing::RebuildPlannedState`, `PlanRawMotorMove` (`G1 H2`), and `M37` simulation exit. Under the invariant that software operations never fabricate known physical history, identical `M666`/`M669` parameter resends are no-ops, compatible updates including G5 `M666 T` keep coils and uncertainty intact, storage-law/step-scale/axis-count updates (`M666 K/V/Q/Z/R/U/N/L/H/J`, `M666 S` with `V1`, `M669 N`, or `M502`) after motion preserve coils and mark `HP_PHYSICS_FLAG_UNCERTAIN` (`ApplyParameterChangeToPhysicsStates`; storage-only `M666 Z` and `M666 Z... D1` do not unhome axes), ordinary homing (`G28`/`homeall.g`) and coordinate rebases (`G92`/`G30`) only rebase coordinates via `OnCoordinatesRebased` (`RebaseSinglePhysicsStateToPose` / `hp_physics_state_rebase_rest` / `_enc`) preserving coils and sticky uncertainty, and only explicit `M666 D1` (optionally with `M666 Z...`, `InitializePhysicalStorageState` under prewound standstill preconditions) clears coils and uncertainty; interrupted homing or unmodeled raw moves also mark `HP_PHYSICS_FLAG_UNCERTAIN` without blocking motion, homing, torque mode, or calibration (`M409 K"move.kinematics"` exposes `spoolCoils`, `spoolCorrection`, `spoolUncertain`; `test_rrf_spool_history.py`, `test_flex_mode_position.py`). Separately, when RRF re-reads the position at standstill after a raw move and its forward transform finds no acceptable pose (`TryMotorStepsToCartesian` returns false), it reports the last known Cartesian position instead of motor positions and clears the homed axes, so only Cartesian moves wait for `G28`/`G92`; a rejected `M666`/`M669` (wrong array length, invalid value or `F` mode) changes no live parameter or spool history (`test_rrf_failed_forward_transform_never_reports_motor_mm`, `test_rrf_rejected_swivel_geometry_changes_nothing`). Klipper integrates `input_shaper` trajectories (`kin_shaper.c` `input_shaper_calc_coord`, including `pre_active`/`post_active` windows and `tail_sentinel`) in main-thread `winch_flex_prepare_flush` (`5 mm` sub-steps), serves background `itersolve` threads via lock-free binary search (`lookup_timeline_spool`), keeps `HP_PHYSICS_FLAG_UNCERTAIN` sticky across `winch_flex_reconcile_motor_positions`, `winch_flex_discard_after_ex`, and `winch_flex_set_spool_params`, preserves coils/deficit/uncertainty across `winch_flex_set_swivels` (G5 `winch_home_tension`) and ordinary `WinchKinematics.home()` / `SET_KINEMATIC_POSITION` rebases, reserves storage+uncertainty clearing strictly for explicit `WINCH_RESET_SPOOL_HISTORY` (optional `TENSION=...`), reconciles `homing:homing_move_begin/end`, and tracks `get_status()['spool_history']` without blocking operations while uncertain (`test_winch.py`).
- Autocal replays a bounded LIFO stack from the encoder and command history with K or V active. An initial fit uses command history and the assumed prewound density for unresolved winding. A second fit uses held-line loads reconstructed from encoder-fitted geometry and static equilibrium. Rough planning and traced compliance use the same frozen winding geometry. The ideal direction-to-strand projection is `F/(U·N)`. S6 `M666 Z` supplies the prewound assumption and is independent of G5 `M666 T`. The [instrumented replay](autocal/tools/spool_replay_diagnostics.py) reports typed research readings and their timing. [A3](#a3) · [Autocal contract](physics/autocal_observation.md)
- [Sparse joint Autocal](research/output/session-2026-12-12-autocal-design/report.md) pairs the original constant-force paths with new profiled paths on one continuous command history. The effective extension correction is confined to the range fit. Accuracy remains conditional on encoder scale and assumed winding loads.
- [Joint calibration trials](research/output/session-2026-12-13-joint-default/report.md) cover the default procedure for new standard HP3, HP4 and both HP5 anchor fits. Independent probes may authorize material updates after the corrected geometry passes validation. The same estimator can apply anchors with configured buildup if the fit passes the path checks. Both radius and buildup require independently supplied values.
- [Full calibration timing](research/output/session-2026-12-13-autocal-tempo/report.md) measures the joint collector with encoder-based sizing, shorter pullouts and direct reversals. The movement schedule changes which poses and load histories enter the fit. Validation and write criteria are unchanged.
- [Unhomed motion and fresh geometries](research/output/session-2026-12-14-autocal-holdout/report.md) checks drive limits in RRF and repeats the six timing results. On eight unseen geometries all eight runs saved anchors. Seven met the independent 2 mm target. Stressed reeved HP5 passed validation with 2.08 mm error.
- [Load history and motor phase](research/output/session-2026-12-13-joint-history/report.md) recovered the reeved HP5 stress calibration in simulation. The joint fit integrates delayed strain changes at the active length of line. It keeps this estimate separate from drum storage. The planner also narrows the upper line range after a failed excursion. Hardware accuracy remains unverified.
- Collector `spool_trace` structure and provenance rules:
  - Each session holds its id, angle scale, re-zero flag, read count, and columnar rows where an axis moved `> 0.05 deg` or saw new `M569.4` forces. Points place by session + read count, compaction keeps 3,790 of 17,791 rows within `0.0001 mm`, and sweep merges enforce the 1 mm inter-session join tolerance (`--return-to-origin`, `test_spool_history_continues_across_collector_restarts`). Untraced collections raise `untraced_history_error` when K/V are active.
  - Position-mode axes estimate tension via point equilibrium against torque-mode forces (`0.028 mm` RMS correction error on archived worn HP5r, `+0.015 mm` bias; `1 N` uniform tension error shifts correction by `~0.01 mm`; [worn report](research/output/session-2026-12-02-s5-winding-history/report.md), [sampling/anchor bounds](research/output/session-2026-12-03-pr149-autocal-fixes/report.md)). On full archived HP5r datasets (`b1-default-clean-head-9252c6bf`, `b1-cap-clean-seed1-20261205-continued`, both with unset `M666 T` and `M666 Z`, so S6 defaults to `0 N`), `52.4%`/`49.6%` entries come from commanded `M569.4` forces (`0%` independent tension measurements), and equilibrium + carry resolves raw `47.6%`/`50.4%` missing position-mode entries to `0` missing winding rows; omitting S5/S6 doubles truth-consistency RMS (`0.0222 -> 0.0441 / 0.0444 mm`) and biases top home offset `+0.464 mm`.
- Limitations of instantaneous or conflated compensation & verification ([unified S5/S6 validation report](research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md)):
  - Instantaneous compensation errs by `0.0383–2.1968 mm` Cartesian RMS (`0.0637–3.1510 mm` max) across HP3/HP4/HP5r/COPacabana multi-reversal paths (`0.117–6.880 mm` on unreset re-home), degrades `5.0x` to `0.9311 mm` RMS (`1.5775 mm` max) on matched segmented `G1 H2` COPacabana `K = 0.25` simulation while unified S5/S6 holds `0.1229 mm` RMS at `K = 0.015` and `0.1325 mm` RMS at `K = 0.25` (`0.2981 / 0.2896 mm` RMS on faster native Cartesian `G1`). When COPacabana drums hold slack-wound line (`Z = 0 N`) while spans are tensioned at `M666 T ≈ 61.5 N`, `decoupled_Z0` holds `0.1399 mm` RMS (`G1 H2`) / `0.2990 mm` RMS (`native G1`) whereas conflating `Z = T` degrades tracking `12.0x` / `5.9x` to `1.6748 mm` / `1.7758 mm` RMS.
  - Parity & exactness: With distinct `T = 65 N` and `Z = 20 N`, ideal `SpoolStack` matches `SpoolEnd` to `1.86e-12 mm` max (`451` steps), and unbounded C99 `double` matches exact `Fraction` arithmetic to `4.59e-13 mm` max (`2,000` steps). Over `20,000` steps vs `double4096`, `float (geom, deficit)` cuts pure float32 cancellation `~90.5x` vs `float (geom, rest)` when unmerged (`1.41e-7` vs `1.27e-5 mm` at `cap = 4096`), RRF `float64_rrf` (`cap = 64`) holds `0.000521 mm` RMS (`0.004708 mm` max) vs `0.09494 / 0.09142 mm` RMS (`175–182x` worse) for `oldest`/`newest` merging and `0.000406 mm` max on a 256-layer staircase (`0.04673 mm` analytical bound). All compiled layers pass [spool_history.json](tests/fixtures/kinematics/spool_history.json) and `test_cross_layer_s5_s6_multi_reversal_trajectory`.
  - Indirect hardware support: compiled `spool_history.h` (`double256` & `float64_rrf`) cuts blind `DaRUS-5171` `WC180/DP75` held-out cyclic LSV error from `-2057.6 ppm` (`-24.88 mm` under the unified observation model) to `-42.8 / -41.5 ppm`, leaving a `-4.81 / -4.80 mm` raw test-vs-load drum-difference residual (`b0` diameter offset + unmodeled load-drum compliance/creep). Direct Hangprinter spool displacement + span tension validation on hardware remains open under Physical validation ([A5](#a5) covers the combined model).

**S6 Initial storage tension.**
- Simulator: `cablePath:initialStorageTension` per strand (default `0 N`, independent of `cablePath:initialTension`).
- Flex, Forward, RRF, Klipper, and Autocal derive `rho_init` (`one_minus_rho_init` in `spool_history.h`, defaulting to `0 N`) strictly from `FlexConfig::initialStorageTension` / RRF `M666 Z` / Klipper `winch_initial_storage_tension` / Autocal `M666 Z` divided by `U·N` (or `spool_snapshot.hpp` `<omr_init>`) when flex + K/V are enabled, completely independent of G5 `M666 T` / `homeTension` / `winch_home_tension` (the historical COPacabana reference supplies its own home loads and prewind explicitly). Tested by `spool_history.json`, `motor_cases.json` (`drum-storage-decoupled`), `spool_physics.rs`, `test_kinematics_contract.py`, `test_rrf_spool_history.py`, and `test_winch.py`; default gating tracked in [A7](#a7).

**S7–S10 Dynamic slip, rope-on-drum friction, radial crushing, fleet-angle drag.**
- Not modelled at any level: P4, P3, P5, P5.
- The simulator matches steady-state DaRUS-3600/5171 strained-storage ratios within 300 ppm.
- The spool's capstan μ = 0.2 (`SpoolMaterial`) only holds the line on the drum; it is not a loss model.

### Bearings and line guides

**B1 Pulley-sheave bearing friction.**
- Model (Coulomb): a passive wheel with bearing torque τ_b and line radius r holds |T_in − T_out| ≤ Δ = τ_b/r, independent of tension. The line radius is the wheel radius plus half the cable width when layering is on. HP5r at 0.002 N·m and r = 6.5 mm gives Δ = 0.3077 N with layering off (the archived runs), or 0.2667 N with the 7.5 mm layering default.
  - A proportional efficiency per sheave was rejected. COPacabana's percentages come from static force closure, which cannot tell a constant loss from a proportional one, and the simulator is Coulomb. Revisit if hardware force readback (X3) shows a load-proportional loss.
  - Strand k of a rope has passed n_k lossy wheels, counted from the spool. The counts come from the reeving, not from U. HP5r lower (U = 2): spool → anchor (guy) → effector pinhole → two effector wheels → effector pinhole → anchor, so n = [0, 2]. HP5r top (U = 4): spool → anchor wheel (guy) → effector, anchor and effector wheels → attachment, so n = [1, 2, 3, 4]. Pinholes and eyelets lose nothing (B2, [A10](#a10)), and the guy carries the spool-side T0.
  - When every wheel slides in the direction s at the spool (+1 reeling in) and has sufficient traction, T_k = T0 − s·n_k·Δ, and per line F_line = U·T0 − s·D with D = Δ·Σn_k. At 0.3077 N, D is 0.62 N per lower line and 3.08 N per top line. At rest each wheel can hold any difference inside its band. The command-based fallback assigns zero correction to unresolved motion.
- Simulator: `bearing:frictionTorque` on Wheel prims. A worn wheel holds `|T_L − T_R| ≤ min(Δ, (e^{μθ} − 1)·T_lo)` on the current step's tensions, with Δ = (τ + inertial)/r. Slipping, it steps the tension by that band.
  - Tensions are the ones the solve reports. `friction()` takes a slipping wheel's ratio from the last step's reported tensions. `transport()` checks a sticking wheel against its band on this step's reported tensions. When the step's solve repeats for link states, the repeat also takes slipping wheels' ratios from this step's tensions.
  - Transients converge on the step. While a slipping wheel's drop misses its band by over 1% (`BAND_TOLERANCE`), `transport()` repeats the solve with the slip directions kept, up to 4 times (`REFINES`). The repeat steps the row by the bands from a start tension that keeps the row's elongation; keeping the start tension itself overshot and diverged at one substep. A 0.4 mm jump that doubles a slipping chain's tension used to carry each drop to 0.387 N against a 0.198 N band (the ratio 1 + Δ/T of the last step); it now holds the band on that step. Sticking wheels are only checked while state solves remain (4, `SOLVES`), so a sticking wheel can end a step past its band when they run out.
  - Scenes without worn wheels skip these passes. Clean HP5r runs are bit-identical with and without the skip, and no faster within noise.
  - Checkpoints carry the state a cable keeps between steps (spool state version 2): slip states, segment strains, hysteretic strain, and worn wheels' rim travel and speed. A slipping worn-wheel chain resumes bit-identically (`slipping_worn_wheels_resume_from_a_checkpoint`); without them it resumed 5e-8 N off.
  - Strain-based tensions differ from the reported ones by the solver's damping and residual. A ratio from them made the reported drop T/T_strain times the band: 1.15–1.17 Δ on the top lines in the rise, 0.76 Δ in the descent. The lower lines' second wheel under-slipped (down to 0.33 Δ) after the old test's large start transient.
  - The inertial term follows the rim's acceleration averaged over 10 ms (`RIM_AVERAGING`). A reaction from the last two steps alone amplified the solver's noise by I/(r·dt)².
  - HP5r (T1, `hp5_sheave_friction`). The effector settles at rest at z = 0.087 m, then rises; three rise lengths vary where the hold and the descent start.
    - Rise: 36–46 mm/s at 4 substeps, 15 mm/s at one.
    - Descent: 144–162 mm/s at 4 substeps, 31–35 mm/s at one.
    - Averaged over the last 0.1–0.2 s, every lossy wheel drops 0.999–1.001 Δ while travelling, at both substep counts and in every variant. Every single step is within 0.013 Δ of Δ at 4 substeps and 0.005 Δ at one. The test checks 1 % and 3 %.
    - The test sets all five torques in one frame. Sent one per step, they left four spools holding position as open-loop steppers for 1–4 steps, and at one substep the drops then alternated about Δ by up to 0.17 Δ in one step. That start decided the mean too: 0.960–0.972 Δ in the 1300-step rise, depending on the stepper model and the parity of the settle's length. Whether other starts make the engine chatter at one substep was not checked. [Measurements](research/output/session-2026-12-22-worn-wheel-chatter/report.md)
    - At 4 substeps the held effector moves under 1e-11 m and every wheel holds inside its band.
  - Open: at one substep the slower rise stops the effector at z 0.13–0.14 m, where the hold torques exceed what the bands hold at 4 substeps too. The held effector creeps 0.06–0.75 mm in 0.5 s (0.75, 0.24 and 0.06 mm for rises of 1300, 1500 and 1700 steps). A test keeps it below 1 mm.
  - Cost on HP5r with every wheel worn, per update (native, no PGO, T1 phases, rise 1500): 295–316 µs at one substep and 0.95–1.01 ms at 4. The on-step convergence added under 10 µs at one substep and nothing measurable at 4.
  - Only `hp4_worn_bearings.usda` authors it (25 wheels).
  - `hp5_pulley_reduced` gets 0.002 Nm only through `imperfect_machine.py --bearing-friction` in the `hangprinter_5_pulley_reduced_hyst_stickslip` benchmark.
  - `copacabana.usda` has none.
- Evidence:
  - (R) COPacabana's 3.6% lower-axis and 12.8% upper-axis figures are directional guidance-loss coefficients. They were *fitted to static force closure*; bearing torque was never measured. The fit cut the residual from 133.4 to 46.2 N ([report](research/output/session-copacabana-planea/report.md)).
  - (S) In the HP5r ablation, 0.002 Nm alone gives a −5.84 mm top-anchor Z (−6.03 mm with oracle EA) and a 33.4% apparent transient that mimics hysteresis ([REPORT](research/output/session-2026-12-01-timeseries-compliance-sysid/report.md)).
  - (S) The native rig verifies matched proximal loads of 2 and 15 N in both directions. It tests a grip-limited middle wheel, an interior hold, material conservation and exact continuation from a held checkpoint. On archived seed-1 HP5r sweeps, the saturated bearing model lowered mean error on 177 load-matched reversal pairs from 0.284 to 0.024 N. Most top-rope reads in position mode show mixed signs along the route. [Matched contact evidence](research/output/session-2026-12-10-b1-matched-contact/report.md)
- Flex and Fwd evaluate supplied finite-traction contact states. RRF and Klipper expose read-only fixed-state payout queries. See [the package](physics/work_packages/B1.md) for the frozen-state domain, parity and held-rope counterexample.
- Autocal: `--matched-pairs` (default off) revisits every sweep point from half a step beyond it, which reverses each moving line. Unrecorded force biases that do not reverse cancel in the pair gaps. `fit_sheave_friction_from_pairs` fits one shared Δ to them at fixed geometry, and `PosePhysicalModel.sheave_friction_n` carries it through the pose fit, VarPro, covariance, jackknife and observed-data planning. Candidate sweeps plan with Δ = 0 because their directions are unknown.
  - Point refits can explicitly consume simulator strand loads. The aligned Flex inputs use the distal legs for free-span strain and the proximal loads for guy strain, after the shared payout. At fixed EA, the archived worn and clean runs give +0.104 and +0.553 mm top-Z error with these loads. Ordinary calibration still needs a validated way to obtain the forces on held ropes. [Diagnostic refits](research/output/session-2026-12-10-b1-matched-contact/report.md#anchor-refit)
  - The anchor covariance marginalises Δ: the anchors were fitted at an estimated Δ, so its variance (`std_n`²) enters through the two-stage formula, I − b bᵀ/(1/σ_Δ² + bᵀ I⁻¹ b) with b = Jᵀ ∂r/∂Δ / σ² (`with_fixed_estimate_uncertainty` in `pose_planning.py`, checked by Monte Carlo). The CIs remain conditional on the fitted EA, and pose planning still ranks candidates on information conditional on Δ. The summary exports D per axis as `sheave_friction`, which no firmware reads yet.
  - A revisit pairs with the latest earlier forward point of its sweep that has the same leg (sensor anchor) and drive setpoint (`matched_pairs`). The pair counts only if every torque-controlled line moved past the 0.5 mm deadband into both points and reversed between them. On the archived worn run, 30 of 120 pairs fail: 12 leg-start forward points and 18 extra-sensor approaches under 0.5 mm.
  - With `--no-fit-home-offsets`, Δ is fitted on the point-fit anchors.
  - The fit returns no Δ, with a warning, when the gaps do not depend on Δ or the machine's wheel counts are unverified. Only HP5r (`SHEAVE_TOPOLOGY_VERIFIED`) is verified; other machines would rest on the canonical block-and-tackle guess.
  - D is a saturated estimate: every resolved line is taken to slip by the full band. The gaps also carry line stretch, so Δ and D move with the compliance probe's EA. The fit reports `d_delta_d_log_ea_n`, about +0.34 N per unit log EA on the worn HP5r run, so a 5% EA error moves Δ by 0.017 N. A line at rest, or one that has just reversed, carries any bias inside ±D. On the current engine, the worn run's pairs give Δ = 0.3073 N at true anchors and EA (truth 0.3077 N). The 7% bias seen earlier came from the old engine's band, which let a wheel drop about twice its band when tension jumped ([diagnosis](research/output/session-2026-12-03-pr149-worn-regression/report.md)).
  - A1 removed the stand-ins: VarPro `dir_fric`, `--fit-sensor-force-offset` and `--adapt-friction-force-floor`.
  - Historical, before S5: Δ is identified, but anchors are not fixed ([report](research/output/session-2026-12-02-b1-matched-pairs/REPORT.md)). In a live HP5r run with 0.002 N·m bearings, Δ came out at 0.315 N (truth 0.308), and a clean run gave 0.002 N. Top Z was −4.57 mm, though, against −2.95 mm without pairs and −0.74 mm clean. With the true Δ and EA, the same data still gives −4.73 mm. Forward points alone fit at the clean residual level (0.034 mm) at Δ = 0, with top Z −5.85 mm. So static points carry a friction effect that the force model cannot represent, and it depends on which sweeps were collected. Pairs cost about 45% more simulated time.
- Tests: `worn_bearing_resists_the_line` and `sheave_friction.rs` (T0, including a tension jump while sticking and rim inertia), `hp5_sheave_friction.test.mjs` (T1), `hp4_worn_bearings.test.mjs` (T2), `anchor_friction.test.mjs`, the HP5r stick-slip T3. Autocal T0: `test_sheave_friction.py` (reeving counts, pair-gap estimator, D export, VarPro and planning with Δ) and the matched-pair case in `force_sweep_settling.test.mjs`.
- Injection: `--bearing-friction`. ⚠ [A4](#a4).
- This is P1 and the retrospective's recommended next task. ⚠ [A2](#a2).

**B2 Capstan friction at pinholes, eyelets and rollers.**
- Simulator: `exp(μθ)` per material. In `hp5_pulley_reduced.usda`, `PinholeMaterial` μ = 0, and `WheelMaterial` μ = 0.5 (rim grip, so the line turns the wheel).
- Research confirms there is "no pinhole or wheel friction in the sim" for default scenes.
- Not modelled downstream. ⚠ [A10](#a10). Either state "μ = 0 at Hangprinter eyelets" as an assumption, or fold eyelet loss into the B1 work.

**B3 Pulley inertia.**
- Simulator only.
- The free-wheel Atwood test uses negligible inertia. The bearing inertial term only applies to a passive wheel that has a bearing attribute (`friction()` in `engine.rs`).
- No test validates finite-inertia tension transmission. Left out under [EX4](#ex4).

**B4 LuGre pre-sliding friction.** Not modelled; the simulator's Stribeck curve is memoryless. P3 proposes an opt-in attribute that works in both motor modes.

### Effector

**E1 Gravity and mover weight.**
- Simulator: `physics:gravityMagnitude`.
- Firmware: `M666 W` and `winch_mover_weight`, flex only. RRF `M666 B` and Klipper `ignore_gravity` switch gravity off inside the flex solve.
- L4 has the matching pretension overrides: RRF `M666 P` and Klipper `ignore_pretension`.
- Fwd uses gravity (`test_forward_uses_gravity_and_near_planar_range_information`).
- Autocal: `equal_strain.py`. VarPro's `alpha_split` uses gravity to separate EA from force scale ([gates](#varpro-selection-gates)).

**E2 Effector rotation.**
- Simulator: 6-DOF rigid body. Torque-free rotation uses implicit midpoint integration of body angular momentum and a matching orientation update. The [rotation test](src/wasm/cable_solver/tests/native_engine.rs) checks world angular momentum and rotational energy at a 2 ms step.
- Flex balances moments but solves only translation. Everything else is 3T.
- Quantified in simulation (S) ([report](research/output/session-2026-11-18-hp4-autocal-dz-bias/report.md)):
  - HP4 **before `8aa519dc`**: median roll 0.097°, maximum 0.27°, about 0.21°/m off-centre. HP3 median roll is 0.003°.
  - After `8aa519dc` removed the chiral top-line reeving: about 0.008°/m on HP4 and 0.003°/m on HP5r.
  - No hardware measurement.
- Roll affects strand sharing through G7. [A8](#a8) needs a current-scene bound on slack incidence and anchor error. During printing, rotation also displaces the tip directly and moves the cable endpoints. See [A24](#a24) and [A25](#a25).

**E3 Effector inertia.**
- The simulator uses rigid-body mass and inertia. The [raised scene installations](hp-sim-3d/CABLE_CLEARANCE.md) retain those values while extending the local tip offset. Added weight, balance, inertia and possible tool bending remain unbounded ([A24](#a24)).
- Klipper's `flex_pretension_accel` is a ramp limit, not a force model.
- Left out under [EX4](#ex4). It covers the static transforms and autocal's fitting models; collection settling and the transient estimator are dynamic and stay in scope.

**E4 Bed and deposited-bead contact with Coulomb sticking and sliding friction.**
- Simulator only, gated on `printContact` and `collisionsEnabled !== false` (`solver.rs`, `printContact.js`).
- Models unilateral point contact of the nozzle tip against the rigid bed (`z = 0`) and the exposed tops, sides and undersides of deposited material (one material face per substep, with incremental curing stiffness), spherical bed probes on rigid-frame members (`BED_RADIUS`, including the spools that Slideprinter carriages rest on), zero-restitution rigid-bed depenetration, and per-probe Coulomb sticking and sliding friction (`CONTACT_FRICTION` μ).
- Lines bend over the edge of the bed and round printed parts (`line_contact.rs`). A span that meets one is split there for the length of a step, as by a guide with capstan friction. The bed is the one that is drawn, sized by the loaded part. For lines, the print is rigid and solid from its top down to the bed, on a grid of 1 mm (`print_relief.rs`). Slack lines have no weight.
- Default parameters (`hot = 1000 N/m`, `solid = 50000 N/m`, `setTime = 3 s`, `μ = 0.2`, and `0.45` for a line on an edge) are illustrative and unvalidated against hardware.
- Recorded `tools[].forces` (`[bedN, materialN]`) is simulator-only diagnostic output and stays outside Autocal ([force observation contract](physics/force_observation.md)). ⚠ [A23](#a23).

### Motor and drive

The simulator has one motor model (`motors()` in `engine.rs`). The mode only chooses the drive term, the torque k_t·I that the driver produces. The passive rotor losses act in every mode. Motor attributes come from USD through [rust_physics_engine.js](src/js/cable_joints_3d/rust_physics_engine.js). JS supplies the fallbacks for the basic attributes (`numPolePairs` 50, `maxSpeedRad` 600, `dampingCoeff` 0) and passes `NaN` for absent optional torque terms and windings; Rust then computes those defaults. ω is rotor speed and τ_h is `holdingTorque`.

| Mode | Used by | Drive term |
| --- | --- | --- |
| Torque (`torqueMode`) | Autocal collection and homing through `M569.4` (`force_tuning.mjs`, `uncalibrated_actions.mjs`, `simulate_homing.mjs`) | Closed loop: the servo drive's torque mode (below), or `targetTorque` exactly with perfect tracking. Otherwise `targetTorque · clamp(1 − |ω|/maxSpeedRad, 0, 1) − (τ_h / maxSpeedRad) · ω`. The droop and the damping are back-EMF: the current falls with speed. `maxSpeedRad` falls back to 600 rad/s. |
| Closed-loop position (`closedLoop` or the world option) | Printing | With a servo drive (`servo:*`, all shipped stepper scenes): `servo_drive()`, below. With perfect tracking (`opt::SERVO_SPEEDUP` = +∞, the app's default), the rotor turns to its target through each step and the cable cannot turn it. Without a servo drive, `servo()`, a PID limited to τ_h whose current loop is taken as ideal, with no back-EMF term. |
| Open-loop position | Printing | With windings (`driveCurrent`, `phaseResistance`, `phaseInductance`, `supplyVoltage`, all shipped stepper scenes): the torque k_t·(−i_a·sin pθ + i_b·cos pθ) of the phase currents, which a chopper regulates to the microstep sine within the supply voltage (below). `dampingCoeff` is not used. Without them, an ideal current source: detent `−τ_h · ⟨sin(numPolePairs · Δθ)⟩ − dampingCoeff · ω`, where `dampingCoeff` stands in for back-EMF. Both are averaged over the phase the rotor sweeps against the field during the step, so a slipping rotor does not alias. The driver turns the field evenly through the step, from last step's target to this one, as a real driver issues its steps. |

- *Servo drive (M2).* A field-oriented BLDC drive as Hangprinter v4's ODrives (firmware v0.5.5) run it, geared to the spool by `servo:gearRatio`. Motor side, at the 8 kHz drive's limit of one 2 ms step:
  - Position loop: velocity command `pos_gain · (θ_target − θ)`, clamped to `velocityLimit`. Step and direction carry no feedforward (RRF sends none over CAN), so a moving target is followed at a lag of ω/`pos_gain`: 0.43 rad of spool at 20 rad/s.
  - Velocity loop: torque command `vel_gain · (ω_command − ω) + ∫ vel_integrator_gain · (ω_command − ω) dt`. The integrator integrates through the step (backward Euler); while the current limit holds, it decays by 0.99 per 125 µs, as ODrive's does.
  - Current loop: a first-order lag with `currentBandwidth`; over a step the mean torque is (1 − g)·command + g·τ₀, g = (1 − e^{−x})/x, x = bandwidth·dt.
  - Limits: `currentLimit` · `torqueConstant`, and the q-axis currents (d = 0) whose voltage, R·i + k_e·ω across the resistance and back-EMF with p·ω·L·i across the inductance, fits within ODrive's modulation limit 0.462·`busVoltage` (k_e = k_t/1.5 in its amplitude-invariant frame). At 24 V the HP4 ODrive's 20 A holds to 560 rad/s, past its 364 rad/s (58 turn/s) velocity limit.
  - Torque mode: the requested torque within ODrive's torque-mode velocity limit `vel_gain · (±velocityLimit − ω)`, implicit in the rotor's speed, and the current and voltage limits, through the current loop.
  - Not modelled: the encoder's velocity estimate (PLL, 1000 rad/s) and resolution (8192 cpr), ODrive's overspeed error at 1.2 × the velocity limit (a real drive would disarm), the motor's own rotor inertia reflected through the gear (the scenes keep their 5·10⁻⁵ kg·m² spool), cogging of the BLDC, field weakening.
  - The scenes take ODrive's parameters from `tobbelobb/hangprinter` (`firmware/ODrive/odrive-config-AB.json`, axis 0): 8.27/330 N·m/A, 20 A, 0.0378 Ω, 23.3 µH, 7 pole pairs, 24 V (its bus overvoltage trip is 25.7 V), 1000 rad/s, 58 turn/s, `pos_gain` 47 /s, `vel_gain` 0.09 N·m/(turn/s), `vel_integrator_gain` 0.2 N·m/turn. HP4 gears its motors 255:20 to 75.5 mm spools (`firmware/RepRapFirmware/Duet3/config.g`, `M666 L20 H255 R75.5`); at the scenes' 30 mm spools 5.066:1 gives the same line force (84 N at 20 A) and line speed (2.2 m/s at the velocity limit).
  - Tracking setting (`opt::SERVO_SPEEDUP`, the app's *Servo Tracking* slider, `closedLoopServoSpeedup` in `createHeadlessWorld`, `--servo-speedup` in the benchmarks): a speedup s ≥ 1 multiplies the gains and bandwidth by s (the integrator gain by s², keeping its zero at the same fraction of the velocity loop's bandwidth) and the current, voltage and velocity limits by s. Every flaw shrinks as s grows, and the tracking error of a fast move falls as 1/s (0.72, 0.075, 0.0075, 0.00075 rad RMS at 1, 10, 100, 1000). +∞ is perfect tracking, the app's default. Every collection world runs the ODrive as configured (s = 1, `COLLECTION_SERVO_SPEEDUP` in `servo-tracking.js`): Autocal's headless simulator, the native collector's world (now closed loop) and browser collections through `collect_sweep_data.mjs`. `--servo-speedup` (autocal.py, collect_sweep_data.mjs) and `servo_speedup` (research runtime `configure_session`, `start_autocal` collection) select another servo. Manifests and traces record it (`service_settings`), and the replays apply it.
  - Results (2026-12-24, HP4 logo in closed loop, RRF, wasm): perfect tracking scores 98.93 (tracking RMS 18 µm); the ODrive servo 78.56 (tracking RMS 4.1 mm, mean lag 3.7 mm: its position loop runs about 1/47 s behind the commands); the earlier built-in servo, without `servo:*`, 97.89 (0.39 mm). `G1 Z400` at 270 and 300 mm/s on HP4 and HP5r lands within 0.021 mm with all three. The ODrive lags the 40 rad/s top spool by up to 0.93 rad and ends the commands 1.3–1.5 mm low. The homing tests pass with all three. The seven autocal benchmarks all validate on the ODrive, within 0.2 mm of the earlier servo (hp3 0.69 mm, hp4 0.86, hp5 0.34, hp5r 0.78, slideprinter 0.30). With perfect tracking, `hangprinter_3` and `hangprinter_3_hyst_stickslip` exhaust the measurement budget without a validated joint fit, and hp5 (1.80 mm) and slideprinter (0.98 mm) come out worse; why is not yet known.
  - `servo_drive.rs`: the lag of a moving target is ω/`pos_gain` whatever the load; the velocity limit caps the speed; the torque is current-limited and falls to zero at the no-load speed where the bus runs out; the current loop lags a torque step by its bandwidth; faster servos track better, a perfect one exactly, and reports the torque it takes.

| Passive loss (all modes) | Formula | Attribute and fallback |
| --- | --- | --- |
| Windage | `−c_w · ω|ω|` | `windageCoeff`, fallback `1e-3 · dampingCoeff` |
| Coulomb friction | `−τ_c · s(ω)` | `coulombFriction`, fallback `0.002 · τ_h` |
| Stiction (Stribeck) | `−τ_s · exp(−|ω|/ω_s) · s(ω)` | `stictionTorque`, fallback `0.003 · τ_h`; `stictionSpeed` ω_s, fallback 1 rad/s |
| Cogging | `−τ_cog · sin(f · θ)` | `coggingTorque`, fallback `0.01 · τ_h`; `coggingFreq` f, fallback `numPolePairs` (fallback 50) |

Here `s(ω) = ω/(|ω| + 1e-3)`, used in torque mode only; position modes hold a rotor at rest with static friction instead (below). The 50 periods per turn are a machine setting (`numPolePairs`), not a constant. The sources give no physical calibration for the 0.2%, 0.3% and 1% fallbacks.

*Discretisation.*
- Slot names refer to the entity record in [`layout.rs`](src/wasm/cable_solver/src/layout.rs).
- In torque mode, the cable solve holds the spool fixed, and the motor step afterwards is explicit in the drive, losses and cogging. The line's spring and damper on the spool (`CABLE_LOAD_STIFFNESS` and `CABLE_LOAD_DAMPING`) enter its implicit denominator.
- In position modes, the step runs before the solve and is linearly implicit. Two terms enter the effective inertia shared with the solve (`MOTOR_STIFFNESS` and `MOTOR_STIFFNESS_DT2`), so steady torque balance is exact:
  - the drive's restoring stiffness (`DRIVE_STIFFNESS`);
  - the losses as a damper c (below), which makes them −c·ω at the new speed, both in the step and in the solve. They never drive the rotor.
- Open loop uses the predicted sweep to estimate the mean detent torque. A change in the end angle moves the midpoint half as far. The linearization holds the predicted sinc factor fixed and applies the speed damper at the solved speed, including on reversals.
  - The target (`COMMANDED_ANGLE − DELTA_ANGLE`) is where the field ends the step. During the step it turns at an even rate from the target the last step ended with, so the sweep is the rotor's sweep relative to the field (ω·dt − Δtarget) and the phase starts from the last target. The engine keeps each position motor's last target with the rotor angle it left. It starts from the new target instead in a new world, after torque mode, or when the host has moved the rotor since (a restored checkpoint, a kinematic pose).
  - Before, the field jumped to the new target at the start of each 2 ms step. At 6.4 rev/s (the HP4 4:1 top spool at the configured 300 mm/s) that is 2.5 full steps at once: the rotor fell behind, and `G28; G1 Z400 F18000` missed 641 steps and ended 604 mm low. Raising substeps did not help, because the target was still held per frame. Within a step the rotor now lags the moving target by asin(load/τ_h)/p, as in continuous time.
  - With the command fixed for the step, the field energy is τ_h·(1 − cos(p·Δθ))/p, where p is the pole-pair count. After the cable solve, the engine compares the drive work with the field energy released over the actual sweep (with a turning field, the mean detent torque over the phase swept against it, times the rotor's sweep) plus the ½I·Δω² lost by end-speed integration. An overspend triggers a retry with a conservative restoring slope τ_h·p/2 through the initial field torque. This bounds the mean torque change over either direction of travel because the instantaneous slope magnitude is at most τ_h·p.
  - Reapplying current can still accelerate the rotor and lift the mover. An isolated HP3 rotor starting 0.04 rad from target previously gained 26.1 mJ in one 2 ms step with a fixed field. The regression checks that kinetic plus field energy stays nonincreasing without a cable or cogging.
  - *Windings (M1, speed-dependent torque).* A two-phase hybrid stepper on a chopper driver. k_t = τ_h/(√2·I_rms), where I_rms is `driveCurrent` (A RMS, the driver's setting at which the motor makes `holdingTorque`); k_t is also the back-EMF constant. Each phase obeys L·di/dt = v − R·i − e with e = k_t·ω·(−sin pθ, cos pθ). The driver wants the current √2·I_rms·(cos pθ_c, sin pθ_c) of the field angle θ_c, and applies the voltage that reaches it in a substep, clamped to ±`supplyVoltage` per phase (a deadbeat chopper with full-bridge fast decay). Substeps resolve 0.2 rad of electrical angle and a quarter of L/R; each solves the winding exactly for its constant voltage. While the supply suffices, the current follows the command and the back-EMF does nothing, so the torque is the detent law above without `dampingCoeff`. At speed the inductance and back-EMF use up the supply: the current falls short of the command and lags it, so the pull-out torque falls, and the back-EMF drives a current that brakes a slipping rotor. The engine keeps each motor's phase currents with its last target, and starts from the commanded current where it starts the field from the new target.
  - *Iron losses (M1).* Eddy and hysteresis currents in the laminations, as the standard core-loss resistance R_c (`coreLossResistance`, Ω) across each winding's induced voltage v_ind = L·di_m/dt + e. The chopper senses i = i_m + v_ind/R_c; the magnetizing current i_m makes the torque and the back-EMF. Then L·di_m/dt = α·(v − R·i_m) − e and i = β·v + α·i_m, with α = R_c/(R + R_c) and β = 1/(R + R_c); each substep is solved exactly and the deadbeat voltage brings the sensed current to the command. At rest nothing changes. Turning, the losses take k_t²·ω²/R_c from the field alone (the field iron loss) and more from the current's own alternating flux (the stator-winding iron loss). Below the corner speed the chopper holds the sensed current, so the drag k_t²·ω/R_c comes off the pull-out torque. Above it the supply also feeds the core-loss current, so less of it does. Without `coreLossResistance` there are none.
  - The step linearizes the windings like the detent: the predicted path gives the mean torque, and −∂(mean)/∂(end angle), with each substep's angle moving in proportion to its time, gives the stiffness. After the solve the currents are integrated over the actual path. That mean is compared with the linearized drive (the energy check), the currents' largest amplitude times k_t bounds the electromagnetic torque (the saturation check), and the currents the step ends with are kept as motor state (`ent::WINDING_CURRENT`, so checkpoints resume them). The conservative retry uses the torque the currents make at the step's start, with slope k_t·|i|_max·p/2. Since 2026-12-24 the stiffness also carries the braking part of the mean torque's derivative by speed (stretching the path speeds the rotor up), propagated through the substeps: the back-EMF's above the corner and the iron losses' drag. Without it the iron losses raised the energy check's conservative retries on the HP4 logo from about 30% to 38% of steps.
  - The scenes' 1.0 N·m stand-in stepper takes its windings from the SOYO SY57STH56-2804A ([datasheet](https://www.pololu.com/file/0J674/SY57STH56-2804A.pdf), Pololu #1474): 1.26 N·m at 2.8 A, 0.9 Ω and 2.5 mH per phase, set to 2.222 A RMS for the scenes' 1.0 N·m, on a 24 V driver (the supply of the HP4 build guide's Duet 3).
  - Its iron losses come from a measurement on a motor of the same class: Y. Sato (Oriental Motor), ["Lower-Loss Technology for a Stepping Motor"](https://ik.imagekit.io/agmamedia/issues/0409/sato.pdf), Power Transmission Engineering, April 2009. A conventional 60 mm × 60 mm, 1.2 N·m, 50-pole-pair hybrid stepper turned from outside had a field iron loss of 7.84·10⁻⁴·N^1.44 W (N in r/min). Scaled to the SY57STH56's iron volume (56.4² × 56 against 60² × 60 mm³, 0.82) and matched at 600 r/min, Sato's lowest measured point, R_c = 62 Ω. A constant R_c grows the loss as N² against the measured N^1.44: within −24% and +33% of it from 360 to 1000 r/min. It also predicts 53 W of stator-winding iron loss at 1000 r/min and 2.8 A, against roughly 70 W that Sato measured at about rated current. Not fitted to any torque curve.
  - Its model pull-out torque with the rotor turning evenly is 0.99 N·m at low speed, then 0.95, 0.92, 0.89, 0.81, 0.73, 0.65, 0.58 and 0.48 N·m at 4, 6.37, 8, 10, 12, 14, 16 and 20 rev/s (0.99 to 7 rev/s, then 0.97, 0.89, 0.79, 0.64 and 0.53 N·m at 8, 10, 12, 16 and 20 rev/s without iron losses). On its own 5·10⁻⁵ kg·m² rotor, free to oscillate as on a dynamometer, it carries 0.95, 0.92, 0.83, 0.69, 0.47, 0.38 and 0.32 N·m at 6.37, 8, 10, 12, 14, 16 and 20 rev/s.
  - Against theory: far above its corner, the pull-out torque lies between the classical sine-voltage value k_t·V/|Z| − k_t²·R·ω/|Z|² at V and at 4V/π (the square wave's fundamental). With an unlimited supply it stays at τ_h.
  - Against the datasheet ([A26](#a26)): its curve (30 V AC, so about 41 V, 2.8 A, half step, driver not named) is flat at 0.72 N·m to about 5 rev/s and falls to 0.54, 0.385 and 0.08 N·m at 10, 12.75 and 16.75 rev/s: it keeps 75%, 53% and 11% of its low-speed torque. `stepper_speed.rs::print_dynamometer_curves` runs the same motor at those conditions on a rotor free to oscillate (1·10⁻⁴ kg·m², rotor and dynamometer), loaded until it slips:
    - The engine's deadbeat chopper matches a switching fast-decay chopper resolved to 0.25 µs within 1%. RRF's default TMC5160 spreadCycle (the Duet 3 MB6HC's drivers: off time 10 µs, blanking 2 µs) makes 1–6% less up to 12.75 rev/s and 10% less at 16.75 rev/s.
    - With a sine-table half step (2.8 A peak) and the iron losses, the model keeps 91%, 86%, 81% and 73% of its low-speed torque at 7, 10, 12.75 and 16.75 rev/s; the datasheet keeps 93%, 75%, 53% and 11%. Without iron losses the model keeps 99%, 96%, 94% and 85%. The iron losses close between a third and a half of the gap at 10 to 12.75 rev/s; spreadCycle another few percent.
    - No loss of the motor explains the rest. Turning the remaining 0.25 N·m at 12.75 rev/s and 0.54 N·m at 16.75 rev/s into heat would take 20 W and 57 W more, up to four times the 14 W copper loss that heats the motor by its rated 80 K. A slow- or mixed-decay chopper (fixed 10 µs off time) does collapse the same motor at mid speed, erratically (0 to 0.7 N·m between 4.75 and 16.75 rev/s); so does the model on 15 to 24 V instead of 41 V. The datasheet's own driver is not named, so this is not settled.
    - The low-speed plateau, 0.72 N·m against the holding torque of 1.26 N·m, fits a driver that shares 2.8 A peak between the phases at the half steps (model 0.88 N·m) better than one with 2.8 A in each energized phase (1.06 N·m).
    - A non-sinusoidal torque–angle curve and magnetic saturation remain left out.
  - Dynamic stability: the steady pull-out torque is necessary, not sufficient. Speeding up at 30 rad/s² with 0.01 N·m of load, the scene motor (without iron losses) keeps its steps to 160 rad/s (25.5 rev/s, pull-out 0.43 N·m) but slips at 200 rad/s (31.8 rev/s, pull-out 0.35 N·m), at 2, 0.5 and 0.125 ms steps alike. Under load the free rotor oscillates about the turning field and loses synchronism with torque to spare, as voltage-limited steppers do at mid band: at 12 rev/s the scene motor lifting through a 20 m line keeps its steps with 0.3 N·m and slips with 0.5 N·m, against a steady pull-out torque of 0.72 N·m, at 2 ms and 20 µs steps alike (`mid_band_instability_slips_a_loaded_motor_below_its_steady_pull_out`). This is not tested against hardware ([A26](#a26)).
  - Before, `dampingCoeff` (0.011 N·m·s/rad in the scenes) took 0.44 N·m at 40 rad/s. With the frame-held target, that made `G1 Z400 F18000` slip on the HP4/HP5r 4:1 top spool. With windings, the top motor needs at most 0.144 N·m (HP4) and 0.167 N·m (HP5r) at 40.3 rad/s in that move, against a pull-out torque of 0.99 N·m. The move lands within 0.02 mm on HP4 and HP5r, through RRF and Klipper, at 270 and 300 mm/s. The firmware caps feed rate at its configured 300 mm/s. With iron losses (2026-12-24) the pull-out torque at 40.3 rad/s is 0.92 N·m with the rotor turning evenly and 0.95 N·m on the free rotor, and the eight moves still land within 0.021 mm with no missed steps.
- Cogging has no tangent. The rotor's step takes its mean over the angle the rotor will sweep, given its torques and last step's cable torque (a fixed point). The mean is exact for any sweep (the midpoint's sine times sinc). The fixed point iterates up to 8 times, then bisects between the torques ± τ_cog, which bracket it; any root loses energy. Eight unconverged iterations let a 1e-6 kg·m² rotor at 1 rad/s on 0.1 N·m, 50-period cogging gain 5.68 mJ in one step at 2 ms. A rotor held by the cable thus feels cogging at its angle. A free rotor's cogging work is its potential's change. As θ advances by the end speed, such a step loses ½I·Δω² and never gains energy: 60% in 2 s at 30 rad/s, p = 3 and 2 ms, and 13% at four substeps.
- Friction law. c is the secant of the loss law at the end speed, given last step's cable torque (`CABLE_LOAD_TORQUE`):
  - windage enters as the damper c_w·|ω₀| at the start speed, so alone it is integrated exactly;
  - Coulomb and Stribeck are taken at the end speed, which Newton finds from the free speed (the law is convex).
- Stiction. If the free end speed is within mobility × breakaway (τ_c + τ_s) of zero, c = breakaway/1e-9 rad/s: the rotor is held, creeping below 1e-9 rad/s at breakaway. Above breakaway it slides with Coulomb plus Stribeck at the speed it reaches. A rotor starting from rest feels no windage and no more friction than that. If an open-loop rotor was predicted to stick but the solved cable load requires more than the breakaway torque, the engine retries with the measured load in the friction estimate.
- Closed loop: the current limit applies to the drive torque at the end of the step, given the losses, cogging and the cable torque. The step predicts the cable torque from the last step's. If the drive the solve ends with exceeds τ_h, the step re-runs from its start with that motor saturated at the drive's sign. A saturated drive is the limit with no stiffness. The integrator advances only while the drive is not saturated.
  - The motors are coupled through the cables: one that saturates yields and loads the others. After every solve the engine checks the remaining position motors and retries with the newly limited drives saturated. A motor stays saturated for the rest of that step. Each position motor can trigger one saturation retry. An open-loop motor can also trigger one retry for breakaway and one for excess drive work. The closed-loop readback remains within τ_h.
  - Each re-run restores the entity and path buffers in place, since the host views them. In scenes with position motors, each step saves entities and cables in reusable buffers. Historical measurements for closed-loop retries were: HP4 `draw_squares_bigger` closed loop took 5.44 → 5.59 s wall (native, no PGO), and its score is unchanged. The active set left it unchanged too: score 95.180, 5.41 → 5.24 s wall (native, PGO), within noise.
  - Without the re-run, a 0.00465 rad target step with a 2.78 mm anchor move ended a step at 0.0563 N·m against a 0.05 N·m limit. With one re-run and no re-test, two light servos in series on one line (`motor_load.rs`) ended a step with one at 1.15 τ_h after the other saturated.
- Position-mode saturation removes the field or servo stiffness and retains passive losses and any open-loop speed damping. The open-loop check bounds the electromagnetic detent torque after all cables have acted. Its speed damper is separate. A18 tracks maintainer review of this law.
- `CABLE_LOAD_TORQUE` is the cable torque on the spool about its axis (tension × torque per unit tension). It has one sign for rolling and hybrid ends.
- Tests:
  - `native_engine.rs`: open-loop lag and holding against friction and cogging; no creep or chatter at rest; the current limit at 1 and 4 substeps; stiction hold, slide and start; cogging energy, including a light rotor on fine, strong cogging; exact windage; unchanged torque mode; readback.
  - `stepper_speed.rs`: the scene motor's pull-out torque is its holding torque at low speed, falls monotonically with speed, lies within the sine- and square-voltage bounds far above its corner and does not fall with an unlimited supply; back-EMF brakes a rotor slipping past a held field; lifting 0.8 N·m, the scene motor keeps its steps when the field speeds up at 30 rad/s² to 55 rad/s, where its pull-out torque is 0.93 N·m, and slips on the way to 100 rad/s, where it is 0.64 N·m, while an ideal current source keeps its steps. Iron losses: the scenes' core-loss resistance reproduces Sato's measured field iron loss at 600 r/min and stays within −24%/+33% of it from 360 to 1000 r/min; they leave the holding torque unchanged, take k_t²·ω/R_c off the pull-out torque below the corner and less above it. The deadbeat chopper matches a switching fast-decay chopper within 1% and stays within 5% above TMC5160 spreadCycle at 4 and 8 rev/s. Mid band: at 12 rev/s the scene motor keeps its steps lifting 0.3 N·m and slips lifting 0.5 N·m, below its steady pull-out of 0.72 N·m, at 2 ms and 20 µs. Ignored tests print the pull-out curves against the datasheet, steady and on a dynamometer, for the chopper types.
  - `motor_load.rs`: an open-loop motor that follows a target turning 2.5 full steps per 2 ms step, lifting or lowering, without slipping; the cable torque sign on both end kinds; a yielding servo holding or paying out a hanging mass at its friction's terminal speed; a servo's drive within its limit while the load steps, with the host's buffers in place; two servos in series on one line within their limits when one's saturation loads the other.

*Readback.*
- Every step, the engine writes the drive torque to `DRIVE_TORQUE`, which JS exposes as `StepperMotorComponent.driveTorque`.
- In position modes this is the realized torque. It is the drive's law at the angle the rotor ends the step at, after the solve, using the saturated drive on a limited step. A closed-loop readback stays within τ_h.
- This is what a driver's current sense reports. It excludes friction, windage and cogging, which the line tension does include (M8).
- In torque mode at rest, the readback equals `targetTorque`.
- No bridge answers `M569.8` from `driveTorque` yet (X3 is partial).

**M1/M2 Stepper and servo.**
- The hardware does this itself, and firmware drives it.
- Autocal has `slip_recovery.mjs`.
- Tests: `open_loop_torque_balance`, `hp4_open_loop_substeps`.
- Proposed [EX3](#ex3).

**M3 Torque-mode electromechanics.**
- RRF `M569.4` sets ODrive torque mode from the requested force.
- Klipper's `M569.4` in `hangprinter_m569.py` computes the commanded torque and stores placeholder state. On hardware it drives nothing yet.
- `G28` homes in torque mode in both firmwares (`hangprinter_homing.h`): it estimates each rotor's drag in flight and drops it afterwards. `tests/python/test_homing.py` runs it in the simulator from slack lines with bed contact, at 16 substeps. The search counts spool buildup exactly (`mm = a t + b t^2` from the origin, solved for the start's turns; `tests/python/test_homing_core.py`). On the layered presets about 1-2 mm remains, because the simulated radius grows in steps and the firmware models a smooth spiral. No hardware run yet.
- Autocal treats the commanded-to-realised scale as VarPro `alpha_split`.

**M4 Motor friction.**
- Evidence (R): COPacabana winch and gearbox Coulomb friction is 56–119 N per axis.
- Injection: `--friction-scale` (×4 in the stick-slip CI) and `--stiction-speed`. Approved as robustness stress-test inputs only, not physically identified Hangprinter parameters (2026-12-09, [A4](#a4)).
- Autocal: the collection force is a multiple of the tuned breakaway force (`equal_strain.py`). A1 removed VarPro `dir_fric` and `--adapt-friction-force-floor`.
- Position mode: `position_mode_bound.rs` checks the error against the torque-balance bound, checks that no run inside it slips or saturates, and pins the two saturation outcomes ([EX7](#ex7)).
- Provisionally approved [EX7](#ex7).

**M5 Windage.** The simulator default in every mode. Only the torque-mode test in `native_engine.rs` checks it, and there is no evidence for it. ⚠ [A10](#a10).

**M6 Cogging.**
- Evidence (S): the simulator's own 50-pole sinusoid explains 98–99% of held-out HP3 sensor-force-error variance. HP5r collection fails at 2× cogging. That evidence is about the simulator, not about hardware.
- Injection: `--cogging-scale`, `--cogging-freq`. Approved as robustness stress-test inputs only, not physically identified Hangprinter parameters (2026-12-09, [A4](#a4)).
- Firmware: only RRF's ODrive anticogging passthrough (`MSG_START_ANTICOGGING`).
- Autocal: VarPro `ripple` ([gates](#varpro-selection-gates)).
- Tests: `native_engine.rs`, `position_mode_bound.rs`, `open_loop_torque_balance`, `machineScenePipeline.test.js`, `test_imperfect_machine.py`, `test_compliance.py`.
- Provisionally approved [EX7](#ex7).

**M7 Rotor inertia and mounted motors.** Simulator only (`mounted_rotor_dynamics`, `slideprinter_mounted_motors`). Left out under [EX4](#ex4).

**M8 Force realisation.**
- This row is about the *actuator*: the line tension the motor actually produces for a commanded torque. Sensing the force is X3.
- Evidence (S): the compliance probe's realised tension differs from the commanded one by up to ±4% ([autocal-stretch.md](research/topics/autocal-stretch.md)). In the simulator it emerges from M3–M6 and B1. No hardware measurement.
- Autocal: VarPro `alpha_split`. A1 removed the shared `--fit-sensor-force-offset`.
- Firmware has nothing beyond `C`. Provisionally approved [EX8](#ex8).

### Sensing

**X1 Encoder.**
- The simulator unwraps exactly (`native_engine.rs`). Autocal fits from raw motor angles.
- Klipper's `M569.3` is an encoder-read placeholder; in simulation the bridge answers it.
- The angle origin is chosen by homing (G5, G6) and, for spool fits, `--theta0-mode`.

**X2 Encoder noise and quantisation.**
- The simulator has neither.
- Autocal:
  - measures noise (`encoder_noise.mjs`, MAD; tested in `encoder_noise.test.mjs`);
  - has a synthetic noisy-point fit test (`test_point_fit_keeps_points_with_ordinary_encoder_noise`);
  - tests seeded corruption of lengths.
- No end-to-end simulation includes realistic noise (P6). ⚠ [A6](#a6).

**X3 Force readback.**
- RRF `M569.8` estimates nominal direction force from measured current using `M666 C`, configured radius and gearing. The estimate does not observe a distal strand.
- Klipper has no force readback.
- Evidence (R): COPacabana measures force at the winch output carriage pulley. The repository converts its logged reading to proximal line tension as `F_line = √2 × f_logged` ([report](research/output/session-copacabana-planea/report.md)). That is a sensor-mounting fact, not an actuator effect (M8).
- The simulator emits modeled drive torque and strand tensions for research. The collector saves drum readings in a separate diagnostic artifact. Both legacy and new Autocal fits use commands and encoder history. RRF M569.8 is a current-derived estimate with transmission assumptions. Future research readback remains open. [Force contract](physics/force_observation.md) · [A3](#a3)

**X4 Motor-step quantisation.**
- Flex, RRF and Klipper convert line position to integer motor steps (`CartesianToMotorSteps` in `flex.cpp`). Fwd uses that rounded Flex function to predict steps (`motorstepstocartesiantest.cpp`).
- The simulator's open-loop motors follow steps, but its encoder is continuous.
- Consistent; no gap.

## Asymmetries (ossification findings)

Ordered by impact. *Owner* is the level expected to move first; the other levels follow the rule in [Maintenance rules](#maintenance-rules).

| # | Finding | Owner | Close when |
| --- | --- | --- | --- |
| <a id="a1"></a>A1 | **Autocal-only nuisance physics. Audited 2026-12-02; maintainer decisions 2026-12-03.** Removed: VarPro `dir_fric`, `rw_creep` and `creep`, `--fit-sensor-force-offset` and `--adapt-friction-force-floor`. Provisionally approved measurement-only nuisances: `ripple` (M6, [EX7](#ex7)) and `alpha_split` (M8, [EX8](#ex8)). Line properties moved to [A12](#a12): `hyst` and the opt-in transient estimator ([REPORT](research/output/session-2026-12-02-a1-nuisance-audit/REPORT.md)). | Autocal | EX7 gets its torque-mode force-error comparison (its position-mode bound is measured) and EX8 its probe-bias bound, then final approval. |
| <a id="a2"></a>A2 | **B1 held contact and worn geometry.** Matched-load force transfer is verified on a native rig and on moving lower routes in archived HP5r. Fixed-EA refits using simulator strand loads give +0.104 mm worn and +0.553 mm clean top-Z error. The last live worn trial gave −2.334 mm. Contact loss belongs at the guide boundary using the force station from [A3](#a3), with material payout from [A14](#a14). | Flex and Autocal | Validate the held-contact correction with independently available force inputs, then recover worn top Z within 1.15 mm on new data with clean calibration intact. [B1 package](physics/work_packages/B1.md) |
| <a id="a3"></a>A3 | **M8/X3 force basis and command state.** Calibration winding uses G-code setpoints, encoder history and inferred held-line pulls. The hardware observation allowlist excludes every force instrument from ordinary Autocal. The historical simulator-tension measurements and typed replay checks remain available for research. Current-derived RRF readback uses nominal transmission assumptions. Per-strand winding and force realization uncertainty remain unresolved. | Autocal and simulator bridge | Use research instruments to bound the command proxy and the effect of unequal strands. Validate required observation channels independently before proposing any change. [M8/X3 package](physics/work_packages/M8-X3.md) · [Boundary tests](autocal/tests/test_observation_boundary.py) |
| <a id="a4"></a>A4 | **Injection-only impairments.** The HP5r hysteresis and bearing friction exist only through `imperfect_machine.py`. Only `hp4_worn_bearings` authors bearing friction in a catalog scene. Affects L6, L7 and B1. Maintainer decision 2026-12-09: the injected motor friction and cogging magnitudes (M4/M6) are approved as robustness stress-test inputs only. They are not physically identified Hangprinter parameters, and [EX7](#ex7) stays provisional. | Evidence | Evidence-based values in catalog scenes, or an approved "robustness stress test only" exception. |
| <a id="a5"></a>A5 | **Drum buildup and storage cannot yet run together in firmware.** Buildup, radial flattening and strained storage are independent effects. Simulator layering can run with both storage effects. | Flex, Forward, RRF, Klipper and Autocal | Verify a combined model across drum occupancy and winding loads before removing the restriction. [Default decision](physics/work_packages/S5-S6.md#maintainer-decision--2026-12-14) |
| <a id="a6"></a>A6 | **Encoder validation envelope.** Recorded-sweep perturbations and independent Forward tests exist. The older Forward and Klipper comparison runners inject a 1:1 angular scale under mm labels on geared, reeved machines. The native full-autocal encoder noise envelope remains open. | Forward and Klipper comparison runners · [M8/X3 package](physics/work_packages/M8-X3.md) · [#162](https://github.com/tobbelobb/hp-sim5/issues/162) | Reuse the per-axis motor conversion or retire the duplicated runners in favour of equivalent independent tests. Recover the requested 5 mm range perturbation on axes with unequal reeving and known gearing. Sim retains the separate P6 noise envelope, including resolution and step quantisation. |
| <a id="a7"></a>A7 | **Closed 2026-12-14.** The simulator uses elastic rope storage. Bare firmware keeps conservative startup values. Normal configurations apply supported compensation when the rope properties are known. | Sim, firmware, transforms and Autocal | [Default decision and compatibility rules](physics/work_packages/S5-S6.md#maintainer-decision--2026-12-14). The combined model remains open in [A5](#a5). |
| <a id="a8"></a>A8 | **Rotation and slack strands.** E2 and G7 are simulator-only. The quantified case predates `8aa519dc`. Autocal mitigates through force planning but its model assumes equal sharing. | Sim · [Omissions package](physics/work_packages/omissions.md) | A current-scene run bounds both slack incidence and the anchor error, or the transforms model per-strand tension. |
| <a id="a9"></a>A9 | **L1/L2/L3 identification is conditional on force and geometry.** Current joint fit can be full rank with the assumed force chain, while pose-dependent force realisation gives indistinguishable results at different loaded lengths. A shared fitted axis C also leaves per-axis differences unresolved. The existing L1/L3/S4 numerical separation stands on its fixtures. | Autocal and Evidence (P2) | Test the shared-C approximation against rope-only and per-axis baselines on held-out sweeps. Preserve per-axis configuration and label effective estimates as such. Independent hardware attribution is deferred. [Shared-C pilot](research/output/session-2026-12-08-physics-semantic-integrity-audit/report.md#shared-compliance-pilot) |
| <a id="a10"></a>A10 | **Guide capstan μ (B2) and windage (M5) remain simulator-only.** | Sim · [Omissions package](physics/work_packages/omissions.md) | Bound the omitted effect, implement a validated model where needed, or retire the mechanism. |
| <a id="a12"></a>A12 | **L6/L7 remain research and robustness mechanisms.** The simulator broadcasts the largest path hysteresis setting and feeds total geometric excess, including L3, to material memory. Autocal `hyst` and the transient estimator are diagnostics. Bearing-only trials can mimic relaxation. The automatic creep term was removed. Zero recovery in the simulator tests retained strain. | Sim · [L6/L7 package](physics/work_packages/L6-L7.md) · [#163](https://github.com/tobbelobb/hp-sim5/issues/163) | First restore per-path settings and use local rope strain independently of structural deflection. Verify path order and support compliance independently in the simulator. Hardware identification of recovery and long-term drift is deferred. |
| <a id="a11"></a>A11 | **Firmware spring length `U·d + Y` omits effector-side reeving** (85.5 mm per path on HP5r, 2% stretch error). | Flex · [L1/L3/S3/S4 package](physics/work_packages/L1-L3-S3-S4.md) | A T0 spring-length contract test against the simulator's path length, and an HP5r replay where stretch per realised tension matches within 0.5%. |
| <a id="a13"></a>A13 | **G5/G6 home-reference handoff.** The source investigation distinguishes legacy HP3 measurement extension, per-point correction, X1 epoch, fitted range intercept and S6. Loaded-home VarPro linearisation omits the home-rope term and probe pose reconstruction uses a geometric proxy. | Autocal · [S5/S6](physics/work_packages/S5-S6.md) · [#160](https://github.com/tobbelobb/hp-sim5/issues/160) | On the shared material replay ([A14](#a14), closed), carry one home reference through fit, probe and VarPro. Test matched home/current load with different EA, independent intercept and encoder rebase, and once-only measurement extension. Future home-load, slack and print-datum evidence informs EX6. |
| <a id="a14"></a>A14 | **Closed 2026-12-09: one Autocal material-payout boundary.** `replay_spool_material` takes motion, winding force and station, start state and candidate EA explicitly. It returns material with the payout of unknown history. Sweep fit, VarPro and every compliance estimator use it; estimators select probe coordinates from one `ProbeMaterial` and replay material at their own fitted EA; a non-converged EA is never exported or used. Probe levels and settle samples replay the same encoder history. For a given fit, they use its frozen winding geometry and match the sweep correction at the same trace place and candidate rope stiffness. Older untraced probes replay their whole cycle once from an unknown start, all axes and settle samples, with the sensor force standing in for unrecorded held tension. Unknown payout is converted 1:1 and reported. The fallback errs by at most `(1 - rho_min)/2` per mm of encoder travel. [Regression tests](autocal/tests/test_material_payout.py) (reversals, level pairs, candidate EA, transients across winding densities) · [Simulated accuracy study](research/output/session-2026-12-09-a14-traced-probe-accuracy/report.md): parity exact, bound holds on every axis, and the arms are unresolvable below a 0.0025 mm truth floor. | Autocal | Closed. Reopen if a payout consumer bypasses `replay_spool_material`, or if a traced collection disagrees with the sweep replay. [S5/S6 package](physics/work_packages/S5-S6.md) |
| <a id="a15"></a>A15 | **S5 continuity across external motion.** RRF torque-mode shaft motion bypasses DDA tracking. Same-angle collector joins can also miss interior winding. | RRF and Autocal | Preserve an observed transition or mark uncertainty after mode/session gaps. A matched-endpoint case must preserve visible uncertainty across rebases and allow normal operation and calibration without storage initialization. [S5/S6 package](physics/work_packages/S5-S6.md) |
| <a id="a16"></a>A16 | **Independent span, radius and strain limits.** Rigid-axial material can flatten radially and act in series with compliant supports. Transform and configuration gates still couple these effects. The scene baker preserves startup load when a derived rest length is supplied by hand. The simulator estimates the initial drum-side load until it has a solved tension. | Sim, scene baker, Flex/Forward, firmware and Autocal · [L1/L3/S3/S4](physics/work_packages/L1-L3-S3-S4.md) · [#178](https://github.com/tobbelobb/hp-sim5/issues/178) | Admit K-only with inextensible rope and structure-only extension across applicable paths. Quantify startup estimate errors on coupled routes. Test ideal U²N conversion on a reduced route alongside the existing direct-line reference. [Completed startup and drum checks](physics/work_packages/L1-L3-S3-S4.md#scene-initialization) |
| <a id="a17"></a>A17 | **Compliance-probe settling lag.** Each probe level averages the encoder over a quiet window. In the A14 pilot (headless HP3, seed 1, stock line), the sensor drum overshot 0.05–0.12 mm within 28 ms of each force step. It then relaxed by about 0.005 mm per 50 ms for about 1 s, inside the quiet threshold. The window mean lagged the final reading by 0.010–0.024 mm, 2–4% of a loading or unloading arc. Simulator drum storage matched the same-instant encoder to 0.0028 mm RMS. Using the last sample moved the settled EA from +1.49% to +1.29% of the scene's per-path EA. In the [12-run grid](research/output/session-2026-12-09-a14-traced-probe-accuracy/report.md), the window-mean error is about 0.024 mm RMS in every cell. The settled EA errs by −0.96% to +1.49%, and seed 1 without prewind is the outlier. The relaxation mechanism is unexplained. HP3 only. | Autocal (collector, probe estimators) and Sim | Identify the relaxation from a full recording of one probe cycle. Bound the lag's EA bias across seeds and machines. Then choose: wait longer, fit the relaxation, or use the end-of-window reading. Attribute the remaining settled-EA bias. [Pilot](research/output/session-2026-12-09-a14-traced-probe-accuracy/pilot.md) |
| <a id="a18"></a>A18 | **Intermediate motor slip fixed. Open-loop holding law awaits maintainer review.** The motor now sees the sum of its cable loads after the solve. In a recorded HP3 stress case with 100× effector mass (step 14910), the shaft turns 0.00694 rad and stays under its 1.0 N·m holding limit. Opposing loads cancel, and a sustained overload still pays out rope. | Sim · [M4/M6 package](physics/work_packages/M4-M6.md#torque-limit-yield) | Confirm the open-loop holding limit on electromagnetic torque with a separate speed damper. |
| <a id="a19"></a>A19 | **Closed for the simulated cable law.** A slack rope carries no spring or damping force. When it tightens, damping acts only on the newly stretched length. A test of tightening and slackening against the exact answer passes, as does the recorded HP4 step 2440. | Sim · [Omissions package](physics/work_packages/omissions.md#damped-slack-rope) | Reopen if a supported case carries tension while the rope is slack. |
| <a id="a20"></a>A20 | **Closed for correction-path dependence.** The solver computes cable directions once per step and moves each shaft and body once, by the sum of its final impulses. Reversing the cable order on three recorded 100× mass HP3 steps changes angles by under 1 nrad and forces by under 1 µN. Keeping cable directions fixed for the step adds at most 4.47 µm of span error at 2 ms, for turns up to 0.034 rad per step. | Sim · [L1/L3/S3/S4 package](physics/work_packages/L1-L3-S3-S4.md#step-path-dependence) | Reopen if splitting the corrections differently changes the result of the same converged step. |
| <a id="a21"></a>A21 | **Torque-mode friction can speed up a shaft.** A 2 ms explicit drag step reversed a free shaft and raised its speed from 0.001 to 0.398 rad/s. An end-speed drag prototype removed the steady-hold oscillation. | Sim · [M4/M6 package](physics/work_packages/M4-M6.md#torque-mode-drag) | Verify that torque-mode drag dissipates energy on a free shaft and agrees with a refined-step reference under load. |
| <a id="a22"></a>A22 | **HP3 stress calibration takes more sweeps and ends with worse anchor estimates.** With the same commands, three pullouts in bootstrap sweeps three and four stopped about 3.76 mm farther along the driven line after #196. Swapping recorded sweeps traced the first missed stop to the bootstrap data. The post-merge fit reached 2.054 mm error at sweep eight and ended at 5.738 mm at sweep 16. A [paired calibration study](research/output/session-2026-12-11-autocal-path-validation/report.md) tested diverse held pairs and checking independent paths. The cause of the different pullout endpoints and the later bias remains open. | Sim and Autocal · [M8/X3 package](physics/work_packages/M8-X3.md#hp3-stress-calibration) | Trace the different pullouts and representative later sweeps at physics-step resolution. Explain the changed measurements and later fit degradation, then verify any correction on HP3 stress, ordinary HP3 and HP5r stress with the existing benchmark conditions. |
| <a id="a23"></a>A23 | **Bed and deposited-bead contact with Coulomb sticking and sliding friction (E4) is simulator-only with illustrative parameters.** Unilateral nozzle/frame–bed contact, lines bending over the bed edge and round printed parts, curing bead compliance and Coulomb sticking and sliding friction are active only when `printContact` is installed and `collisionsEnabled` is not false. Parameters (`hot = 1000 N/m`, `solid = 50000 N/m`, `setTime = 3 s`, `μ = 0.2`, line on edge `0.45`) are illustrative and unvalidated; recorded `tools[].forces` stays diagnostic only and outside Autocal. | Sim · [Omissions package](physics/work_packages/omissions.md) | Decide whether contact remains simulator-only for interactive print preview or requires hardware-validated parameters and a recorded exception. |
| <a id="a24"></a>A24 | **A longer tool changes the effect of tilt and contact on printing.** The rigid offset changes tip travel and contact torque. Home tests leave tracking error and the effect of the unchanged mass distribution open. | Sim · [Tool mechanics](physics/work_packages/tool-mechanics.md) | Verify the lever arm and bound tracking, settling and load sensitivity on held-out moves against declared print tolerances. Test a correction or narrow the claimed range where limits fail. |
| <a id="a25"></a>A25 | **Level bed clearance leaves moving cables and earlier layers unchecked.** The simulator bends a line over the bed edge or a printed part where they meet, but nothing yet reports how close the spans come to the bed and earlier layers. The sag payout bound cannot establish clearance. | Sim · [Print clearance](physics/work_packages/print-clearance.md) | Show positive minimum separation after uncertainty for the stated motions and loads, including radius, tilt, slack, sag and deposited material. Verify the selected lift also meets the A24 accuracy limits. |
| <a id="a26"></a>A26 | **The stepper's torque falls with speed, but above 10 rev/s less than the datasheet's.** The windings model (M1) covers R, L, back-EMF, the supply voltage and iron losses (from Sato's measured field iron loss of a motor of the same class), with an ideal fast-decay chopper; a switching simulation of RRF's default TMC5160 spreadCycle makes 1–6% less torque up to 12.75 rev/s. At the SY57STH56-2804A datasheet's own conditions the model follows its curve to 7 rev/s, then falls more slowly: 86% against 75% of the low-speed torque at 10 rev/s, 81% against 53% at 12.75 rev/s and 73% against 11% at 16.75 rev/s. No loss of the motor explains that much (20 to 57 W at those speeds). A slow- or mixed-decay chopper or a lower supply would, but the datasheet does not name its driver. Mid-band instability under load is in the model and tested, but not checked against hardware. Open-loop torque mode keeps its `maxSpeedRad` droop; closed-loop motors run on HP4's ODrive servo drive (M2). With physics substeps the field turns in the frame's first substep. | Sim · [Omissions package](physics/work_packages/omissions.md) | A measured pull-out curve of the SY57STH56-2804A, or of the motor Hangprinters use, on a TMC5160 at 24 V decides whether the model needs more losses above 10 rev/s. |

## Explicit exceptions

An approved row records which layers may omit a phenomenon and under what bound. Rows marked **proposed** await explicit maintainer approval. Until then the matrix shows them as `⊘?` or links `EX?`.

| # | ID | Missing at | Why, with the bound it relies on | Status |
| --- | --- | --- | --- | --- |
| <a id="ex1"></a>EX1 | L8 Catenary sag | All | The payout error is ΔL ≈ w²L³/(24H²). For a solid 1 mm HMPE line (970 kg/m³, w ≈ 7.5 mN/m) at 2 N it is 0.005 mm over 2 m and 0.04 mm over 4 m. It reaches 0.1 mm at about 5.6 m span at 2 N, or at about 1.2 N on a 4 m span. The exception holds inside that envelope; outside it, model catenary. Use the real braid density when known. | Approved, bound restated |
| <a id="ex2"></a>EX2 | L9 Thermal elongation | All | Operational heating ≤ 9 K with negligible slip (Reichenbach 2026). Ambient drift is not yet bounded; see L9. | **Proposed** |
| <a id="ex3"></a>EX3 | M1, M2 Stepper and servo | Flex, Fwd, Klipper, firmware compensation | The hardware behaves this way; firmware drives it rather than modelling it. RRF's ODrive passthrough is a driver, not a model. | **Proposed** |
| <a id="ex4"></a>EX4 | L5, B3, E3, M7 Dynamics | Flex, Fwd, RRF, Klipper, and autocal's fitting models | They are quasi-static, and motion settles before position matters. It does not cover autocal collection settling or the transient estimator, which are dynamic. Recording the winding during G28 from the commanded force misjudges the stored rope by at most 0.016 mm of line length at the mover on simulated HP4 ([strain storage tuning](research/output/session-2026-12-22-strain-storage-tuning/report.md)). | Approved 2026-12-22. The maintainer's rule: take dynamics into account where DaRUS data or the simulator show that they matter. |
| <a id="ex5"></a>EX5 | S3 K identification | Autocal fitting | Use a machine-specific coefficient when known. Unknown flattening defaults to zero. | Approved 2026-12-14 for this scope. |
| <a id="ex6"></a>EX6 | G6 Residual physical slack | Flex, Fwd, RRF, Klipper | Autocal reports fitted intercepts. The physical slack contribution and whether firmware needs to correct it remain unverified. See [A13](#a13). | **Proposed** |
| <a id="ex7"></a>EX7 | M4 Motor friction and M6 Cogging; VarPro `ripple` | Flex, Fwd, Klipper, firmware compensation | The simulator models both in every mode. Torque-mode collection has recorded realised-force bias. Autocal has no friction term. The VarPro `ripple` block fits a per-sensor-motor sinusoid and exports nothing. In replay it lowered the anchor error in 7 of 11 fits (median −0.09 mm). Position-mode bound, measured 2026-12-11 ([report](research/output/session-2026-12-11-ex7-position-mode-bound/report.md)): while load, acceleration, back-EMF damper and losses stay below the holding torque, a held drum moves at most the loss torque over the drive's local stiffness (servo τ_h·p; an open-loop detent softens as the load nears τ_h). A moving drum reached 1.93 times that on the one-drum bench; the factor is an envelope for the tested line, load and damping, not a general bound, since cogging can excite line and load resonances. On the catalog 1 N·m motor that is 9–11 µm of line at the drum with catalog losses and 24–31 µm at the approved stress scales, up to 60% load. Without torque to spare, open loop skips 3.77 mm detents, permanently in every slip the engine's counters recorded, and a lifting servo whose load plus breakaway exceeds τ_h stays where it yielded. Complete HP3 and HP4 logo prints needed at most 41% of τ_h at ×10/×5 losses and missed no steps. Paired with lossless prints, stress losses moved the effector by at most 21 µm (HP4) and 50 µm (HP3), with no steady offset. The torque-mode force-error comparison is pending. | **Provisionally approved** 2026-12-03, pending the torque-mode comparison and the submitted envelope |
| <a id="ex8"></a>EX8 | M8 Force realisation, VarPro `alpha_split` | Flex, Fwd, RRF, Klipper | Autocal uses the command-to-realised force ratio as an estimator nuisance during torque-mode collection. In the simulator it can reflect M3–M6 and B1. The split remains an estimator nuisance. Current export guards require separate L1/L3 identification for intrinsic EA. The probe bias it absorbs is up to ±4% (S). In the one replayed selection it cost 0.10 mm. | **Provisionally approved** 2026-12-03 |

## Audit of PRs #143, #144 and #146

These PRs began as CI-speed work on the HP5r stick-slip benchmark. That benchmark injects unmodelled physics on purpose, to test how robust autocal is ([PR146_retrospective.md](PR146_retrospective.md)).

| PR | Change | Level | Map status |
| --- | --- | --- | --- |
| #143 | Compliance-probe phase verification, separate loading and unloading stiffness, bootstrap cadence | Autocal | Measurement capability. The loading/unloading split is a diagnostic, seen so far only on simulated probe data. No model behind it. |
| #144 | Research artifacts and an analysis script | Evidence | No production implementation changes. Feeds B1, L6 and M4. |
| #146 | `compliance_sysid.py`: Zener fit, EA(F) diagnostic | Autocal | L6 ◇, L2 ◇. Keep as diagnostics. |
| #146 | Transient estimator (`--compliance-estimator transient`, opt-in) | Autocal | L6 ◇. Its EA estimate and its diagnostic attribution are separate outputs. Bearing friction alone makes the attribution report a 33.4% apparent transient. Kept opt-in under [A12](#a12). |
| #146 | `--fit-sensor-force-offset` (opt-in, one shared scalar) | Autocal | Stand-in for B1 and M8. Removed in [A1](#a1): 14 sweeps and 1.90 mm against 9 and 1.67–1.86 mm without it. |
| #146 | `--adapt-friction-force-floor` (opt-in) | Autocal | Stand-in for M4 and B1. Removed in [A1](#a1): with the offset, 13 sweeps and 2.68 mm. |
| #146 | Adaptive probe schedule, sweep-end placement (opt-in) | Autocal | Measurement planning, not physics |
| #146 | `PosePhysicalModel` threaded through fit, VarPro, covariance, jackknife and planning | Autocal | The right direction: one model consumed everywhere. Its parameter semantics should become the shared spec with the simulator and firmware. |
| #146 | Datasets in `output/experiments/hp5r-ts-20261201-abl-*` | Evidence (S) | B1, L6 and M4 evidence; keep |

Simulated HP5r autocal time, per the retrospective. These are historical runs, not matched across revisions.

| Revision | Simulated time | Sweeps |
| --- | --- | --- |
| Before #136 | 41.2 min | 5 |
| After #136 | 80.2 min | 14 |
| Settled baseline | 69.0 min | 9 |
| #146 transient estimator | 78.1 min | 12 |
| #146 friction offset | 83.8 min | 14 |
| #146 offset and force floor | 81.0 min | 13 |

No substantial HP5r speed-up has been demonstrated. A matched HP3 run was 3% faster in simulated time.

The HP5r ablation results are single simulation runs at the tested impairment strengths ([REPORT](research/output/session-2026-12-01-timeseries-compliance-sysid/report.md)). `acc` is the worst-anchor error. "Live S" is the exported `M666 S` against the true 18,000 N. "Apparent transient" is the diagnostic attribution from `compliance_sysid.py`, not a fitted parameter.

| Ablation | Sweeps | Stop | `acc` | Top Z | Live S | Apparent transient |
| --- | --- | --- | --- | --- | --- | --- |
| Clean, EA 0.9 | 7 | good-fit | 1.15 mm | −1.15 mm | −2.96% | 0 |
| Motor friction only (×4, stiction 0.25) | 5 | good-fit | 0.79 mm | −0.79 mm | −2.55% | 0 |
| Hysteresis only (h = 0.35, recovery 90 s) | 6 | good-fit | 3.24 mm | −0.49 mm | −2.90% | 27.0% |
| Bearing friction only (0.002 Nm) | 7 | good-fit | 5.84 mm | −5.84 mm | +3.66% | 33.4% |
| Full `hp5r_hyst_stickslip`, transient estimator | 12 | stable-estimate (rms 0.0715 mm blocked good-fit) | 2.18 mm | +2.18 mm | +13.68% | 38.1% |

## Performance

Most per-phenomenon costs are **unmeasured**.

| Item | Cost | Source |
| --- | --- | --- |
| Substeps, which set the accuracy of every stiff phenomenon | HP4 wall time with the pre-#196 solver: 79 s at 1 substep vs 282 s at 4 substeps. Not re-measured with the current solver. | [hp4_substeps.md](tests/benchmark/hp4_substeps.md) |
| Native vs Wasm | 1.25–1.31× physics throughput | [native-performance.md](research/archive/native-performance.md) |
| Compliance probe (L1) | About 150 s simulated per probe. #146 made probes about 50% faster. | `autocal/compliance.py`, retrospective |
| L6, M4 ×4 and B1 together | HP5r autocal went from 41 to 80 simulated minutes, mostly through extra sweeps | Retrospective |
| VarPro forward selection ([gates](#varpro-selection-gates)) | CPU unmeasured. Its effect on sweep count has not been isolated. | — |
| Torque-mode motor terms, bearing friction, hysteresis | Constant work per motor or row per step; unmeasured | `engine.rs` |
| Layering (S2) | Not split out | — |
| Winding history (S5/S6), RRF | `hp_spool_axis_state` 552 B (`64` coils, `float`); `hp_physics_state` 4,432 B (`executedState` / `plannedState`); `DDA` `hp_physics_move_transition` 44 B; `DDARing` plan replay 1.37 µs; forced-merge commit 207 ns (`cap = 64`) | [S5/S6 report](research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md), `test_rrf_spool_history.py` |
| Winding history (S5/S6), Klipper | `hp_spool_axis_state` 4,136 B/axis (`256` coils, `double`); main-thread shaped `winch_flex_prepare_flush` 857 µs/move (`hp4`, `100` moves, ~1.89% of stepgen); lock-free binary search in `itersolve` stepgen | [S5/S6 report](research/output/session-2026-12-07-s5-s6-unified-spool-history/report.md) |

Add a measurement here whenever a benchmark isolates a single phenomenon.

## Maintenance rules

1. When a level adds or changes a phenomenon, fill in the whole row. Every other level gets a mark, and every gap gets an A*n* or EX*n* link.
2. An autocal nuisance (◇) needs a simulator model and an approved exception, or a model at the transform and firmware levels. Documenting a bound or passing CI supplies evidence. Record explicit approval and the agreed bound under EX*n* using the [registry's approval rule](physics/semantic_registry.md#maintainer-approval).
3. Injection in `imperfect_machine.py` is a robustness tool. A phenomenon that appears only there is not "modelled", whatever its ◐ says.
4. Optional is fine when every level documents the same gate (G4 is the example). An in-scope omission or a gate that differs across layers needs an approved exception. Keep it open or proposed until approval is recorded. When a phenomenon is retired, delete its code at every level in the same PR.
