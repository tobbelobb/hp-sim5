# Executable CDPR kinematics references

From the repository root, run `npm run test:kinematics`. It uses the project Python environment, npm dependencies, Rust, C/C++ compilers and the pinned submodules. Add `-- --firmware` to build RRF incrementally and exercise G-code, integer motor counts and reconstruction in both firmwares. The underlying Jest, Cargo and pytest tests are also collected by the existing CI suites.

| Reference | Coordinate and convention | Consumers |
| --- | --- | --- |
| [Swivel routes](swivel_routes.json) (G1/G4) | World XYZ in mm. The unit axis points along the incoming line. The routed length starts at the entry and equals wrap arc plus free span to the attachment. | Simulator USD scene baker (centre, exit, span, wrap), autocal (exit, total, force direction and Cartesian gradient) |
| [COPacabana machine](copacabana_plane_a.json) and [rigid poses](rigid_poses.csv) (G1/G4) | Cables A–H in XML order. Entry coordinates are relative to PlaneA P0, 600 mm above the XML origin. Attachments are platform-local offsets. XYZ translates the mover with fixed orientation. Payout is routed length minus its value at P0, positive away from the pulley. | JS scene baker and Rust PhysicsWorld independently compute lengths. Autocal and Klipper evaluate geometry. Klipper and the development forward solver recover XYZ from the fixed payouts. RRF and Klipper also consume the poses through their motor command paths. |
| [Relative payout stages](relative_payout.csv) (G2/G5/L1/S3/S4) | One direction at a time, in effector mm. Force is total direction force in N. Positive home extension adds payout, current extension subtracts it. Strain and radius loss are fractions. | RRF, Klipper and Flex native scalar primitives |
| [Spool winding history](spool_history.json) (S5/S6) | Signed effector-equivalent drum payout (`enc_mm`) and unstretched material (`rest_mm`) from encoder origin, over a prewound base at optional S6 `M666 Z` / `winch_initial_storage_tension` (default `0 N`, independent of G5 `M666 T`), LIFO coils with `1e-6` coalescing and `closest_rho` cap overflow. | Shared `spool_history.h` (Flex, RRF 64-float, Klipper 256-double), Forward `S5` snapshot CLI, Autocal `SpoolStack` |
| [Motor settings](motor_cases.json) and [round trips](../../python/test_swivel_pulleys.py) (G2/G3/G5/L1/S1–S6) | The same COPacabana poses under fixed direction force. The runner composes reeving, parallel lines, guy length, home preload and drum settings, then converts to steps. | RRF and Klipper exchange motor coordinates and run the unified S5/S6 history-dependent storage model across poses and multi-reversal rounds. |

## Deriving a case

The quarter-turn case has a 20 mm wheel, an 80 mm straight span and a wrap of 10π mm. In the obtuse case the outgoing unit tangent has axial component −3/5 and radial component 4/5. Its wrap angle is acos(−3/5) and the span is 50 mm. The oblique quarter turn uses orthogonal incoming and outgoing directions (2, −1, 2)/3 and (2, 2, −1)/3. The cable A case uses P0 from the DaRUS-4614 COPacabana geometry.

To add a rigid pose, place the attachment at `attachment_mm + xyz_mm` for each cable. Find the exit where the free span is perpendicular to the wheel radius and continues in the direction of wrap. Subtract the corresponding home routed length and record the eight payouts in the CSV. The independent [root-finding reference](../../../flex-compensation-dev/hangprinter-flex-compensation/test_swivel.py) checks every row. The synthetic poses include mixed-sign travel, a sub-step displacement and a return to encoder origin on the measured machine geometry.

A new implementation can read the same JSON and CSV directly. Compare intermediate lengths in mm before testing a recovered pose. The Rust test allows 1e-6 mm for wrap plus span, the single-precision forward solver allows 0.02 mm per Cartesian axis, and the RRF comparison allows 0.52 motor steps for quantization and float arithmetic. The firmware-approximation check maps both ends of that interval back to routed mm, including the changing drum radius when buildup is enabled. These are numerical tolerances for the specified transforms. Physical tracking accuracy is measured separately in the [hardware reference suite](../../../PHYSICS_implementation_map.md#executable-hardware-references).

Production autocal calls `dataset_spool_corrections()`, which replays encoder reads through `spool_trace_corrections()` and `SpoolStack`. Flex, Forward, RRF, and Klipper share the exact same S5/S6 LIFO spool-history contract via `spool_history.h` and `physics_state.h` (verified against `spool_history.json` and `autocal/tests/spool_end_trajectory.mjs`).

## Recorded COPacabana checks

The [PlaneA recording](../reference_data/darus4614_planeA.csv) supplies six target poses and eight logged controller targets per pose. The adapters subtract the recording's P0 on each channel and convert metres to mm. Autocal and Klipper predict payout from XYZ. Flex/Fwd recovers XYZ from the logged payout. With `--firmware`, RRF receives G-code moves to the recorded XYZ and returns integer motor counts. These checks use a 0.2 mm engineering allowance for the logged targets, plus 0.52 step when comparing RRF counts.

The same Rust integration target includes comparisons to measured preload force changes and payload sag. The [CircPath replay](../reference_data/circpath/README.md) supplies a separate slow-CI test with an independent FARO reflector trajectory across eight mass/preload combinations. Each of these checks observes a different part of the machine. A controller target tests a coordinate convention. A reflector residual measures overall physical prediction error and cannot identify which friction or history term caused it.

## Starting points for the next physical models

| Work package | Executable starting point | Observable still needed for cross-layer acceptance |
| --- | --- | --- |
| B1 sheave friction | [Autocal matched reversals and force propagation](../../../autocal/tests/test_sheave_friction.py) | Use the same reeving and approach direction on payout and take-up. Check proximal and distal strand forces and the resulting extension through Flex/Fwd and both firmwares. |
| S5 winding history | [Autocal replay of the simulator's spool trajectory](../../../autocal/tests/test_spool_parity.py) | Feed the same initial tension and winding sequence to the new consumers. Compare material payout on reversal and after unwinding across encoder zero. |
| M4 motor friction | [Motor torque balance](../../../tests/benchmark/open_loop_torque_balance.test.mjs) | Separate torque-mode breakaway from position-mode displacement. EX7 still needs a measured position-mode bound before deciding whether the transforms need compensation. |
| M8/X3 realized torque feedback | [Drive and load tests](../../../src/wasm/cable_solver/tests/motor_load.rs), [Klipper command tests](../../python/klipper/test_hangprinter_m569.py) | The [force vectors](force_observation.json) traverse the simulator, RRF bridge and collector. Compare synchronized physical measurements next. Preserve units, sign, sample time and which side of the sheave was sensed. |
| L6 line hysteresis | [Load, retain and recover test](../../../src/wasm/cable_solver/tests/cable_physics.rs), [autocal compliance tests](../../../autocal/tests/test_compliance.py) | Compare lines at the same final load after different peak loads and recovery times. A measured Hangprinter load–unload trace is still needed to set physical acceptance limits. |

The [implementation map](../../../PHYSICS_implementation_map.md) records current model coverage and the provisional exceptions EX7 and EX8.
