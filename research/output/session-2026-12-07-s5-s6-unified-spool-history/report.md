# Unified spool material history, G5/S6 decoupling, and state lifecycle across kinematics, firmware, and calibration (S5/S6)

- **Investigation ID**: `session-2026-12-07-s5-s6-unified-spool-history`
- **Date**: `2026-12-07`
- **Parent issue**: `#160` (`S5/S6`)
- **Source revision**: `7230933e51a199fe5d6748967ea29a8dde529898` (`RRF` [`65a26db34`](../../../RRF/ReprapFirmware), `klipper` [`b00ab39fd`](../../../klipper), `flex` [`5494c96`](../../../flex-compensation-dev/hangprinter-flex-compensation), `fwd` [`2dbebe0`](../../../forward-transform-dev/hangprinter-forward-transform))
- **Primary evidence**: [validation_summary.json](evidence/validation_summary.json) (generated `2026-12-07T21:38:44Z` on commit `7230933e51a199fe5d6748967ea29a8dde529898` by [run_s5_s6_validation.py](scripts/run_s5_s6_validation.py) and [replay_rrf_in_sim.mjs](scripts/replay_rrf_in_sim.mjs))

## Executive summary

Instantaneous storage compensation evaluates spool winding strain and radial flattening using only the current tension `F_now`, ignoring the LIFO tension history stored on the drum (S5) and initial storage preload `initialStorageTension` / `M666 Z` / `winch_initial_storage_tension` (S6). Furthermore, G5 home-span stretch (`cablePath:initialTension`, `FlexConfig::homeTension`, `M666 T`, `winch_home_tension`) and S6 prewound drum initial storage tension (`cablePath:initialStorageTension`, `FlexConfig::initialStorageTension`, `M666 Z`, `winch_initial_storage_tension`, optional and defaulting to `0 N`) are independent physical quantities. Across multi-reversal paths on HP3, HP4, HP5r, and COPacabana, instantaneous compensation introduces `0.0383` to `2.1968 mm` Cartesian RMS error (`0.0637` to `3.1510 mm` max), rising up to `6.8797 mm` upon re-homing without spool-state reset and `4.2306 mm` on interrupted moves without state rollback, while erroneously conflating `Z = T` when true drum storage tension is `0 N` causes `1.6665 mm` RMS (`2.1597 mm` max) in COPacabana kinematic trajectory evaluation.

To close S5/S6 cleanly and preserve G5/S6 independence across all six layers without breaking speculative solver calls, motion planning lookahead, homing, coordinate rebases (`G92`/`SET_KINEMATIC_POSITION`), or interrupted execution:

1. We separated G5 (`M666 T` / `homeTension` / `winch_home_tension` / `cablePath:initialTension`) from S6 (`M666 Z` / `initialStorageTension` / `winch_initial_storage_tension` / `cablePath:initialStorageTension`, optional and defaulting to `0 N`) across Sim, Flex, Forward, RRF, Klipper, and Autocal. Updating G5 `M666 T` / `winch_home_tension` preserves stored coils and validity; updating S6 `M666 Z` / `winch_initial_storage_tension` preserves existing coils and flags uncertainty after motion without unhoming axes (`M666 Z... D1` / `WINCH_RESET_SPOOL_HISTORY TENSION=...` explicitly resets baseline storage stacks). Unknown storage history (`spoolUncertain`) never blocks torque mode, homing, calibration, or printing.
2. We unified the LIFO coil-stack physics in a shared pure-C99 core ([spool_history.h](../../../RRF/ReprapFirmware/src/Movement/Kinematics/spool_history.h)) parameterized over scalar type (`double` or `float`), stack capacity (`max_coils`), and an extensible per-machine lifecycle container ([physics_state.h](../../../RRF/ReprapFirmware/src/Movement/Kinematics/physics_state.h)).
3. We parameterized each stored coil by incremental geometric arc and storage deficit `(geom_mm, deficit_mm)` rather than naive `(geom_mm, rest_mm)`, reducing pure `float32` numerical cancellation error over `20,000` steps (at unmerged `cap = 4096`) by `~90.5x` (`1.41e-7 mm` vs `1.27e-5 mm` RMS), and adopted minimum-`|Δρ|` (`closest_rho`) coil merging rather than `oldest`/`newest` merging (`0.000521 mm` RMS vs `0.09494 / 0.09142 mm` at capacity `64`).
4. We enforced a 6-operation non-blocking physical-state lifecycle contract (`INIT`, `PREVIEW`, `PLAN`, `COMMIT`, `REBASE`, `UNCERTAIN`) across Flex, Fwd, RRF, Klipper, and Autocal under the invariant that software operations never turn unknown physical history into known history.

Across all evidence tiers kept strictly separate:
- **Analytic & cross-layer parity**: With deliberately distinct `T = 65 N` and `Z = 20 N`, Autocal `SpoolStack` matches native Rust `SpoolEnd` to `1.86e-12 mm` max (`451`-step oscillatory trajectory); exact `Fraction` simulation agrees with unbounded `double` to `4.59e-13 mm` max over `2,000` steps; compiled C99 `float64_rrf` (`max_coils = 64, float`) matches `double4096` within `0.000521 mm` RMS (`0.004708 mm` max) over `20,000` steps (`0.000406 mm` max vs `0.04673 mm` analytical bound on a 256-layer staircase) and passes exact `Fraction` vectors in [spool_history.json](../../../tests/fixtures/kinematics/spool_history.json).
- **Closed-loop simulation (`rrf_simulator` CAN -> `hp-sim-3d` native Rust engine)**: On a matched segmented `G1 H2` COPacabana schedule (`copacabana.usda`), `unified_s5_s6` maintains `0.1229 mm` RMS (`0.1545 mm` max) at `K = 0.015` and `0.1325 mm` RMS (`0.1792 mm` max) at `K = 0.25`, whereas `instantaneous_storage` degrades `5.0x` (`0.1865 -> 0.9311 mm` RMS, `1.5775 mm` max) and `rigid_drum_flex` degrades `7.6x` (`0.4694 -> 3.5774 mm` RMS). On the decoupled `K = 0.25, T = home (90.51..30.83 N), Z = 0 N` scenario, `decoupled_Z0` maintains `0.1399 mm` RMS (`0.1701 mm` max) on matched `G1 H2` and `0.2990 mm` RMS (`0.3820 mm` max) on native `G1`, while erroneously conflating `Z = T` degrades error `12.0x` / `5.9x` to `1.6748 mm` RMS (`2.2958 mm` max) and `1.7758 mm` RMS (`2.3736 mm` max).
- **Realistic Autocal collector evaluation**: Across two full archived HP5r collector datasets (`b1-default-clean-head-9252c6bf`, `b1-cap-clean-seed1-20261205-continued`, both omitting `M666 T` and `M666 Z` so S6 defaults to `0 N`), raw `47.6%`/`50.4%` missing position-mode entries (alongside `52.4%`/`49.6%` commanded `M569.4` forces and `0` independent tension measurements) are resolved by equilibrium + carry with `0` missing winding rows; omitting S5/S6 doubles `truth_consistency_rms` (`0.0222 -> 0.0441 / 0.0444 mm`) and shifts fitted top home offset by `+0.464 mm`.
- **Indirect held-out lab hardware evidence (`DaRUS-5171`)**: Both `double256` and RRF `float64_rrf` reproduce static compensation within `154.8–161.4 ppm` centered RMSE on Dyneema/Vectran ropes (vs `1029–1156 ppm` instantaneous) and cut blind held-out asymmetric `WC180/DP75` cyclic LSV error from `-2057.6 ppm` (`-24.88 mm` drum difference error under the unified observation model) to `-42.8 ppm` (`double256`) and `-41.5 ppm` (`float64_rrf`), while leaving a `-4.80 mm` raw drum-difference residual discussed below.

---

## Limitations of instantaneous storage compensation

### Study a: Multi-machine printing, re-homing, and interruption bounds

Evaluated via compiled CFFI Klipper C helper (`winch_flex`) across a 6-waypoint multi-reversal path (`±450 mm`, `5 mm` sub-steps) from [run_s5_s6_validation.py](scripts/run_s5_s6_validation.py), recorded in `study_a_machines` of [validation_summary.json](evidence/validation_summary.json):

| Machine | Variant | K (`mm²/N`) | Mean `T` (N) | Mean `Z` (N) | Axis RMS (mm) | Axis Max (mm) | Cartesian RMS (mm) | Cartesian Max (mm) | Re-home without reset Max (mm) | Interrupted without reconcile Max (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| HP3 | Shipped | 0.015 | 0.0 | 0.0 | 0.0385 | 0.0653 | 0.0383 | 0.0637 | 0.1175 | 0.0706 |
| HP4 | Shipped | 0.015 | 0.0 | 0.0 | 0.0670 | 0.1240 | 0.0645 | 0.1023 | 0.1880 | 0.1130 |
| HP4 | Stressed (`T=40, Z=15`) | 0.050 | 40.0 | 15.0 | 0.0472 | 0.1810 | 0.0553 | 0.1002 | 0.0701 | 0.0420 |
| HP5r | Shipped | 0.015 | 0.0 | 0.0 | 0.0601 | 0.0910 | 0.0646 | 0.0952 | 0.1513 | 0.0925 |
| HP5r | Stressed (`T=40, Z=15`) | 0.050 | 40.0 | 15.0 | 0.0531 | 0.1412 | 0.0507 | 0.0781 | 0.0455 | 0.0278 |
| COPacabana | Shipped | 0.015 | 61.465 | 61.465 | 0.0947 | 0.2989 | 0.1000 | 0.2162 | 0.4149 | 0.2497 |
| COPacabana | Stressed (`Z=T`) | 0.250 | 61.465 | 61.465 | 0.7353 | 2.3645 | 0.7697 | 1.6756 | 3.2214 | 1.9384 |
| COPacabana | Decoupled (`T=home, Z=0`) | 0.250 | 61.465 | 0.0 | 2.7416 | 4.6570 | 2.1968 | 3.1510 | 6.8797 | 4.2306 |

In addition, for COPacabana `decoupled_K0.25_T_home_Z0` (`T = 61.465 N`, `Z = 0 N`), erroneously conflating S6 `Z = T` shifts the kinematic motor reference by `2.2295 mm` axis RMS (`4.0847 mm` max) and **`1.6665 mm` Cartesian RMS (`2.1597 mm` max)**.

Four failure modes make instantaneous or conflated G5/S6 compensation unsafe to keep whenever `K > 0` or `V = 1` with non-zero tension or preload:
1. **Path hysteresis**: Whenever line wound under one tension is unwound under another (common across XY/Z force redistributions), instantaneous `F_now` corrupts the effective drum radius / rest length (`0.064–3.151 mm` max Cartesian error across shipped-to-decoupled COPacabana).
2. **Preload loss & G5/S6 decoupling (S6 vs G5)**: On COPacabana (`M666 T ≈ 61.5 N`), paying out prewound line from the origin requires `rho(Z)` (`initialStorageTension`), NOT `rho(F_now)` and NOT G5 span tension `M666 T` (`Z = 0` vs `Z = T` diverges by `1.6665 mm` Cartesian RMS when drums were wound slack at `0 N`).
3. **Lifecycle inconsistency**: Homing or parameter-update flows that silently wipe physical spool history—or fail to rebase coordinates while preserving coils vs explicitly initialize at documented prewound standstill—or cancel/pause planned motion without rolling back unexecuted wind/unwind create up to `6.88 mm` persistent drift on COPacabana.
4. **Spurious invalidation or workflow blocking**: Updating G5 `M666 T` / `winch_home_tension` only changes home-span stretch and must preserve stored coils and validity; updating S6 `M666 Z` / `winch_initial_storage_tension` must never unhome axes, and `spoolUncertain` must never block torque mode, homing, calibration, or printing.

---

### Study b: Closed-loop RRF CAN capture -> `hp-sim-3d` native Rust engine

Full end-to-end simulation using `rrf_simulator` (`--can-log`) replayed step-for-step by [replay_rrf_in_sim.mjs](scripts/replay_rrf_in_sim.mjs) into `hp-sim-3d` (`copacabana.usda`) across four settled waypoints (`[350, -280, 120] -> [-320, 340, 260] -> [220, 180, 90] -> [0, 0, 0] mm`, each followed by `M400\nG4 P250`).

Because the legacy `instantaneous_storage` reference schedule used `20 mm` segmented `G1 H2` motor commands (`~48.0 s` total duration) whereas native RRF Cartesian `G1` commands run with `5 mm` `PlanConventionalMove` sub-segments over `~24.0 s`, Study b reports **matched segmented `G1 H2`** across all four modes separately from **native Cartesian `G1`** across the three RRF-native modes:

#### Table b1: Matched segmented `G1 H2` trajectory (~48.0 s across all four modes)

| `K` (`mm²/N`) | Mode | Waypoint 0 err (mm) | Waypoint 1 err (mm) | Waypoint 2 err (mm) | Waypoint 3 `[0,0,0]` err (mm) | RMS err (mm) | Max err (mm) |
|---:|---|---:|---:|---:|---:|---:|---:|
| 0.015 | `uncompensated_f0` (`M666 F0`) | 0.6720 | 0.8135 | 0.5577 | 0.0169 | 0.5968 | 0.8135 |
| 0.015 | `rigid_drum_flex` (`M666 F1 K0 V0`) | 0.5337 | 0.6637 | 0.3948 | 0.0149 | 0.4694 | 0.6637 |
| 0.015 | `instantaneous_storage` (pre-fix law) | 0.2561 | 0.2395 | 0.1258 | 0.0202 | 0.1865 | 0.2561 |
| 0.015 | `unified_s5_s6` (`M666 F1 K0.015 V1`) | 0.1545 | 0.1239 | 0.1394 | 0.0419 | **0.1229** | **0.1545** |
| 0.250 | `uncompensated_f0` (`M666 F0`) | 4.2311 | 4.3840 | 2.7017 | 0.1310 | 3.3331 | 4.3840 |
| 0.250 | `rigid_drum_flex` (`M666 F1 K0 V0`) | 4.4713 | 4.8231 | 2.8150 | 0.1139 | 3.5774 | 4.8231 |
| 0.250 | `instantaneous_storage` (pre-fix law) | 0.8610 | 1.5775 | 0.4401 | 0.2114 | 0.9311 | 1.5775 |
| 0.250 | `unified_s5_s6` (`M666 F1 K0.25 V1`) | 0.1792 | 0.1653 | 0.0775 | 0.0693 | **0.1325** | **0.1792** |

#### Table b2: Native RRF Cartesian `G1` trajectory (~24.0 s, `5 mm` `PlanConventionalMove` sub-segments)

| `K` (`mm²/N`) | Mode | Waypoint 0 err (mm) | Waypoint 1 err (mm) | Waypoint 2 err (mm) | Waypoint 3 `[0,0,0]` err (mm) | RMS err (mm) | Max err (mm) |
|---:|---|---:|---:|---:|---:|---:|---:|
| 0.015 | `uncompensated_f0` (`M666 F0`) | 0.7027 | 0.8905 | 0.4944 | 0.3578 | 0.6441 | 0.8905 |
| 0.015 | `rigid_drum_flex` (`M666 F1 K0 V0`) | 0.5571 | 0.7305 | 0.2792 | 0.3771 | 0.5158 | 0.7305 |
| 0.015 | `unified_s5_s6` (`M666 F1 K0.015 V1`) | 0.2669 | 0.1825 | 0.3343 | 0.3731 | **0.2981** | **0.3731** |
| 0.250 | `uncompensated_f0` (`M666 F0`) | 4.2203 | 4.4537 | 2.5157 | 0.2928 | 3.3189 | 4.4537 |
| 0.250 | `rigid_drum_flex` (`M666 F1 K0 V0`) | 4.4776 | 4.8873 | 2.6487 | 0.3412 | 3.5730 | 4.8873 |
| 0.250 | `unified_s5_s6` (`M666 F1 K0.25 V1`) | 0.2871 | 0.1762 | 0.2718 | 0.3850 | **0.2896** | **0.3850** |

#### Table b3: Decoupled G5 (`initialTension = home_tension`) vs S6 (`initialStorageTension = 0 N`) at `K = 0.25`

| Trajectory | Mode | Waypoint 0 err (mm) | Waypoint 1 err (mm) | Waypoint 2 err (mm) | Waypoint 3 `[0,0,0]` err (mm) | RMS err (mm) | Max err (mm) |
|---|---|---:|---:|---:|---:|---:|---:|
| Matched `G1 H2` | `conflated_Z_equals_T` (`M666 Z = T`) | 2.2958 | 1.2799 | 1.6567 | 1.2518 | 1.6748 | 2.2958 |
| Matched `G1 H2` | `decoupled_Z0` (`M666 Z = 0`) | 0.1701 | 0.1685 | 0.1250 | 0.0732 | **0.1399** | **0.1701** |
| Native `G1` | `conflated_Z_equals_T` (`M666 Z = T`) | 2.3736 | 1.2767 | 1.8536 | 1.3832 | 1.7758 | 2.3736 |
| Native `G1` | `decoupled_Z0` (`M666 Z = 0`) | 0.2781 | 0.1940 | 0.3110 | 0.3820 | **0.2990** | **0.3820** |

*Interpretation*: Removing the schedule confound separates kinematics accuracy from move duration: on the matched `~48.0 s` `G1 H2` trajectory, `unified_s5_s6` achieves the lowest RMS and max error at both shipped `K = 0.015` (`0.1229 mm` vs `0.1865 mm` instantaneous) and stressed `K = 0.25` (`0.1325 mm` vs `0.9311 mm` instantaneous — `7.0x` lower RMS, `8.8x` lower max error). The `~0.16 mm` additional error on native Cartesian `G1` (`0.290–0.298 mm` RMS, including `0.373–0.385 mm` return-to-zero lag) reflects shorter `~24 s` move settling and `5 mm` `PlanConventionalMove` chord discretization rather than S5/S6 state drift. Table b3 confirms the decoupling effect independently: when prewound drums hold slack-wound line (`Z = 0 N`) while spans are tensioned at `M666 T ≈ 61.5 N` (`90.51..30.83 N`), conflating `Z = T` inflates closed-loop tracking RMS `12.0x` on `G1 H2` (`0.1399 -> 1.6748 mm`, `2.2958 mm` max) and `5.9x` on native `G1` (`0.2990 -> 1.7758 mm`, `2.3736 mm` max).

---

## Reusable state architecture & numerical formulation

### Architecture & 6-operation physical-state lifecycle

All stateful physics layers share [physics_state.h](../../../RRF/ReprapFirmware/src/Movement/Kinematics/physics_state.h) and [spool_history.h](../../../RRF/ReprapFirmware/src/Movement/Kinematics/spool_history.h), enforcing one 6-operation lifecycle contract (`INIT`, `PREVIEW`, `PLAN`, `COMMIT`, `REBASE`, `UNCERTAIN`) verified across Flex, Fwd, RRF, Klipper, and Autocal:

1. **Read-only speculative evaluation (`PREVIEW`)**: `hp_spool_preview_enc` / `hp_spool_preview_rest` compute exact LIFO lookup/push outcomes without mutating state. Used by inverse kinematics probes, Flex `--mode-position` queries, Klipper `calc_position_from_coord` queries (`m->node.next == NULL`), and Forward kinematics (`spool_snapshot.hpp` reading frozen `S5` snapshots).
2. **`M666 F0` tracking vs compensation separation & `F0 <-> F1` reconciliation**: Even when `M666 F0` disables compensation output, RRF, Flex, and Klipper keep tracking physical `enc_mm` / `rest_mm` transitions from executed/planned motor travel (`IsSpoolHistoryTracked`), reconcile `rest_mm = hp_spool_state_sync_end(&axis, enc_mm)` and endpoint motor parity when toggling `F0 <-> F1`, and avoid wiping stored coils.
3. **Transition recording, parameter updates, ordinary homing (`REBASE`), explicit storage init (`INIT`), & uncertainty (`RRF`)**: Every `DDA` carries a `44 B` `physicsTransition` (`hp_physics_move_transition`) record (`executedState` vs `plannedState` in `HangprinterKinematics`, synchronized via `DDARing::CommitExecutedMove` and `DDARing::RebuildPlannedState` on `M37` or cancellation). Real RRF boots with `HP_PHYSICS_FLAG_UNCERTAIN` set as an advisory, non-blocking flag (`HangprinterKinematics::Init` -> `ResetPhysicsStatesToOrigin(true)`, preserved through `config.g`). Under the invariant that software operations never turn unknown physical history into known history, identical `M666`/`M669` parameter resends do not wipe coils or mutate `spoolUncertain`, compatible updates (including G5 `M666 T` home-span stretch) keep coils and uncertainty intact, and storage-law, step-scale, or axis-count updates (`M666 K/V/Q/Z/R/U/N/L/H/J`, `M666 S` with `V1`, `M669 N`, or `M502`) after accumulated motion preserve coil stacks and mark `HP_PHYSICS_FLAG_UNCERTAIN` (`ApplyParameterChangeToPhysicsStates`, without unhoming on storage-only `M666 Z` / `Z... D1`) rather than erasing history. Ordinary homing (`G28` / `homeall.g`) and coordinate rebases (`G92`, `G30`) only rebase software coordinates via `OnCoordinatesRebased` (`RebaseSinglePhysicsStateToPose` / `hp_physics_state_rebase_rest` / `_enc`) while preserving coils, deficit, and sticky uncertainty; clearing coil history and uncertainty is reserved exclusively for explicit `M666 D1` (optionally with `M666 Z...`, via `InitializePhysicalStorageState`) at standstill when drums hold uniform prewound baseline line at `M666 Z`. Interrupted homing or unmodeled raw moves mark `HP_PHYSICS_FLAG_UNCERTAIN`, exposed in `M409 K"move.kinematics"` as `spoolCoils`, `spoolCorrection`, and `spoolUncertain`, without blocking machine motion, homing, torque mode, or calibration.
4. **Shaped main-thread timeline, sticky uncertainty, & lock-free stepgen (`Klipper`)**: `winch.py` + `kin_winch.c` integrate Klipper `input_shaper` trajectories (`kin_shaper.c` `input_shaper_calc_coord`, covering `pre_active`/`post_active` windows and `tail_sentinel`) on the main thread during `winch_flex_prepare_flush`, compile immutable `timeline_times`/`timeline_spools` for lock-free binary search in `itersolve` stepgen threads (`m->node.next != NULL`), initialize startup storage history as uncertain (`recalc_origin` -> `init_home_physics_states(wf, 1)`, advisory and non-blocking even when `winch_initial_storage_tension` defaults to `0 N`), keep `HP_PHYSICS_FLAG_UNCERTAIN` sticky across `winch_flex_reconcile_pose`, `winch_flex_reconcile_motor_positions` (including restoration from an older certain checkpoint), `winch_flex_discard_after_ex`, and `winch_flex_set_spool_params`, preserve coils/deficit/uncertainty across `winch_flex_set_swivels` (G5 `winch_home_tension`) and ordinary `WinchKinematics.home()` / `SET_KINEMATIC_POSITION` (`REBASE`), and reserve full storage+uncertainty clear strictly for explicit `WINCH_RESET_SPOOL_HISTORY` (optional `TENSION=...`, `INIT` under physical preconditions) using `winch_initial_storage_tension` (default `0 N`).
5. **Autocal `NaN` tension preservation, S6 default `0 N`, & 5-label force provenance (`autocal/`)**: `FlexModel.from_m666` parses G5 `M666 T` (`home_tension_n`) independently from S6 `M666 Z` (`initial_storage_tension_n`, optional and defaulting to `0 N`), `FlexModel.spool_rho` / `spool_rho_matrix` preserve `np.nan`, `spool_trace_corrections` rejects missing non-finite tensions during winding (`de < 0`) with explicit `ValueError` rather than inventing preload fallbacks, and `_spool_trace_with_sources` / `trace_spool_tensions_with_sources` / `dataset_spool_force_summary` report exact per-sample provenance distinguishing independent `"measured"` tensions from `"commanded"` (`M569.4`) setpoints alongside `"estimated"`, `"carried"`, and `"missing"`.

---

### Study c: Numerically stable `(geom, deficit)`, float32 precision, capacity, and merge policies

First, across `2,000` oscillatory steps against exact rational `Fraction` arithmetic, unbounded C99 `double` (`cap = 4096`) agrees to **`4.59e-13 mm` max (`3.36e-13 mm` RMS)**. Using `double4096` as the reference across `20,000` continuous oscillatory steps spanning `300+` tension levels (`0–180 N`), we evaluate capacity, unconfounded `float32` state representation, merge policy, and an adversarial monotonic staircase:

#### Table c1: `double` capacity ablation & `float` deployment profiles (`closest_rho`, 20,000 steps vs `double4096`)

| Configuration | `double` RMS (mm) | `double` Max (mm) | `float` RMS (mm) | `float` Max (mm) | Notes |
|---|---:|---:|---:|---:|---|
| `cap = 4096` (unbounded) | `0.0` (ref) | `0.0` (ref) | `1.41e-7` | `1.71e-7` | Zero merges; pure `(geom, deficit)` `float32` rounding error |
| `cap = 256` (Klipper / Sim / Flex) | `0.000040` | `0.000522` | `0.000040` | `0.000521` | `float` matches `double` to `1e-8 mm` (merge-dominated) |
| `cap = 128` | `0.000115` | `0.000977` | `0.000115` | `0.000977` | `closest_rho` merge |
| **`cap = 64` (RRF embedded)** | **`0.000521`** | **`0.004708`** | **`0.000521`** | **`0.004708`** | **Production RRF (`4,432 B` `physics_state`) — merge-limited, not `float32`-limited** |
| `cap = 32` | `0.001493` | `0.008161` | `0.001493` | `0.008161` | `closest_rho` merge |
| `cap = 16` | `0.005814` | `0.026500` | `0.005814` | `0.026499` | `closest_rho` merge |
| `cap = 8` | `0.014078` | `0.076723` | `0.014078` | `0.076723` | `closest_rho` merge |

#### Table c2: Unconfounded `(geom, deficit)` vs `(geom, rest)` in `float` (identical `closest_rho` merge logic)

| Stack capacity | `float (geom, deficit)` RMS (mm) | `float (geom, rest)` RMS (mm) | Dominant error source |
|---|---:|---:|---|
| `cap = 4096` (unbounded, 0 merges) | **`1.41e-7`** (`1.71e-7` max) | `1.27e-5` (`1.44e-5` max) | **Pure representation (`~90.5x` lower cancellation with `deficit`)** |
| `cap = 256` (`closest_rho`) | `0.000040` (`0.000521` max) | `0.000042` (`0.000545` max) | `closest_rho` merge error (`~4.0e-5 mm`) dominates |
| `cap = 64` (`closest_rho`) | `0.000521` (`0.004708` max) | `0.000507` (`0.003964` max) | `closest_rho` merge error (`~5.2e-4 mm`) dominates |

#### Table c3: Merge policies at `cap = 64` & adversarial 256-layer staircase

- **Merge policy (`cap = 64`, 20,000 steps vs `double4096`)**: `closest_rho` achieves **`0.000521 mm` RMS (`0.004708 mm` max)**, vs `0.091417 mm` RMS (`0.276661 mm` max, **`175.3x` worse**) for `newest` and `0.094944 mm` RMS (`0.290878 mm` max, **`182.1x` worse**) for `oldest`.
- **Adversarial monotonic staircase (`256` layers × `2.0 mm` = `512 mm`, `omr` `0.0005–0.012`)**: Both `double64` and `float64_rrf` achieve **`0.000406 mm` max error** (`0.000096 mm` RMS `double64`), staying `> 100x` below the analytical `cap = 64` staircase merge bound of `0.046730 mm`.

---

## Cross-layer parity, Autocal datasets, `DaRUS-5171`, and computational cost

### Study d: Ideal parity, noise/stride bounds, and realistic HP5r collector Autocal

1. **Ideal parity & synthetic sensitivity (`451`-step oscillatory trajectory)**:
   - Autocal `SpoolStack` vs native Rust `SpoolEnd`: **`1.86e-12 mm`** max error (instantaneous compensation errs by `0.9181 mm` RMS / `2.8400 mm` max).
   - Sampled encoder stride (`5 / 15 / 30` physics steps without intermediate tension events): `0.0909 / 0.4263 / 0.7726 mm` RMS (`0.2494 / 0.7847 / 1.4556 mm` max).
   - Tension estimation noise (`sigma = 0.5 / 1.0 / 2.0 N`): `0.0103 / 0.0109 / 0.0269 mm` RMS (`0.0171 / 0.0182 / 0.0554 mm` max).
2. **Realistic archived HP5r collector Autocal (`imperfect_machine.convention_frame`, `EA_true = 18,000 N`)**:
   Evaluated across both full archived collector datasets using `dataset_spool_force_summary`:
   - `b1-default-clean-head-9252c6bf` (`3,345` trace rows, `16,725` axis entries): `8,763` commanded `M569.4` entries (`52.39%`), `0` independent `"measured"` entries, and `7,962` raw `NaN` position-mode entries (`47.61%`) filled via equilibrium (`7,677`, `45.90%`) and carry-forward (`280`, `1.67%`), leaving only `5` initial origin rows (`0.030%`) `"missing"` and **`0` missing winding rows**. Production `0.05°` `S5` reaches `0.1444 mm` max correction.
   - `b1-cap-clean-seed1-20261205-continued` (`4,326` trace rows, `21,630` axis entries): `10,720` commanded `M569.4` entries (`49.56%`), `0` independent `"measured"` entries, and `10,910` raw `NaN` entries (`50.44%`) filled via equilibrium (`10,615`, `49.08%`) and carry-forward (`290`, `1.34%`), leaving only `5` origin rows (`0.023%`) `"missing"` and **`0` missing winding rows**. Production `0.05°` `S5` reaches `0.1455 mm` max correction.

| Dataset | Variant | Rows | Corr diff vs prod RMS / Max (mm) | Truth consistency RMS (mm) | Fit RMS (mm) | Anchor RMS / Max (mm) | Top home offset (mm) |
|---|---|---:|---:|---:|---:|---:|---:|
| `b1-default-clean-head-9252c6bf` | `production_0p05deg` | 3,345 | `0.0 / 0.0` | **0.02224** | 0.03062 | `0.3196 / 0.7768` | -0.1835 |
| `b1-default-clean-head-9252c6bf` | `decimated_0p5deg` | 2,046 | `1.49e-5 / 3.86e-5` | 0.02225 | 0.03062 | `0.3198 / 0.7777` | -0.1836 |
| `b1-default-clean-head-9252c6bf` | `decimated_2p0deg` | 1,773 | `2.42e-5 / 7.68e-5` | 0.02225 | 0.03062 | `0.3198 / 0.7781` | -0.1837 |
| `b1-default-clean-head-9252c6bf` | `points_only` | 101 | `0.03480 / 0.10229` | 0.03959 | 0.03201 | `0.7482 / 1.6979` | -0.2106 |
| `b1-default-clean-head-9252c6bf` | `instantaneous_rho` | 3,345 | `0.05416 / 0.09229` | — | — | — | — |
| `b1-default-clean-head-9252c6bf` | `no_spool_correction` | 3,345 | `0.06709 / 0.14442` | `0.04405` (`2.0x`) | 0.03064 | `0.3368 / 0.8487` | **`+0.2806`** (`+0.464` bias) |
| `b1-cap-clean-seed1-20261205-continued` | `production_0p05deg` | 4,326 | `0.0 / 0.0` | **0.02218** | 0.03092 | `0.2820 / 0.6036` | -0.1661 |
| `b1-cap-clean-seed1-20261205-continued` | `decimated_0p5deg` | 2,567 | `1.67e-5 / 4.12e-5` | 0.02219 | 0.03092 | `0.2822 / 0.6045` | -0.1662 |
| `b1-cap-clean-seed1-20261205-continued` | `decimated_2p0deg` | 2,164 | `3.43e-5 / 8.67e-5` | 0.02220 | 0.03092 | `0.2822 / 0.6050` | -0.1664 |
| `b1-cap-clean-seed1-20261205-continued` | `points_only` | 201 | `0.03466 / 0.10110` | 0.03936 | 0.03248 | `0.7715 / 1.8673` | -0.1931 |
| `b1-cap-clean-seed1-20261205-continued` | `instantaneous_rho` | 4,326 | `0.05433 / 0.09276` | — | — | — | — |
| `b1-cap-clean-seed1-20261205-continued` | `no_spool_correction` | 4,326 | `0.06733 / 0.14555` | `0.04442` (`2.0x`) | 0.03098 | `0.3157 / 0.6833` | **`+0.2975`** (`+0.464` bias) |

*Key finding*: `0.5°–2.0°` collector decimation introduces `< 0.0001 mm` max error, whereas dropping inter-point traces (`points_only`) degrades anchor RMS `> 2.3x` and omitting spool history (`no_spool_correction`) doubles truth-consistency RMS and biases fitted top home offset by `+0.464 mm`.

---

### Study e: `DaRUS-5171` compiled `spool_history.h` validation (indirect lab hardware evidence)

Replaying empirical lab rig force-length data from `DaRUS-5171` through compiled `spool_history.h` (`double256` and RRF `float64_rrf`):

1. **Static compensation valid runs**:

| Rope | `EA` (N) | `K` (`mm²/N`) | Frozen `b0` (ppm) | Inst Frozen RMSE (ppm) | Inst Centered RMSE (ppm) | `double256` Frozen / Centered (ppm) | `float64_rrf` Frozen / Centered (ppm) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `LIROS_D-Pro` | 118,523 | 0.01499 | +1669.9 | 1155.81 | 1155.68 | **157.45 / 154.84** | **157.45 / 154.84** |
| `Trowis_VectranHT_T190PU` | 139,192 | 0.01493 | -6828.3 | 1133.95 | 1029.15 | **290.23 / 161.39** | **290.23 / 161.39** |
| `Trowis_PolyTropFOX` | 72,124 | 0.05485 | +1270.2 | 2445.54 | 2357.22 | **1043.29 / 980.50** | **1043.29 / 980.50** |

2. **Blind held-out `WC180/DP75` asymmetric cyclic wind (`114.0 N` mean) / unwind (`250.1 N` mean)**:
   Measured test-drum travel `Δx_t = 9,949.893 mm`, load-drum travel `Δx_l = 9,968.590 mm`, raw drum difference `|Δx_l| - |Δx_t| = +18.697 mm`, measured LSV ratio `= 1.002238`. Using the **identical per-step observation model** (test-drum payout `d_rest_inst(F)` + span stretch + load-drum uptake) for all models:
   - `instantaneous_baseline`: predicts `|Δx_l| - |Δx_t| = -6.181 mm` (`-24.878 mm` err), `LSV + b0 = 1.000181`, **`-2057.6 ppm`** LSV error.
   - `double256`: predicts `+13.884 mm` (`-4.813 mm` err), `LSV + b0 = 1.002196`, **`-42.8 ppm`** LSV error.
   - `float64_rrf`: predicts `+13.897 mm` (`-4.800 mm` err), `LSV + b0 = 1.002197`, **`-41.5 ppm`** LSV error.

   *Note on the remaining `-4.80 / -4.81 mm` raw drum-difference residual*: The `WC180/DP75` LSV metric includes the frozen static calibration offset `b0 = +1669.9 ppm` transferred from the `LIROS_D-Pro` static runs (`~16.6 mm` over `~10 m` from nominal encoder/drum diameter offset), which accounts for why `LSV + b0` closes to `-41.5 / -42.8 ppm` even though the predicted S5/S6 winding-only asymmetry (`+13.90 mm`) differs from the raw uncalibrated `+18.70 mm` drum difference by `-4.80 mm` (unmodeled load-drum radial compliance/geometry tolerances, initial bedding, and cyclic creep over the `~10 m` stroke). Accordingly, `DaRUS-5171` remains `indirect` lab-rig evidence rather than full Hangprinter hardware validation.

---

### Study f: Embedded memory and CPU cost

- **RRF (`HP_SPOOL_MAX_COILS = 64, float`, `HP_PHYSICS_MAX_AXES = 8`)**:
  - `hp_spool_axis_state`: `552 B`
  - `hp_physics_state` (`executedState` / `plannedState`): `4,432 B` each
  - `hp_physics_move_transition` per `DDA`: `44 B` (`sizeof(DDA) = 408 B`, `sizeof(HangprinterKinematics) = 9,936 B`)
  - Planning replay overhead in `DDARing`: `1.368 us`
  - Worst-case `float64_rrf` `cap = 64` forced-merge commit microbenchmark (`10,000` sustained forced-merge commits): **`206.53 ns/commit`** (`13.22 us` for `64` consecutive forced-merge commits).
- **Klipper (`hp4`, `HP_SPOOL_MAX_COILS = 256, double`, main-thread shaped timeline + lock-free stepgen)**:
  - `hp_spool_axis_state`: `4,136 B` per axis
  - `winch_flex_prepare_flush` (including `input_shaper` convolution) over `100` moves: `85.66 ms` total (`856.6 us/move`), vs `4,538.34 ms` total `steppersync_gen_steps` step generation (`~1.89%` of stepgen cost; stepgen queries execute via binary search over immutable `timeline_spools`).

---

## Alternatives considered, limitations, and falsifiability

### Alternatives considered & rejected
1. **Storing `(geom_mm, rest_mm)` in `float`**: Rejected because unconfounded `cap = 4096` tests show `~90.5x` worse pure float32 cancellation (`1.27e-5` vs `1.41e-7 mm` RMS), while at `cap <= 256` `closest_rho` merge quantization (`~4.0e-5 to ~5.2e-4 mm`) dominates both.
2. **Oldest/newest eviction or merging on overflow**: Rejected because Study c shows `175.3x–182.1x` higher RMS error at `cap = 64` compared to `closest_rho`.
3. **Keeping S5/S6 instantaneous with a bounded exception**: Rejected because Study a/b/d/e show `> 0.77 mm` RMS (`1.68 mm` max) path hysteresis, up to `3.22 mm` lifecycle drift on unreset re-home, `0.931 mm` RMS (`1.577 mm` max) in closed-loop `K = 0.25` simulation, `+0.464 mm` autocal home-offset bias, and `-2057.6 ppm` (`-24.88 mm`) failure on asymmetric `WC180/DP75` held-out drum replay.

### Limitations & open scope
- **No direct full-machine Hangprinter hardware validation yet**: `DaRUS-5171` validates Dyneema/Vectran storage physics on a dedicated drum test rig (`indirect` evidence, leaving a `-4.80 mm` raw drum-difference residual on `WC180/DP75` and `~980.5 ppm` centered residual on TPU-jacketed `Trowis_PolyTropFOX`); independent spool displacement + span tension measurements on a real Hangprinter remain open before closing physical validation.
- **Mutual exclusion with buildup `Q` (A5) and default opt-in gates (A7)**: S5/S6 remain gated by flex + `K > 0` / `V = 1` with `Q = 0` until A5/A7 are resolved.
- **RRF `float64_rrf` merge ceiling**: Under sustained high-frequency winding oscillation exceeding `64` distinct `|Δρ| > 1e-6` levels without intermediate unwind, `closest_rho` merging introduces `~0.00052 mm` RMS (`0.00471 mm` max) bounded drift (`~0.00041 mm` max on a 256-layer staircase vs `0.04673 mm` analytical bound).

### What would change these conclusions (falsifiability)
- If a real Hangprinter instrumented with spool encoders and load cells executing asymmetric wind/unwind cycles exhibits residual spool-payout discrepancy larger than `~0.05 mm` after `K/V/S/T/Z` are matched, S7–S10 (dynamic slip, rope-on-drum capstan friction, radial crushing) or frame/line viscoelasticity (L6/L7), rather than S5/S6 coil-stack state bugs, would be implicated.
- If MCU timing profiling on target 32-bit hardware (e.g. STM32H7 / SAM7E) shows `hp_physics_move_transition` `DDARing` replay (`~1.37 us`) or worst-case forced-merge commits (`~207 ns/commit`) exceeding step-ISR deadlines, `HP_SPOOL_MAX_COILS` can be lowered to `32` (`0.00149 mm` RMS) or `16` (`0.00581 mm` RMS) via `PhysicsStateConfig.h` without architectural changes.
