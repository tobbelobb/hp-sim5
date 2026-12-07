# Unified spool material history and state lifecycle across kinematics, firmware, and calibration (S5/S6)

- **Investigation ID**: `session-2026-12-07-s5-s6-unified-spool-history`
- **Date**: `2026-12-07`
- **Parent issue**: `#160` (`S5/S6`)
- **Source revision**: `11f385b3734bc896ca10bd4bb94597fd5290cb3c`
- **Primary evidence**: [validation_summary.json](evidence/validation_summary.json) (generated `2026-12-07T15:52:49Z` by [run_s5_s6_validation.py](scripts/run_s5_s6_validation.py) and [replay_rrf_in_sim.mjs](scripts/replay_rrf_in_sim.mjs))

## Executive summary

Instantaneous storage compensation evaluates spool winding strain and radial flattening using only the current tension `F_now`, ignoring the LIFO tension history stored on the drum (S5) and initial storage preload `initialStorageTension` / `M666 T` (S6). Across multi-reversal paths on HP3, HP4, HP5r, and COPacabana, instantaneous compensation introduces `0.0383` to `0.7697 mm` Cartesian RMS error (`0.0637` to `1.6756 mm` max), rising up to `3.2214 mm` upon re-homing without spool-state reset and `1.9384 mm` on interrupted moves without state rollback.

To close S5/S6 consistently across all six layers without breaking speculative solver calls, motion planning lookahead, homing, or interrupted execution:

1. We unified the LIFO coil-stack physics in a shared pure-C99 core ([spool_history.h](../../../RRF/ReprapFirmware/src/Movement/Kinematics/spool_history.h)) parameterized over scalar type (`double` or `float`), stack capacity (`max_coils`), and an extensible per-machine lifecycle container ([physics_state.h](../../../RRF/ReprapFirmware/src/Movement/Kinematics/physics_state.h)).
2. We parameterized each stored coil by incremental geometric arc and storage deficit `(geom_mm, deficit_mm)` rather than naive `(geom_mm, rest_mm)`, reducing `float32` 256-coil cumulative RMS error over 20,000 oscillatory steps from `0.05178 mm` to `2.19e-7 mm`, and adopted minimum-`|Δρ|` (`closest_rho`) coil merging rather than oldest/newest merging (`0.000502 mm` RMS vs `0.09494` / `0.09141 mm` at capacity `64`).
3. We separated **read-only speculative evaluation** from **committed motion execution** and **executed-vs-planned state checkpoints** across Flex, Fwd, RRF, Klipper, and Autocal.

Across all evidence tiers kept strictly separate:
- **Analytic & cross-layer parity**: Autocal `SpoolStack` matches native Rust `SpoolEnd` to `1.86e-12 mm` max (`451`-step oscillatory trajectory); compiled C99 `float64_rrf` (`max_coils = 64, float`) matches `double256` within `0.000502 mm` RMS (`0.004631 mm` max) over `20,000` steps and matches exact `Fraction` vectors in [spool_history.json](../../../tests/fixtures/kinematics/spool_history.json).
- **Closed-loop simulation (`rrf_simulator` CAN -> `hp-sim-3d` native Rust engine)**: On `copacabana.usda`, `unified_s5_s6` maintains `0.2981 mm` RMS (`0.3731 mm` max) at `K = 0.015 mm²/N` and `0.2896 mm` RMS (`0.3850 mm` max) at `K = 0.25 mm²/N`, while `instantaneous_storage` degrades `5.0x` (`0.1865` -> `0.9311 mm` RMS, `1.5775 mm` max) and `rigid_drum_flex` degrades `6.9x` (`0.5158` -> `3.5730 mm` RMS, `4.8873 mm` max).
- **Indirect held-out lab hardware evidence (`DaRUS-5171`)**: Both `double256` and RRF `float64_rrf` reproduce static compensation within `154.8–161.4 ppm` centered RMSE on Dyneema/Vectran ropes (vs `1029–1156 ppm` instantaneous) and cut blind held-out asymmetric `WC180/DP75` cyclic LSV error from `-2057.7 ppm` (`-18.70 mm` drum difference error) to `-42.8 ppm` (`double256`) and `-41.5 ppm` (`float64_rrf`).

---

## Limitations of instantaneous storage compensation

### Study a: Multi-machine printing, re-homing, and interruption bounds

Evaluated via compiled CFFI Klipper C helper (`winch_flex`) across a 6-waypoint multi-reversal path (`±450 mm`, `5 mm` sub-steps) from [run_s5_s6_validation.py](scripts/run_s5_s6_validation.py), recorded in `study_a_machines` of [validation_summary.json](evidence/validation_summary.json):

| Machine | Variant | K (`mm²/N`) | Mean `T` (N) | Axis RMS (mm) | Axis Max (mm) | Cartesian RMS (mm) | Cartesian Max (mm) | Re-home without reset Max (mm) | Interrupted without reconcile Max (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| HP3 | Shipped | 0.015 | 0.0 | 0.0385 | 0.0653 | 0.0383 | 0.0637 | 0.1175 | 0.0706 |
| HP4 | Shipped | 0.015 | 0.0 | 0.0670 | 0.1240 | 0.0645 | 0.1023 | 0.1880 | 0.1130 |
| HP4 | Stressed | 0.050 | 25.0 | 0.1402 | 0.3333 | 0.1477 | 0.2153 | 0.0821 | 0.0493 |
| HP5r | Shipped | 0.015 | 0.0 | 0.0601 | 0.0910 | 0.0646 | 0.0952 | 0.1513 | 0.0925 |
| HP5r | Stressed | 0.050 | 25.0 | 0.1501 | 0.2710 | 0.1512 | 0.2235 | 0.0842 | 0.0514 |
| COPacabana | Shipped | 0.015 | 61.465 | 0.0947 | 0.2989 | 0.1000 | 0.2162 | 0.4149 | 0.2497 |
| COPacabana | Stressed | 0.250 | 61.465 | 0.7353 | 2.3645 | 0.7697 | 1.6756 | 3.2214 | 1.9384 |

Three failure modes make instantaneous compensation unsafe to keep as an unmodeled exception whenever `K > 0` or `V = 1` with non-zero tension or preload (`T > 0`):
1. **Path hysteresis**: Whenever line wound under one tension is unwound under another (common across XY/Z force redistributions), instantaneous `F_now` corrupts the effective drum radius / rest length (`0.10–1.68 mm` max Cartesian error across shipped-to-stressed COPacabana).
2. **Preload loss (S6)**: On COPacabana (`M666 T ≈ 61.5 N`), paying out prewound line from the origin requires `rho(T)`, not `rho(F_now)`.
3. **Lifecycle inconsistency**: Re-homing without resetting the history stack or cancelling/pausing planned motion without rolling back unexecuted wind/unwind creates up to `3.22 mm` persistent drift on COPacabana.

---

### Study b: Closed-loop RRF CAN capture -> `hp-sim-3d` native Rust engine

Full end-to-end simulation using `rrf_simulator` (`--can-log`) replayed step-for-step by [replay_rrf_in_sim.mjs](scripts/replay_rrf_in_sim.mjs) into `hp-sim-3d` (`copacabana.usda`) across four settled waypoints (`[350, -280, 120] -> [-320, 340, 260] -> [220, 180, 90] -> [0, 0, 0] mm`, each followed by `M400\nG4 P250`):

| `K` (`mm²/N`) | Mode | Waypoint 0 err (mm) | Waypoint 1 err (mm) | Waypoint 2 err (mm) | Waypoint 3 `[0,0,0]` err (mm) | RMS err (mm) | Max err (mm) |
|---:|---|---:|---:|---:|---:|---:|---:|
| 0.015 | `uncompensated_f0` (`M666 F0`) | 0.7027 | 0.8905 | 0.4944 | 0.3578 | 0.6441 | 0.8905 |
| 0.015 | `rigid_drum_flex` (`M666 F1 K0 V0`) | 0.5571 | 0.7305 | 0.2792 | 0.3771 | 0.5158 | 0.7305 |
| 0.015 | `instantaneous_storage` (`G1 H2` pre-fix law) | 0.2561 | 0.2395 | 0.1258 | 0.0202 | 0.1865 | 0.2561 |
| 0.015 | `unified_s5_s6` (`M666 F1 K0.015 V1`) | 0.2669 | 0.1825 | 0.3343 | 0.3731 | 0.2981 | 0.3731 |
| 0.250 | `uncompensated_f0` (`M666 F0`) | 4.2203 | 4.4537 | 2.5157 | 0.2928 | 3.3189 | 4.4537 |
| 0.250 | `rigid_drum_flex` (`M666 F1 K0 V0`) | 4.4776 | 4.8873 | 2.6487 | 0.3412 | 3.5730 | 4.8873 |
| 0.250 | `instantaneous_storage` (`G1 H2` pre-fix law) | 0.8610 | 1.5775 | 0.4401 | 0.2114 | 0.9311 | 1.5775 |
| 0.250 | `unified_s5_s6` (`M666 F1 K0.25 V1`) | 0.2871 | 0.1762 | 0.2718 | 0.3850 | **0.2896** | **0.3850** |

*Interpretation*: At shipped COPacabana `K = 0.015`, both `unified_s5_s6` and micro-segmented `instantaneous_storage` stay below `~0.37 mm` max (`instantaneous_storage` avoids the `5 mm` `PlanConventionalMove` linear chord approximation because its `G1 H2` schedule issues explicit `20 mm` motor sub-commands over `~48.0 s` vs `24.0 s`). Under stressed radial flattening `K = 0.25`, `unified_s5_s6` stays completely invariant (`0.2896 mm` RMS, `0.3850 mm` max), while `instantaneous_storage` degrades `5.0x` to `0.9311 mm` RMS (`1.5775 mm` max) and `rigid_drum_flex` degrades `6.9x` to `3.5730 mm` RMS (`4.8873 mm` max).

---

## Reusable state architecture & numerical formulation

### Architecture overview

To prevent speculative kinematics evaluations, motion planning lookahead, interrupt cancellation, homing, and step generation from corrupting or diverging from drum history, all stateful physics share one lifecycle abstraction ([physics_state.h](../../../RRF/ReprapFirmware/src/Movement/Kinematics/physics_state.h), [spool_history.h](../../../RRF/ReprapFirmware/src/Movement/Kinematics/spool_history.h)):

1. **Read-only speculative evaluation (`preview`)**: `hp_spool_preview_enc` / `hp_spool_preview_rest` compute exact LIFO lookup/push outcomes without mutating state. Used by inverse kinematics probes, Flex `--mode-position` queries, Klipper `calc_position_from_coord` queries (`m->node.next == NULL`), and Forward kinematics (`spool_snapshot.hpp` reading frozen snapshot state via the `S5` token).
2. **Transition recording & executed/planned split (`RRF`)**: Every `DDA` carries a `44 B` `physicsTransition` (`hp_physics_move_transition`) record (`executedState` vs `plannedState` in `HangprinterKinematics`, synchronized via `DDARing::CommitExecutedMove` and `DDARing::RebuildPlannedState` on simulation exit `M37` or cancellation). Raw motor moves (`G1 H2`) advance `plannedState` via `PlanRawMotorMove`, while `M666` parameter changes preserve existing wound coils unless homed (`OnAxesHomed*`).
3. **Immutable main-thread timeline & lock-free stepgen (`Klipper`)**: `winch.py` + `kin_winch.c` compile an immutable time-indexed timeline (`timeline_times`, `timeline_spools`) on the main thread during `winch_flex_prepare_flush`, queried lock-free by background `itersolve` threads (`m->node.next != NULL`) via lock-free binary search over main-thread timeline knots (`5 mm` flush sub-steps) + read-only `hp_spool_preview_enc`, paired with `homing:homing_move_begin/end` checkpoint reconciliation and `klippy:shutdown` rollback.
4. **Standalone & calibration parity (`Flex`, `Fwd`, `Autocal`)**: Flex tracks sequential poses via `--trajectory` (`commit_pose`); Fwd reads frozen `S5` snapshots; Autocal `SpoolStack` adopts `max_coils = 256` and `closest_rho` merging aligned with Sim `SpoolEnd`.

### Study c: Numerically stable `(geom, deficit)`, float32 precision, capacity, and merge policies

Evaluated on a 20,000-step continuous oscillatory winding/unwinding waveform spanning 300+ tension levels (`0–180 N`) against exact `double256` (`HP_SPOOL_MAX_COILS = 256, double`):

| Configuration | RMS error vs `double256` (mm) | Max error vs `double256` (mm) | Final error (mm) | Notes |
|---|---:|---:|---:|---|
| `float256` (`(geom, deficit)`, `float`, cap `256`) | `2.19e-7` | `3.36e-7` | `1.86e-7` | Incremental `deficit = geom * (1 - rho)` avoids catastrophic cancellation |
| `float128` (`float`, cap `128`) | `0.000091` | `0.000799` | `0.000038` | `closest_rho` merge |
| `double64` (`double`, cap `64`) | `0.000502` | `0.004631` | `0.000063` | Identical merge error to `float64_rrf` (merge-limited, not float32-limited) |
| `float64_rrf` (`float`, cap `64`) | **`0.000502`** | **`0.004631`** | **`0.000063`** | **Production RRF embedded configuration (`4,432 B` total `physics_state`)** |
| `float32` (`float`, cap `32`) | `0.001478` | `0.008094` | `0.000243` | `closest_rho` merge |
| `float16` (`float`, cap `16`) | `0.005799` | `0.026469` | `0.006469` | `closest_rho` merge |
| `float8` (`float`, cap `8`) | `0.014067` | `0.076717` | `0.001813` | `closest_rho` merge |
| `naive_float256_geom_rest` (`(geom, rest)`, `float`, cap `256`) | **`0.051780`** | **`0.240953`** | `0.000223` | `2.36e5x` worse RMS than `float256 (geom, deficit)` |

Merge policy comparison at capacity `64`:

| Merge policy (`cap = 64`) | RMS error (mm) | Max error (mm) | Ratio vs `closest_rho` (RMS) |
|---|---:|---:|---:|
| `closest_rho` (adjacent pair minimizing `|Δρ|`) | **0.000502** | **0.004631** | `1.0x` |
| `newest` (top two coils) | 0.091411 | 0.276615 | `182.2x` |
| `oldest` (bottom two coils) | 0.094936 | 0.290869 | `189.2x` |

---

## Cross-layer parity, lab validation (`DaRUS-5171`), and computational cost

### Study d: Ideal Sim-to-Autocal parity and collector trace sensitivity

- **Ideal per-step parity (`Autocal SpoolStack` vs Rust `SpoolEnd`)**: **`1.86e-12 mm`** max error across the `451`-step oscillatory winding/unwinding trajectory (`spool_end_trajectory.mjs`); instantaneous compensation on the same trajectory errs by `0.9181 mm` RMS (`2.8400 mm` max).
- **Sampled encoder stride sensitivity**: striding at `5 / 15 / 30` physics steps without intermediate tension events causes `0.0909 / 0.4263 / 0.7726 mm` RMS error (`0.2494 / 0.7847 / 1.4556 mm` max).
- **Tension estimation noise sensitivity**: injecting Gaussian force noise `sigma = 0.5 / 1.0 / 2.0 N` induces `0.0103 / 0.0109 / 0.0269 mm` RMS (`0.0171 / 0.0182 / 0.0554 mm` max).

### Study e: `DaRUS-5171` compiled `spool_history.h` validation (indirect lab hardware evidence)

Replaying the empirical force-length lab data from `DaRUS-5171` through compiled `spool_history.h` (`double256` and RRF `float64_rrf`):

1. **Static compensation valid runs**:

| Rope | `EA` (N) | `K` (`mm²/N`) | Frozen `b0` (ppm) | Inst Frozen RMSE (ppm) | Inst Centered RMSE (ppm) | `double256` Frozen / Centered (ppm) | `float64_rrf` Frozen / Centered (ppm) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `LIROS_D-Pro` | 118,523 | 0.01499 | +1669.9 | 1155.81 | 1155.68 | **157.45 / 154.84** | **157.45 / 154.84** |
| `Trowis_VectranHT_T190PU` | 139,192 | 0.01493 | -6828.3 | 1133.95 | 1029.15 | **290.23 / 161.39** | **290.23 / 161.39** |
| `Trowis_PolyTropFOX` | 72,124 | 0.05485 | +1270.2 | 2445.54 | 2357.22 | **1043.29 / 980.50** | **1043.29 / 980.50** |

2. **Blind held-out `WC180/DP75` asymmetric cyclic wind (`114.0 N` mean) / unwind (`250.1 N` mean)**:
   - Measured drum length difference `|Δx_l| - |Δx_t| = +18.697 mm`, measured LSV ratio `= 1.002238`.
   - `instantaneous_baseline`: predicts `0.0 mm` drum difference (`-18.697 mm` err), `-2057.7 ppm` LSV error.
   - `double256`: predicts `+13.884 mm` drum difference (`-4.813 mm` err), **`-42.8 ppm`** LSV error.
   - `float64_rrf`: predicts `+13.897 mm` drum difference (`-4.800 mm` err), **`-41.5 ppm`** LSV error.

### Study f: Embedded memory and CPU cost

- **RRF (`HP_SPOOL_MAX_COILS = 64, float`, `HP_PHYSICS_MAX_AXES = 8`)**:
  - `hp_spool_axis_state`: `552 B`
  - `hp_physics_state` (`executedState` / `plannedState`): `4,432 B` each
  - `hp_physics_move_transition` per `DDA`: `44 B` (`sizeof(DDA) = 408 B`, `sizeof(HangprinterKinematics) = 9,904 B`)
  - Planning replay overhead in `DDARing`: `1.279 us` in validation run (`1.764 us` in `test_rrf_spool_history.py`)
- **Klipper (`hp4`, `HP_SPOOL_MAX_COILS = 256, double`, main-thread timeline + lock-free stepgen)**:
  - `hp_spool_axis_state`: `4,136 B` per axis
  - `winch_flex_prepare_flush` over `100` moves: `71.70 ms` total (`717.0 us/move`), vs `5,620.1 ms` total `steppersync` step generation (`~1.28%` of stepgen cost; stepgen queries execute via binary search over immutable `timeline_spools`).

---

## Alternatives considered, limitations, and falsifiability

### Alternatives considered & rejected
1. **Storing `(geom_mm, rest_mm)` in `float`**: Rejected because Study c shows `0.05178 mm` RMS / `0.24095 mm` max error from catastrophic subtraction cancellation near `rho ≈ 1`, whereas `(geom_mm, deficit_mm)` reduces error `2.36e5x` to `2.19e-7 mm` RMS.
2. **Oldest/newest eviction or merging on overflow**: Rejected because Study c shows `182.2x–189.2x` higher RMS error at `cap = 64` compared to `closest_rho`.
3. **Keeping S5/S6 instantaneous with a bounded exception**: Rejected because Study a/b/e show `> 0.77 mm` RMS (`1.68 mm` max) path hysteresis, up to `3.22 mm` lifecycle drift on unreset re-home, `0.931 mm` RMS (`1.577 mm` max) in closed-loop `K = 0.25` simulation, and `-2058 ppm` (`-18.7 mm`) failure on asymmetric `WC180/DP75` held-out drum replay.

### Limitations & open scope
- **No direct full-machine Hangprinter hardware validation yet**: `DaRUS-5171` validates Dyneema/Vectran storage physics on a dedicated drum test rig (`indirect` evidence); independent spool displacement + span tension measurements on a real Hangprinter remain open before closing physical validation (`Trowis_PolyTropFOX` TPU-jacketed line still leaves `~980.5 ppm` centered residual from viscoelastic jacket softening noted in `darus5171_ropes.rs`).
- **Mutual exclusion with buildup `Q` (A5) and default opt-in gates (A7)**: S5/S6 remain gated by flex + `K > 0` / `V = 1` with `Q = 0` until A5/A7 are resolved.
- **RRF `float64_rrf` merge ceiling**: Under sustained high-frequency winding oscillation exceeding `64` distinct `|Δρ| > 1e-6` levels without intermediate unwind, `closest_rho` merging introduces `~0.00050 mm` RMS (`0.00463 mm` max) bounded drift.

### What would change these conclusions (falsifiability)
- If a real Hangprinter instrumented with spool encoders and load cells executing asymmetric wind/unwind cycles exhibits residual spool-payout discrepancy larger than `~0.05 mm` after `K/V/S/T` are matched, S7–S10 (dynamic slip, rope-on-drum capstan friction, radial crushing) or frame/line viscoelasticity (L6/L7), rather than S5/S6 coil-stack state bugs, would be implicated.
- If MCU timing profiling on target 32-bit hardware (e.g. STM32H7 / SAM7E) shows `hp_physics_move_transition` `DDARing` replay exceeding step-ISR deadlines under worst-case queue lengths, `HP_SPOOL_MAX_COILS` can be lowered to `32` (`0.00148 mm` RMS) or `16` (`0.00580 mm` RMS) via `PhysicsStateConfig.h` without architectural changes.
