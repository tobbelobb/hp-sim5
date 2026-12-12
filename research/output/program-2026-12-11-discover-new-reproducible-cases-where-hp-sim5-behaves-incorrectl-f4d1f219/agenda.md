# Discover new, reproducible cases where hp-sim5 behaves incorrectly

Base: PR #203 head `01071e99` (merged to main 2026-12-11). Worktree `../hp-sim5-failhunt`, branch `research/sim-failure-hunt`.
Rules: do not fix; each finding has the smallest reproducer, an authoritative oracle, quantitative evidence and a novelty check against the catalog, topic notes, implementation map and tests.

## Status: stopped after two rounds (six investigations)

Every reproducer below was rerun by the program manager and failed with the reported numbers. Paths are relative to each session directory. Run Python reproducers with the repository `.venv/bin/python`. Firmware-backed reproducers read RRF/Klipper sources and builds from the main checkout (`HP_SIM5_FW_ROOT`), because this worktree has no firmware submodules.

| Area | Session | Findings |
| --- | --- | --- |
| A. Solver physical invariants | `session-…-0200df0d` | 2 |
| B. Kinematics/flex parity RRF / Klipper / references | `session-…-f86e2a55` | 7 |
| C. Autocal at PR #203 (boundary, replay, winding, application) | `session-…-2cb3f524` | 2 (boundary held) |
| D. RRF → simulator realisation and readbacks | `session-…-7150f3d5` | 4 |
| E. Klipper path end to end | `session-…-2dd3ac02` | 3 + confirmation of D3a |
| F. Declared machine definitions consistency | `session-…-16d2f606` | 3 |

## Fixes in PR #204

The six high-severity findings and K3 were fixed after the program stopped. All seven reproducers now print PASS (manager rerun; firmware from this branch via `HP_SIM5_FW_ROOT`). All other findings remain open.

| Finding | Fix | Commit |
| --- | --- | --- |
| K1 | Klipper `stepper_a…h` map by anchor index to spools A B C D I J L O for steps, M569.3, M569.4, mechanical advantage and Autocal `G1 H2` letters | `455c3e70` |
| B1 | RRF forward-transform failure keeps the last known Cartesian position and unhomes the axes wherever a position is installed from motor steps (standstill, raw moves, pause/stop/power-fail, hold/jog, probing, heightmap, M666 flex, EndSimulation). Cartesian moves are refused until G28/G92. M37 simulation clears and restores only its virtual homed state | RRF `095653eae`, `d14534f16`, bumps `e0f72c96`, `941127f4` |
| B2 | RRF M666 parses into local copies and applies only a fully valid command | RRF `419849fc6`, bump `e0f72c96` |
| C1 | One `RRF_ANCHOR_LETTERS = ABCDIJLO` source for Autocal and plotting tools; > 8 anchors raise | `a4fe0236` |
| D1 | RRF `M569 S` applied to simulated CAN steps and M569.3 replies; torque unchanged. The host firmware now writes each remote driver's direction into the capture (`D,<driver>,<1\|0>,<tick>`, at each command start and on every `M569 S`), and a move uses the direction in force when it starts, so changes inside macros play in time order. Each live reply is the sole authority for its own directions, and recordings read their direction rows the same way as live replies, so a change also reaches queued moves that start after it. Missing directions are errors, never guessed. HTTP captures now also wait for macros to finish (before, `M98` replied before its macro's motion and lost it) | `d67811cb`, `40acf5b9`, `739eb751` |
| K3 | Klipper `dir_pin: !` applied to live API batches and M569.3 replies in the terminal bridge. The reproducer now sends the real Klipper batches through the production terminal bridge and prints PASS (FAIL with the fix disabled) | `6d796608`, `40acf5b9` |
| F1 | Layered slideprinter Klipper `rotation_distance` 246.203475 (2π·39.1845), extruder moved off spool I's pin, streams regenerated, catalogue-wide RRF/Klipper spool-scale test | `205b2ab4` |

Notes: `M114` after a raw `G1 H2` move reports motor millimetres in the hp4 `U` axis whether or not the transform succeeds; kinematics ignore `U`, so this was left alone. The B1 reproducer's final check now moves relative to the reported position and counts a refused move as a pass. With S0 on a machine wired for S1, the D1 reproducer's S0 row now shows all channels reversing together (mover falls 561 mm); only the sign agreement is meaningful.

## Findings, most severe first

High:
- E-K1: live Klipper path maps `stepper_e…h` by letter; anchor 5 drives the extruder (HP5 `G1 Z30` extrudes 5.3 mm, spool I still); anchors 7–8 hit anchors 1–2 on CubeCorners. `repro/repro_klipper_api_anchor5_becomes_extruder.mjs`
- B1: RRF reports motor mm as X/Y/Z after a failed forward transform; next 0.1 mm move commands up to 227 mm of line. `repro/repro_fk_failure_reports_motor_mm.py`
- B2: RRF M666 rejected for wrong value count partially applies (−47 mm of line on A); config typos boot an unrequested machine. `repro/repro_m666_rejected_array_applied_later.py`
- C1: Autocal writes cube-corner anchors as `…J K L` (RRF uses `…J L O`); stock geometry can never be applied, shifted cases switch kinematics or partially apply with no rollback. `repro/repro_cubecorners_m669_labels.py`
- D1: simulator ignores RRF `M569 S0` for steps and encoder but honours it for torque; a pull unwinds the spool (mover falls 585 mm). `repro/repro_s0_torque_sign_vs_steps.mjs`
- F1: layered slideprinter Klipper config uses a 30 mm drum vs ≈ 39 mm in RRF and the scene; Klipper moves overshoot 31 %. `repro/repro_slideprinter_layered_klipper_radius.py`

Medium-high / medium:
- E-K2: Klipper `M569.4` divides by mechanical advantage twice (0.5× torque at MA 2, 0.25× at MA 4 vs RRF). `repro/repro_klipper_m569_4_torque_divides_ma_twice.py`
- D2: leaving torque mode makes the simulated motor jump to its stale step target (up to ≈ 1.5 mm of line; firmware rebases to current). `repro/repro_torque_exit_jump.mjs`
- B3: Autocal's per-anchor `Q a:b:c:d` export silently truncated by RRF to Q[0] (up to 3.07 mm of line); no rollback. `repro/repro_autocal_per_anchor_q_export.py`
- D3: simulator ignores microstepping on RRF (D3a) and Klipper (E confirmation), ×2 motion at 32×; RRF steps/mm stale after M350 until an M666 geometry change (D3b, also on hardware). `repro/repro_microstepping_ignored.mjs`, `repro/repro_m350_after_m666_stale_steps_per_mm.py`, E `repro/repro_klipper_microsteps_ignored.mjs`
- D4: an incompatible native addon runs silently with zero cable forces (no ABI version check); the main checkout's addon is currently stale. `repro/repro_stale_native_addon_silent_zero_force.mjs`
- E-K3: Klipper `dir_pin: !` reverses motion on the upload transport but not the live API path; torque flips, steps don't. `repro/repro_klipper_dir_invert_transport_disagree.mjs`
- A1: > 64 constraint rows on a light body fail the first step (`Unconverged`) at production stiffness; worn HP5r reaches 44 rows. `repro/rust/src/bin/repro_dense_limit_cliff.rs`
- B6: RRF default tables cover 5 of 8 anchors. `repro/repro_rrf_defaults_anchors_6_to_8.py`
- C2: collector divides mm/deg by M666 O; RRF and Autocal's Python models don't (×0.5 at O=2; latent). `repro/repro_lines_per_spool_encoder_scale.py`

Low / latent:
- B4: Klipper drum radius 12.75× too small on geared winches unless `gear_ratio` is used. `repro/repro_klipper_geared_spool_radius.py`
- B5: RRF default 1500 mm print radius rejects 1.2–6.6 % of reachable volume. `repro/repro_rrf_default_print_radius_workspace.py`
- B7: RRF M666 accepts meaningless values (negative R, H0, W−1, …). `repro/repro_m666_invalid_values_accepted.py`
- F2: Klipper batch compile fails for 4 of 21 catalogued machines (placeholder pins). `repro/repro_klipper_compile_placeholder_pins.py`
- F3: Autocal `--find-radii` without `--rrf-config` crashes for HP5, HP5r, COPacabana. `repro/repro_autocal_find_radii_swaps_machine.py`
- A2: static tension/pose bias ∝ g·dt² (≈ 2e-5 relative at 2 ms). `repro/rust/src/bin/repro_static_tension_bias.rs`

## What held

Native vs Wasm solver parity (1.9e-13 m); mirror/handedness symmetry; passivity without damping; RRF vs Klipper full force-solver parity (≤ 0.52 steps); RRF IK→FK round trip; RRF step transport to the simulator (8.4e-12 rad over 71 moves) and M569.3/M569.4 readbacks; Klipper step transport for anchors 1–4; scene vs RRF geometry at large moves (≤ 0.14 mm); the PR #203 observation boundary (projection, relabelling, resume, simulator-only acquisition).

## Patterns

1. Parameter ingress and failure paths in firmware (M666, M669, forward-transform failure) are the richest seam; command errors often leave partial live state and nothing rolls back.
2. Conventions defined in one place and re-derived elsewhere drift: anchor letters (C1, K1), MA inside `rotation_distance` (B4, K2), O (C2), microsteps (D3), direction (D1, K3).
3. Several defects are latent only because every shipped config uses the default (S1, 16×, O=1, MA=1 on Klipper torque tests, ≤ 4 anchors in API tests). Tests with non-default values would expose them.
4. The solver core is robust in the tested regimes; its findings are edge cases.

## Not investigated (candidate next round)

Browser app (hp-sim-3d) vs headless physics; rigid-body/6-DOF effectors and layered spools under the energy/handedness probes; speed feasibility of firmware M203 limits in the simulator (F follow-up 4); D2's bias in a recorded Autocal collection; closed-loop cube-corner Autocal; homing/zeroing and Klipper `M666`/`WINCH_RESET_SPOOL_HISTORY`.

## Decision

Stopped. Two rounds produced 21 distinct verified findings across all seams tried. A third round is worthwhile only if the human wants coverage of the areas above. Fixes are out of scope for this program.
