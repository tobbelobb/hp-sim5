# Klipper path, end to end: integration and command/readback seams

Checkout `01071e99`; Klipper fork `7119939e4` from the main checkout (its `c_helper.so` is newer than all chelper sources). Three new findings plus an end-to-end confirmation of sibling finding D3a. Reproducers in `repro/` run from this directory in < 5 s, print PASS/FAIL and exit 1 on FAIL; outputs in `evidence/`. The program manager reran all four reproducers; all failed as below. Nothing fixed.

## Method

The live Linux MCU could not run (no gpio chip, no sudo). Two stand-ins:

- `repro/_klippy.py` runs real Klippy in batch mode (as `scripts/compile_gcode.py` does) and captures Klippy's G-code replies (wrapping `GCodeDispatch.respond_raw`), the MCU `.serial` stream, and the exact `motion_report/dump_stepper` payloads the API socket would stream (`DumpStepper._process_batch` after Klippy's final flush).
- `repro/_klipper_paths.mjs` plays one job through both production transports: the live API path (`KlipperBucketedMotionCore.consumeStepperBatch({stepperName})`, as `klipperPacerWorker.flushBufferedApiMotion` calls it, with session rebasing) and the upload path (`KlipperMcuCommandPlayer` via its worker protocol).

Simulator checks use `createHeadlessWorld` and `createExternalCommandController` with this worktree's native addon. The klippy→bridge socket/WebSocket hop was not run live; it forwards `name` and `data` unchanged (`klipperTerminalBridge.js:429-441`).

## K1 (high): anchors 5–8 are lost on the live Klipper path; anchor 5 becomes the extruder

`node repro/repro_klipper_api_anchor5_becomes_extruder.mjs`

- Cause: `mapStepperNameToAxis` (`klipperMotionCore.js:50`) maps `stepper_<x>` to letter X. Klipper names anchors 5–8 `stepper_e`…`stepper_h`; the simulator's spools are `A B C D I J L O` and `E` is the extruder. The upload path maps by step pin (gpio12→I, …) and is correct.
- Evidence (one real Klippy `G1 Z30` job through both transports; anchors 1–4 agree to 1e-9 rad):

  | machine, stepper (Klipper steps) | expected | `.serial` upload | live API |
  | --- | --- | --- | --- |
  | HP5 `stepper_e` (−509) | spool I −0.9994 rad | I −0.9994 | I = 0; −5.329 mm of filament extruded |
  | COPacabana `stepper_e/f/g/h` (156/149/155/146) | I/J/L/O 0.306/0.293/0.304/0.287 rad | same | all 0; E +1.633 mm extruded; F, G, H not spools |

- Other channels on the same driver: `M569.3 P44.0` asks the simulator for axis `E`, gets `null`, replies `nan`. `M569.4 P44.0` becomes `SetTorqueMode axis:'E'`, silently dropped by `RemoteSpoolSystem`; spool I stays in position mode. Autocal raw moves (axis lists from `sweep_data_collection.mjs`): on HP5 and CubeCorners `G1 H2 V5` becomes `FORCE_MOVE STEPPER=extruder`; on CubeCorners `G1 H2 A5`/`B5` go to `stepper_a`/`stepper_b`, so anchors 7 and 8 move anchors 1 and 2.
- Oracle: Klipper's winch kinematics treats `stepper_e` as anchor 5 (`anchor_*`, `m569_address 44.0`); the upload path drives spool I from the same job; the RRF path maps CAN 44 / V to I; a move without an E word must not extrude.
- Scope: every catalogue machine with > 4 anchors on the live, terminal or Autocal Klipper path (HP5, HP5 pulley reduced, both CubeCorners variants, COPacabana). Compiled `.serial` uploads unaffected.
- Novelty: not in catalog, topics, implementation map or sibling reports; API-path tests use only `stepper_a`/`stepper_b`.

## K2 (medium-high): Klipper M569.4 applies mechanical advantage twice, giving 1/MA of RRF's torque

`.venv/bin/python repro/repro_klipper_m569_4_torque_divides_ma_twice.py` (repo venv)

| machine | driver (MA) | Klipper reply | RRF reply | ratio |
| --- | --- | --- | --- | --- |
| HP4 | 40/41/42.0 (MA 2) | −0.075 N·m | −0.150 N·m | 0.500 |
| HP4 | 43.0 (MA 4) | −0.01875 N·m | −0.075 N·m | 0.250 |
| HP5 pulley reduced | 40–43.0 (MA 2) / 44.0 (MA 4) | −0.075 / −0.01875 N·m | −0.150 / −0.075 N·m | 0.5 / 0.25 |
| HP5 (control) | all (MA 1) | −0.300001 N·m | −0.300000 N·m | 1.000 (PASS) |

- Cause: `hangprinter_m569._compute_torque_from_force` divides force by MA, then uses `rotation_distance/2π` as drum radius. Catalogue configs set `rotation_distance = 2πR/MA`, as the fork's `kin_winch.c` (`r0 = rotation_distance*ma/2π`) and `test_hp5_geometry.py` read it. Torque becomes F·R/MA².
- Oracle: `physics/force_observation.md` defines `M569.4 T` as force in N converted using "radius, gearing, reeving and driver polarity". RRF computes −F/U·R·L/H. The bridge passes Klipper torque unchanged into `SetTorqueMode`.
- Consequence (inferred, ideal static drum, not simulated): on HP4 under Klipper a 10 N request gives ≈ 5 N on A/B/C and ≈ 2.5 N on D; Klipper-run Autocal force-mode collections would be biased by the same factor.
- Novelty: not documented; every `test_hangprinter_m569.py` case uses MA = 1. Distinct code path from B4 (geared drum radius in `kin_winch.c`).

## K3 (medium): `dir_pin: !` gives opposite motion on the two Klipper transports; on the live path torque flips but steps do not

`node repro/repro_klipper_dir_invert_transport_disagree.mjs`

HP4 config, real Klippy, job `M569.4 P40.0 T10`, `M569.4 P40.0 T0`, `G1 Y30`:

| `stepper_a` dir_pin | logical steps | `.serial` A | live API A | M569.4 T10 torque |
| --- | --- | --- | --- | --- |
| `gpiochip1/gpio1` | 1008 | +1.97920 rad | +1.97920 rad | −0.075 N·m |
| `!gpiochip1/gpio1` | 1008 | −1.97920 rad | +1.97920 rad | +0.075 N·m |

- Cause: `.serial` carries the physical pin level (`dir = sdir ^ invert_sdir`, `stepcompress.c:422`) and the upload player honours it; `dump_stepper` counts are logical (`stepcompress.c:372`) so the API path ignores inversion; `hangprinter_m569` flips torque sign on `invert_dir`; the bridge's M569.3 reply ignores inversion (code reading).
- Oracle: in Klipper `!` inverts the direction signal, so with fixed wiring physical rotation reverses. One config and job must give one physical motion on every transport, and steps and torque must flip together on a transport.
- Scope and novelty: on the live path a force-mode pull acts against the reel-in step direction, the Klipper analogue of D1 on a separate code path. The disagreement between the two Klipper transports is new. Only configs with `!` on a winch `dir_pin`; no catalogue config has one.

## Confirmation of D3a: Klipper ignores `microsteps`

`node repro/repro_klipper_microsteps_ignored.mjs`: with `microsteps: 32` on stepper A, Klippy emits 2016 steps instead of 1008; both transports turn spool A 3.95841 rad instead of 1.97920 (×2.000) because the step angle is fixed at 2π/3200. Oracle: Klipper's `step_dist = rotation_distance/(full_steps·microsteps)`.

## Negative results (held)

- Step transport, anchors 1–4: HP5 and COPacabana `G1 Z30` and HP4 `G1 Y30` give identical final angles on both transports, equal to logical steps × 2π/3200 within 1e-9 rad.
- `start_mcu_position` rebasing reproduces step totals exactly (single-batch jobs only).
- Idle gaps: 2 s and 20 s dwells preserved on the upload path (jobs end at 3.48 s and 21.48 s, matching Klipper's last step time). Bucket smoothing spreads the first post-dwell step over the gap, ≤ 1 step (0.46 steps, 0.0009 rad mid-dwell); harmless (`scratch/gap.mjs`).
- M569.4 with MA = 1 matches RRF within 1e-6 relative (difference from 188.496 vs 2π·30 in configs). Reply format matches RRF; T0 selects position mode.

## Limitations

Live MCU never ran; API payloads come from Klippy's `DumpStepper` at exit, so multi-batch streaming and timing were not exercised. Socket hop checked by code reading. K2 consequence inferred, not simulated. Encoder readback tested only for K1 mapping, code-read for K3. Not tested: homing/zeroing, flex/buildup over the API path, Klipper `M666`/`WINCH_RESET_SPOOL_HISTORY`, `FORCE_MOVE DISTANCE` units vs RRF `G1 H2`.

## Suggested follow-ups

1. K1: map steppers to simulator axes by config order or step pin, not name letter; map Autocal `G1 H2` letters by anchor index; add a live-path HP5 test.
2. K2: settle that `rotation_distance` includes MA and remove one MA factor; add MA ≠ 1 tests against RRF replies.
3. K3: apply `invert_dir` to API step counts and M569.3 replies, or stop honouring it in the upload player.
4. Check that `FORCE_MOVE DISTANCE` uses the same mm as RRF `G1 H2` when MA > 1.
