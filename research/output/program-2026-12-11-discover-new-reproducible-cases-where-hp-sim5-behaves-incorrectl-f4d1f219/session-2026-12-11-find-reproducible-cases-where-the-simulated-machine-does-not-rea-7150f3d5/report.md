# Firmware → simulator realisation and readback seams (RRF host build)

Checkout `hp-sim5-failhunt` at `01071e99`. Four new reproducible cases; each reproducer under `repro/` runs in < 5 s and prints PASS/FAIL (exit 1 on FAIL); outputs in `evidence/`. The program manager reran all five reproducers and they failed with the numbers below. Nothing was fixed.

## Method

`repro/_harness.mjs` is a small in-process copy of the production headless path in `scripts/autocal_headless.mjs`: RRF host simulator (`--server`, main-checkout build, same pinned commit) → `RrfHttpBridge` → `RrfCanPlayer` → `createExternalCommandController` → `RemoteSpoolSystem` → Rust native world. M569.3 is answered by the world's `EncoderComponent` through the same controller. The harness also reads simulator truth directly (motor target `commandedAngle − deltaAngle`, encoder angle, torque mode, effector pose). All cases use the HP3 scene, unlayered, `config_hp3.g` plus a one-line edit. `repro/_common.py` (from sibling f86e2a55) runs the RRF host build alone. The native addon was built in this worktree (`npm run build:native`, 27 s). The supervised research runtime was not used.

Warning: the main checkout's native addon is stale relative to its own sources; pointing `HP_SIM5_NATIVE_ENGINE` at it gives silently wrong physics (finding 4). All other results use the fresh worktree build.

## Finding 1 (high): a reversed driver makes force-mode pulls unwind the spool

`node repro/repro_s0_torque_sign_vs_steps.mjs`

With `M569 P4x.0 S0`, an `M569.4` pull unwinds the spool, while position moves and encoder replies ignore the setting.

| config | G1 Z20 → D count / D encoder | M569.4 T0:0:0:5 → torque | D encoder 0.5 s later | mover dz |
| --- | --- | --- | --- | --- |
| `M569 P43.0 S1` | −340 / −0.6672 rad (reply −38.23°) | −0.150 N·m | −0.143 rad (reels in) | +4.1 mm |
| `M569 P43.0 S0` | identical | +0.150 N·m | +19.49 rad (unwinds) | −585 mm (falls) |

Oracle (firmware source):
- Steps: RRF sends logical step counts over CAN; the remote board applies `M569 S`. The simulator stands in for the remote board and ignores S, so CAN rows and M114 counts are identical under S0 and S1.
- Torque: RRF negates torque only for a forwards driver (`ComputeODrive3TorqueFromForceInternal`), so S0 flips the T-row sign. The Duet 1HCL does the same (`torqueModeDirection = (GetDirectionValue == (T > 0))`).
- Encoder: RRF negates the M569.3 reading for S0 (`ReadODrive3Encoder`); the bridge replaces the firmware reply with simulator values without applying direction.
- On real hardware S0 acts consistently on all three channels of a motor. The simulator ignores it for steps and encoder but honours it for torque.

Scope: RRF path, any config with a reversed Hangprinter driver; no catalogue config uses S0. Novelty: not in catalog, topics, implementation map or tests; `force_observation.md` mentions polarity only for the torque conversion.

## Finding 2 (medium-high): leaving torque mode makes the motor jump to its stale step target

`node repro/repro_torque_exit_jump.mjs`

After `M569.4 … T0` the simulated motor jumps back toward its pre-torque step target, by up to half an electrical cycle (π/50 rad). Test: G28, G1 Z20, `M569.4 T…` on D for 1 s, then T0; measure D rotor motion over the next 1 s.

| motor | T (N) | hold target after T0 vs rotor | rotor jump after T0 |
| --- | --- | --- | --- |
| open loop | 3 / 5 / 10 / 20 | stale by 0.082 / 0.150 / 0.334 / 3.29 rad | −0.041 / +0.027 / −0.036 / +0.031 rad (up to 1.22 mm of line) |
| closed loop | 3 / 5 / 10 / 20 | stale by 0.075 / 0.123 / 0.297 / 1.50 rad | −0.049 / −0.002 / +0.048 / −0.008 rad (up to 1.48 mm) |
| control: target set to rotor before T0 | 3, 10 | 0 | 0.0008–0.0059 rad |

Oracle: two firmware sources say the drive holds where it is. RRF's ODrive path (`SetODrive3PosMode`) sends `MSG_SET_INPUT_POS = current encoder estimate` before switching to position control; the Duet 1HCL calls `ExitTorqueMode() → SetTargetToCurrentPosition()`. The host build only logs `T,<addr>,0`, and `setStepperPositionMode` (`hp-sim-3d/app/hangprinter_runtime.js`) only clears `torqueMode`. The open-loop detent, or the closed-loop servo offset quantised to whole cycles, then pulls the rotor to the nearest equivalent of the old target. The control rows show that rebasing the target removes the jump.

Impact (inferred from code, not measured in a calibration): production Autocal's `applyForceModeState('position')` sends `M569.4 … T0.0`, so each torque-to-position switch can add an uncommanded line change of up to ±1.9 mm at r = 30 mm. Novelty: not documented; implementation map M1–M3 entries do not mention it.

## Finding 3 (medium): microstepping (M350) is ignored by the simulator; RRF's steps/mm goes stale after M350

3a, simulator ignores M350: `node repro/repro_microstepping_ignored.mjs`

| config | M350 | D count for G1 Z20 | physical motor angle | sim motor target | mover rise |
| --- | --- | --- | --- | --- | --- |
| stock | 16 | −340 | −0.6676 rad | −0.6676 rad | 20.02 mm |
| `M350 X32 Y32 Z32 U32` after M584 | 32 | −679 | −0.6666 rad | −1.3332 rad (×2.000) | 39.93 mm |

Oracle: one step turns the motor 2π/(full steps × microsteps). RRF folds microstepping into steps/mm and tells the remote driver. The simulator always uses `STEP_ANGLE_RAD = 2π/(200·16)` (`integrations/rrf/rrfFirmwareModel.js`) and moves the mover twice as far. Klipper's config reader parses `microsteps` (`klipperMotorAddressConfig.js:132`) but nothing reads it (code reading only, not run).

3b, RRF readback inconsistency (also affects real hardware): `.venv/bin/python repro/repro_m350_after_m666_stale_steps_per_mm.py`

| sequence | M350 | M92 readback | counts after G1 X100 |
| --- | --- | --- | --- |
| stock | 16 | 16.977 steps/mm | [44, −1442, 1466, 45] |
| M350 X32 after config | 32 | 33.953 | [44, −1442, 1466, 45] (16× still used) |
| then an M666 that changes R | 32 | 33.953 | [88, −2884, 2932, 89] |

Hangprinter kinematics plans with cached `stepsPerMmAtOrigin`, refreshed only by an M666 geometry change. On hardware the line would move half as far; the simulator hides this because it also ignores M350.

Scope: catalogue configs all use 16× and J200. Novelty: no matches in catalog, topics, map or physics docs; tests hard-code 16×.

## Finding 4 (medium, research integrity): a stale native addon runs silently with zero cable forces

`node repro/repro_stale_native_addon_silent_zero_force.mjs [ADDON]` (default: main checkout's addon)

| addon | sources changed since build | mover z after 1 s | distal forces |
| --- | --- | --- | --- |
| main checkout `.physics-PLe59w` | node_bridge.c, abi.rs, engine.rs, lib.rs | −4.820 m (free fall) | all 0.000 N |
| this worktree, fresh build | none | 0.1000 m | 3 × 0.265 N = 0.795 N (mover weight) |

Oracle: a 0.081 kg mover in static equilibrium. An explicit addon path skips the staleness check by design, and no interface version check catches an incompatible addon, so it produces wrong physics instead of an error. Encoders and step targets still look normal; only forces and pose are wrong. The research prompt pattern of pointing at main-checkout builds exposes this; `HP_SIM5_RRF_BINARY` not checked. Caveat: the reproducer fails only while the main checkout's addon stays stale.

## Negative results (exact)

`node repro/negative_transport_and_readbacks.mjs` → PASS (17 s, 196,922 physics steps).

1. Step transport: 71 moves (random F600–F9000, 40 tiny reversing moves, fast reversals at F12000). After each move sim motor target = M114 Count × 2π/3200 within 8.4e-12 rad; no lost, duplicated or sign-flipped steps, no drift.
2. M569.3: reply = encoder angle minus S reference within 0.005°; `S` zeroes it; encoder-to-target lag at rest ≤ 0.001 rad.
3. M569.4: reply and applied torque = −|F|/U · R/1000 · L/H within 1e-6; T0 returns every motor to position mode.

Also correct: M569.3 in motor-shaft degrees; reply format `[a, b, ]` matches firmware; RRF waits for motion before replying.

Known or out of scope: firmware torque conversion uses nominal radius and ideal transmission (documented in `force_observation.md`); drivers 40.0 and 40.1 share a torque slot keyed by board address, as in real RRF's ODrive path.

## Limitations

HP3 unlayered only; no HP4, HP5, layered scenes or Klipper runs. Custom harness, not the supervised runtime, so collector and Autocal were not run end to end. RRF binary from the main checkout. Finding 2's jump size depends on step phase.

## Suggested follow-ups

1. Finding 2: count torque-to-position switches and their line jumps in a recorded Autocal collection to quantify calibration bias.
2. Finding 1: decide which hardware the simulator emulates for M569 S and apply direction consistently to steps, torque and encoder; add an S0 test.
3. Finding 3: pass microstepping and full steps per revolution from firmware config to the RRF and Klipper bridges; report 3b upstream (M350 does not refresh `stepsPerMmAtOrigin`).
4. Finding 4: add an interface version check between the JS engine and native addon; check `HP_SIM5_RRF_BINARY`; rebuild or flag the stale addon in the main checkout.
5. Repeat findings 1–3 on HP4, HP5 and the Klipper bridge.
