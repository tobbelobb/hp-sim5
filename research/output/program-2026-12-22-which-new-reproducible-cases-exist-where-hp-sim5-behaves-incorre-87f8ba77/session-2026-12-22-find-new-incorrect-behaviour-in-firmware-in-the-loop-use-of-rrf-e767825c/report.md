# Running the RRF and Klipper forks with the simulator: lost motion, lost time and broken jobs

> Reviewed. Where they differ, [review 2](../reviews/review-2/review.md) and the [program agenda](../agenda.md) supersede the severities and wording below. Case 6 is not a physics defect: only a recorded filament total is high, not the simulated bead.

Revision `7b74650ba13bccd769d1b63d4c09507c8ebb9aec` (RepRapFirmware `d14534f16`, Klipper `5c4091083`). Nothing was fixed and no tracked file changed.

Nine new reproducible cases. Most sit at one boundary: how firmware output is captured and handed to the simulator. Planner and kinematics agreed between RRF and Klipper in everything I tried.

**Build note.** `RRF/build/rrf_simulator` (15 Dec 20:09) was older than eight host source files, so I refreshed it once with `scripts/build_test_artifacts.py rrf`. New SHA-256 `44e53d36…`, old `717d82c1…`. All results use the new build and the existing native addon.

Run every command from the repository root, after `S=$(ls -d research/output/program-2026-12-22*/session-*e767825c)`. Each reproducer prints PASS/FAIL, exits 1 while the defect exists, and has passing controls. Captured output is in `evidence/`. The shared helpers `_live.mjs` and `_files.py` only start the firmware and call production code. Reproducers use the HP4 unless stated.

| # | Severity | Case | Size |
| --- | --- | --- | --- |
| 1 | High | A long live RRF command moves the firmware but not the simulator | nozzle 800 mm off, 30 mm of filament missing |
| 2 | High | Klipper print files lose 85.9 s per long idle | plastic laid 85.9 s early |
| 3 | High | A live RRF SD print (`M32`) is not shown | whole job lost |
| 4 | Medium-high | Klipper jobs with `M666 F0` or `WINCH_RESET_SPOOL_HISTORY` after a move fail to compile | job lost, sometimes a hang |
| 5 | Medium-high | A torque pulse in an RRF macro has zero length and comes too early | 0 s instead of 0.5–2 s |
| 6 | Medium | Every retraction adds plastic | Benchy +4.2 % |
| 7 | Medium | Any RRF expression crashes the host firmware | process aborts |
| 8 | Medium-low | A live `G4` takes no simulated time | 0 s instead of 5 s |
| 9 | Low | Klipper compile skips arcs and reports success | whole arc missing |

## 1. A long live RRF command moves the firmware but not the simulator (high)

`node $S/repro/repro_live_long_move_lost.mjs` (3 s)

**Trigger.** In `rrf_terminal.mjs`, one G-code whose motion capture exceeds about 393 kB. On HP4, `G1 X400 F3000 E30` from X-400 is enough. A 270° arc of radius 200 mm and a macro with eight 200 mm moves also failed.

| Same path from X-400 to X400 | RRF `M114` | Simulated nozzle | Filament |
| --- | --- | --- | --- |
| two 400 mm lines (control) | X400 | X400.02 | 30.0 mm |
| one 800 mm line | X400 | X-399.92 | 0.0 mm |

`evidence/reply_size_scan.txt` (from `_reply_size_scan.mjs`) shows the cliff. A 650 mm line declares and delivers 378,393 bytes. A 700 mm line declares 408,893 bytes and delivers 393,046, as do all longer ones. The limit falls with more anchors, and with slower moves until segments reach their 0.5 mm minimum.

**Oracle.** RRF's own `M114`, and the same path sent as two lines.

**Cause.** `HttpResponder.cpp:1518-1530` declares the full reply length, then copies the reply into output buffers that hold 384 of 400 × 1024 bytes (`Configuration.h:179-180`, 16 reserved). The overflow is dropped. The bridge's fetch then fails with `terminated`, before any motion is played (`rrfHttpBridge.js:69-81`). The terminal prints that word, but the motion session records no fault, so the next command is accepted and the offset stays. A second limit waits behind this one: `CanCapture.cpp:34,93` silently drops the oldest rows beyond 10,000.

## 2. Klipper print files lose 85.9 s per long idle (high)

`.venv/bin/python $S/repro/repro_klipper_file_idle_wrap.py`

**Trigger.** Compile with `--firmware klipper` and upload. Any stepper that idles over 85.9 s loses 2³² clock ticks (50 MHz) per wrap. A pause does it, and so does a long travel, where only the extruder idles.

| Idle | Dwell job, Klipper (RRF) | Travel, then a 2 s printed line: extrusion starts before job end by |
| --- | --- | --- |
| 80 s | 82.96 s (82.75 s) | 2.01 s, correct |
| 95 s | 12.06 s (97.75 s) | 87.91 s |
| 200 s | 31.16 s (202.75 s) | 173.81 s |

In the travel job the 20 mm of filament comes out during the travel, and the printed line stays empty. The extruder stays offset for the rest of the job.

**Oracle.** The commanded times, RRF's file of the same job, and Klipper's MCU code: `stepper_load_next` adds the 32-bit interval to a wrapping clock, so real steppers do wait.

**Cause.** `stepcompress.c:403` stores the long gap in a `uint32_t`. `klipperMcuCommandPlayer.js:169-198` adds it to an unbounded clock and never restores the lost wraps. The live path is not affected: it uses absolute times.

**Novelty.** The earlier Klipper session checked dwells of 2 s and 20 s only.

## 3. A live RRF SD print is not shown (high)

`node $S/repro/repro_live_sd_print_motion_lost.mjs` (7 s)

**Trigger.** Start a file with `M32` in the RRF terminal and wait 3 s before the next command.

| 10 mm extrusion job ending at X50 Y50 | RRF `M114` | Simulated nozzle | Filament |
| --- | --- | --- | --- |
| as a macro, `M98` (control) | X50.00 Y50.00 | X50.01 Y49.88 | 10 mm |
| `M32` | X50.00 Y50.01 | X0.00 Y0.00 | 0 mm |

If another command follows sooner, only part of the job is lost. In scouting runs, `M32`, `M25`, `M24` also left the simulator at mid-job while RRF had finished.

**Oracle.** RRF's `M114` and the macro control.

**Cause.** `GCodeInjector.cpp:69-101` captures motion only between accepting an HTTP command and its reply. `M32` replies at once, and SD print motion made after that is not recorded. No message says so.

## 4. Klipper jobs with `M666 F0` or `WINCH_RESET_SPOOL_HISTORY` after a move fail to compile (medium-high)

`.venv/bin/python $S/repro/repro_klipper_winch_commands_break_job.py`

**Trigger.** Either command anywhere after a move that left the origin, in a job for `compile_gcode.py --firmware klipper`.

| Job | Result |
| --- | --- |
| command before any move; `M400` between moves; `M666 F0` in RRF | exit 0 |
| either command after 1 mm, after 50 mm, or after 50 mm and `G4 P2000` (HP4) | exit 1, `stepcompress … i=0 c=13 … Invalid sequence` |
| either command after 50 mm (HP5) | exit 1 |
| `WINCH_RESET_SPOOL_HISTORY` after Z50 then X100 (HP4) | same error, then still running after 10 s |

HP3 and COPacabana also failed with the reset command in scouting runs.

**Oracle.** Both commands are documented for a machine at standstill, and the RRF fork compiles the same `M666 F0` job.

**Cause.** Both handlers call `toolhead.wait_moves()` (`winch.py:611` and in `cmd_M666`). In batch mode this returns at once (`toolhead.py:427`), before the previous move's steps are generated. The flex state then changes under those steps. In a scratch wrapper, calling `flush_step_generation()` first made one 50 mm job per command compile.

**Limits.** Batch mode only. I expect live Klipper to wait properly, but did not run it.

## 5. A torque pulse in an RRF macro has zero length and comes too early (medium-high)

`node $S/repro/repro_macro_torque_pulse_collapses.mjs`

**Trigger.** A macro that moves A, moves B, waits (`M400`), then runs `M569.4 P40.0 T0.05`, `G4`, `M569.4 P40.0 T0`.

| `G4` | Gap between surrounding moves (control) | Torque pulse in the simulator | Torque start relative to the end of the B move |
| --- | --- | --- | --- |
| 500 ms | 0.55 s | 0.000 s | -0.558 s |
| 1000 ms | 1.05 s | 0.000 s | -0.558 s |
| 2000 ms | 2.05 s | 0.000 s | -0.558 s |

On and off land in the same physics step, so the pull does nothing.

**Oracle.** `G4` holds the state for its duration, and `M400` finishes earlier moves first.

**Cause.** Torque rows carry no time (`CanCapture.cpp:186-192`), unlike direction rows. `rrfCanPlayer.js:266-276` puts them in the next bucket to emit. That bucket is held back at the end of the A move by an axis that has gone idle (`_readyBucketThreshold`, lines 182-194).

**Limits.** Sent as separate live commands, the torque starts after the move, but the pulse is still one step long because of case 8.

## 6. Every retraction adds plastic (medium)

`node $S/repro/repro_retraction_prime_deposited.mjs` (35 s CPU)

**Trigger.** Any sliced print with retraction, including the bundled Benchy.

| Job | Deposited | Net filament |
| --- | --- | --- |
| no retraction (control) | 4.0 mm | 4.0 mm |
| 5 × 2 mm | 14.0 mm | 4.0 mm |
| 10 × 2 mm | 24.0 mm | 4.0 mm |
| 10 × 4 mm | 44.0 mm | 4.0 mm |
| bundled HP4 Benchy | 263,015 mm | 252,430 mm (+4.2 %) |

The excess is retraction count × length, laid where each prime happens.

**Oracle.** Conservation of filament: what has left the nozzle is the running maximum of net E.

**Cause.** `remoteSpoolSystem.js:464` handles only positive E and keeps no retracted amount.

**Limits.** A comment in `inspectionToolsController.js:86` and a test count primes in the reference path on purpose, so the quality score hides the error. I found no document that accepts it as a limit of the deposited bead. The Benchy row sums the command stream that this code deposits; it is not a full simulated print.

## 7. Any RRF expression crashes the host firmware (medium)

`.venv/bin/python $S/repro/repro_rrf_expressions_crash.py`

**Trigger.** `G1 X{1+2}`, `if`, `while`, `var` or `echo` in a job.

`G1 X3` exits 0 with 12 motion rows. The first four abort (signal 6, `Software reset requested: 256`), and `echo` segfaults (signal 11). None produced any motion rows.

**Oracle.** RepRapFirmware 3 supports these expressions, and a bad line should give an error rather than end the process.

**Cause.** For the aborts, `RRF/host/include/Core.h:125` returns a null stack pointer, so `ExpressionParser::CheckStack` always sees an overflow and resets. The `echo` segfault is probably related, but I did not trace it. `M291` also segfaulted in scouting.

**Limits.** I tested file jobs only. The live server runs the same parser. The null pointer was already there at `480cfc3e`.

## 8. A live `G4` takes no simulated time (medium-low)

`node $S/repro/repro_live_dwell_dropped.mjs`

| `G4` | Added time in a macro (control) | Added time as a live command |
| --- | --- | --- |
| 0 | 0.058 s | 0.000 s |
| 1000 ms | 1.058 s | 0.000 s |
| 5000 ms | 5.058 s | 0.000 s |

**Trigger.** Typing or piping `G1`, `G4`, `G1` into the RRF terminal. The moves run back to back, so a dwell meant for settling does nothing. The host firmware also returns from `G4` almost at once in wall time.

**Oracle.** `G4`'s documented meaning, and macro playback of the same lines.

**Cause.** A `G4` reply has no motion rows, and `rrfCanPlayer.js:217-221` starts each reply at the next bucket, so time between replies is discarded.

## 9. Klipper compile skips arcs and reports success (low)

`.venv/bin/python $S/repro/repro_klipper_compile_drops_arcs.py`

A half circle of radius 100 mm with 10 mm of filament adds 6.30 s and 10.0 mm in RRF, and in Klipper when written as 180 `G1` lines. As `G2` in Klipper it adds 0.00 s and 0.0 mm, yet `compile_gcode.py` exits 0 and prints "Wrote …". The log contains `Unknown command:"G2"`.

**Cause.** The HP4 Klipper config has no `[gcode_arcs]` section, and `compile_klipper` (`compile_gcode.py:59-63`) does not check for rejected commands. Real Klipper with this config also refuses arcs, so the defect is the success report. The upload guide mentions arcs only for the reference path. `M25`, `M0` and `PAUSE` are skipped the same way, and an `M569.4` job also exits 0.

## Novelty

I compared all nine with the 21 findings of 2026-12-11, and searched the implementation map, `OSSIFICATION.md`, `research/topics`, the work packages and related tests by keyword. None matched. Case 5 is separate from D1 (direction) and D2 (leaving torque mode).

## Checked and not reported

- **`G92` at an offset position:** RRF and Klipper end at different motor angles. RRF redefines the machine position and Klipper only shifts G-code coordinates, so this is firmware behaviour.
- **Klipper `G4 S1` ignored:** Klipper only documents `P`.
- **Cold nozzle:** RRF compiles a job without E if nothing heats the tool, and prints a warning.
- **`M140 S60` stops an RRF compile:** the machine has no bed heater, and the error is clear.
- **RRF `M569.4` in a file job:** the `.can` conversion failed on the torque row, so the compile exits nonzero.
- **`M25`, `M226`, `M600` in an RRF file:** the job was still paused when I stopped it at 15 s. The host's print timeout is 30 min.
- **Klipper compile fails on four slideprinter machines:** placeholder pins, already F2.
- **Layered cube corners:** the nozzle ended up to 4 mm off. Both firmwares gave nearly the same angles, so I left it to the physics session.

## What held

- RRF and Klipper final motor angles agreed within one microstep (0.00196 rad) on all 19 catalogue entries where both compile.
- File and live RRF playback gave the same final angles, filament and duration (within 4 ms) for lines up to 1600 mm at F12000.
- `G91`, `M82`/`M83`, `G92 E0`, `M220`, `M221`, Z hops, `G28` and `G28 X` agreed between the firmwares. RRF arcs, `G20`, `G10`/`G11` and tool and workplace offsets gave plausible end points.
- Five loops of a 200 mm square returned to the same motor angles, with and without line layering. The simulated nozzle returned within 0.1 mm.

## Not covered

- Live Klipper with a running MCU, so nothing here tests its bridge end to end.
- The browser itself: I used the production players and the headless world, not a page.
- Speed limits beyond one 500 mm/s request, which both firmwares slowed similarly. I did not check the path during the move.
- `M906`, `M92` and `M669` mid-print, zeroing under load, a second file in the browser, and poses near the workspace edge.
- Spool history across pause and resume, beyond the losses in case 3.
