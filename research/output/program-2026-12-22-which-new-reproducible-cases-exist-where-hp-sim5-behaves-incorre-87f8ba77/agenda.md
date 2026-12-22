# New cases where hp-sim5 behaves incorrectly (second failure hunt)

Revision under test: `7b74650b`. Rules for researchers: [brief.md](brief.md). Nothing was fixed.

Follows the [2026-12-11 hunt](../program-2026-12-11-discover-new-reproducible-cases-where-hp-sim5-behaves-incorrectl-f4d1f219/agenda.md) (21 findings) and covers the areas it left out, plus code added since.

## Status: stopped after one investigation per area and two reviews

20 new findings. The manager reran every reproducer: each failed as reported and its controls passed. Two fresh reviewers tried to refute them and refuted none of the 20; they moved a 21st candidate (C6) to a documentation gap. Severity and wording below include their corrections. All evidence is from simulation and host firmware; none is from hardware.

| Area | Session | Findings | Review |
| --- | --- | --- | --- |
| A. Browser app | `session-…-51986402` | 6 | [1](reviews/review-1/review.md) |
| B. Engine physics | `session-…-2ed706e5` | 4 | [1](reviews/review-1/review.md) |
| C. Firmware in the loop | `session-…-e767825c` | 8, and 1 documentation gap | [2](reviews/review-2/review.md) |
| D. Autocal joint closure | `session-…-fc2cef9c` | 2, and 1 known defect still open | [1](reviews/review-1/review.md) |

Reproducer paths are relative to each session directory. Run from the repository root with `node` or `.venv/bin/python`; exit code 1 means the defect is present.

## Findings, most severe first

High:
- **B1.** With line layering (on by default in the app), a spool's stored line drifts from its drum angle, then snaps back about 1 mm in one step. HP5 pose error reaches 1.70 mm over 160 identical circles; 0.0000 mm without layering. In the shipped HP4 logo print the position error against a corrected engine is 0.27 mm median and 1.44 mm maximum (1 s averages, review 1). Cause proved by a scratch fix. `repro/layered_spool_drift.mjs`

Medium-high:
- **C1.** A live RRF reply over 393,216 bytes (384 x 1024, headers included) moves the firmware but not the simulator. An 800 mm extruding HP4 line leaves the nozzle at X-400 while M114 says X400. Needs a hot nozzle (`M109 S200`). The terminal prints `terminated`, then accepts the next command and keeps the offset. Cause proved. `repro/repro_live_long_move_lost.mjs`
- **C2.** Klipper print files lose 85.899 s (2^32 ticks at 50 MHz) each time a stepper idles that long; after a 95 s travel, extrusion starts 86 s early. Silent. Shipped jobs never go more than 6.9 s without extruding. `repro/repro_klipper_file_idle_wrap.py`

Medium:
- **A1.** Finish ASAP returns to the old speed after 10 min of wall time with only a console warning. The print is kept and continues. Benchy (3.90 h simulated) would be roughly 30-55 % done on this machine (extrapolated; the clock was advanced, not waited out). `repro/repro_finish_asap_gives_up.mjs`
- **A2.** One press on the machine while a replay is recorded silently truncates it: 0.92 s kept of 90.17 s. `repro/repro_replay_truncated_by_click.mjs`
- **D1.** `--no-collect` replay of an HP3 recording with `--machine-type hangprinter_5` exits 0, moves HP5 anchor D by 2983 mm and sends M500. Using the recorded type is deliberate; the defect is that this disables the later guard and is named only in the log file. With shipped configs the wrong anchors go away at a restart (see D2). `repro/repro_wrong_machine_type_applied.py`
- **D2.** Autocal reports a permanent save and drops RRF's warning, but no shipped RRF config runs M501, so the anchors are not loaded after a restart. Sending M501 restores them. The 120 mm in the test comes from the recording and is not a typical size. `repro/repro_saved_anchors_lost_on_restart.py`
- **A4.** Zoom, pan or resize erases the Position Trace; orbit does not. Likely an oversight; no document promises otherwise. `repro/repro_zoom_erases_trace.mjs`
- **C3.** Live RRF SD prints (`M32`, or `M23` + `M24`) run in firmware but do not reach the simulator, with no message. Undocumented route. `repro/repro_live_sd_print_motion_lost.mjs`
- **C4.** Klipper compile fails after `M666 F0`, `M666 F1` following `F0`, or `WINCH_RESET_SPOOL_HISTORY`, once a move has been made; one job hung. Cause proved. `repro/repro_klipper_winch_commands_break_job.py`
- **C5.** A 0.5-2 s torque pulse in an RRF macro lasts 0 s. It also starts early if an axis went idle before the last move. `rrfCanPlayer.test.js:171` requires untimed torque rows to attach to the next step. `repro/repro_macro_torque_pulse_collapses.mjs`

Medium-low:
- **B2.** Bed friction is too weak in slow sliding under load (0.35 N, expected 2.30 N at 10 mm/s and 11.5 N) and cannot hold a still nozzle. The README documents the cap but not these consequences; the paper it cites has a separate static-friction step. About 99 % of contact steps in the shipped Squares print are fast and lightly loaded, where friction is mostly correct. `repro/bed_friction_no_stick.mjs`
- **B3.** While a frame corner is loaded, an airborne nozzle loses 49-99 % of its kinetic energy in 2 ms. An ordinary corner drag reaches it: on HP3 the nozzle rises 4.7 mm, against 20.1 mm with a scratch fix. Cause proved. **Already fixed on main by PR #239** (reproducer passes at `2817abe5`). `repro/airborne_nozzle_brake.mjs`
- **A3.** After a print has finished, dragging inside its replay unpauses and pulls the hidden live machine (about 170 mm, temporary). A machine the user had paused is left running after Exit replay. `repro/repro_replay_press_runs_live_machine.mjs`
- **C7.** RRF expressions crash the host firmware. For `{...}`, `if` and `while` the cause is the host build's null stack pointer, not upstream RRF; `echo`, `var` and `M291` fail separately, cause unknown. `repro/repro_rrf_expressions_crash.py`

Low:
- **B4.** No gyroscopic term: a tumbling effector's angular momentum changes by up to 63 % within 1 s. A taut effector is not affected. `repro/free_body_angular_momentum.mjs`
- **A5.** Ctrl+R / Cmd+R resets the print and suppresses the key's default action. Tested with synthetic keys; a real browser failing to reload was not observed. `repro/repro_ctrl_r_resets_print.mjs`
- **A6.** A layer that starts within about a bead width of where the last one ended has its first beads drawn one layer low. Cosmetic; no case in 507,385 Benchy deposits. Cause proved. `repro/repro_layer_start_lands_low.mjs`
- **C8.** A live `G4` adds no simulated time. Dropping time between replies is tested behaviour; losing an explicit dwell is a side effect. `repro/repro_live_dwell_dropped.mjs`
- **C9.** Klipper compile skips G2/G3 and reports success. `repro/repro_klipper_compile_drops_arcs.py`

## Maintainer decisions (2026-12-22)

- **A2:** dragging the machine during a print is allowed. Recording must continue, and the replay must include the drag.
- **A4:** raised to medium.
- **D2:** by design for development and benchmarking, which must keep working as it does. Shipped configs stay without M501. Real-world users still need some adjustment so they are not caught out.

## Fix stack

One PR per row, one agent at a time, each based on the row above. Rules: [fix-brief.md](fix-brief.md). Base: `main` at `2817abe5`.

| Branch | Findings | State |
| --- | --- | --- |
| `fix/layered-spool-drift` | B1 | [PR 241](https://github.com/tobbelobb/hp-sim5/pull/241), merged |
| `fix/rrf-live-long-moves` | C1 | [PR 242](https://github.com/tobbelobb/hp-sim5/pull/242), merged |
| `fix/klipper-idle-wrap` | C2 | [PR 243](https://github.com/tobbelobb/hp-sim5/pull/243), merged |
| `fix/app-asap-replay-trace` | A1, A2, A4 | [PR 244](https://github.com/tobbelobb/hp-sim5/pull/244), merged |
| `fix/autocal-apply-safeguards` | D1, D2 | [PR 245](https://github.com/tobbelobb/hp-sim5/pull/245), merged |
| `fix/firmware-playback-gaps` | C3, C4, C5 | [PR 246](https://github.com/tobbelobb/hp-sim5/pull/246), merged; C3 fixed by refusing live SD prints |
| `fix/contact-and-app-minor` | B2, B4, A3, A5, A6 | [PR 247](https://github.com/tobbelobb/hp-sim5/pull/247), merged |
| `fix/rrf-host-and-compile-minor` | C7, C8, C9 | [PR 248](https://github.com/tobbelobb/hp-sim5/pull/248), merged |
| `fix/rrf-disconnect-crash` | server crash on disconnect, late request bodies rejected | [PR 250](https://github.com/tobbelobb/hp-sim5/pull/250), merged |

Merging (maintainer, 2026-12-22): merge bottom-up with merge commits once CI is green and no valid high or severe review finding is open. Retarget the next PR to `main` before merging it. PR 242 also needs RepRapFirmware `fix/rrf-live-long-moves` fast-forwarded into `3.7-dev-rebase-4`. PR 241 was merged with `main` (PR 240) at `057d0a91`, Wasm rebuilt from both.

## Not counted

- **C6, documentation gap.** Recorded filament length counts every prime after a retraction (+4.19 % on Benchy). The bead and strand code do not read that length, and `bundledCanStepJumps.test.js:41-44` counts primes on purpose.
- **Known, still open.** Replaying Autocal recordings made before 2026-11-20 counts hold error twice. Rebasing cuts anchor error from 0.88 to 0.13 mm (HP3), 0.99 to 0.49 and 1.26 to 0.46 mm (HP5r), and 0.55 to 0.50 mm (HP4). `repro/known/repro_legacy_replay_double_counts_hold_error.py`
- **Server crash, solved after the program ended.** The RRF host freed a closed socket while the HTTP responder still pointed at it. A client that disconnected during a move crashed the server in 16 of 16 trials, and in 0 of 30 after the fix (PR 250).

## What held

Line material conservation, sliding stop distance, static load sharing and energy in random drops; Finish ASAP duration and extrusion totals on Squares; RRF and Klipper final motor angles within one microstep on all 19 catalogue machines where both compile; no wrong Autocal fit among 192 accepted from 700 random noise-free geometries.

## Patterns

1. Failures are detected but the message stops short of the user: A1, A2, C1, C9, D1, D2.
2. Untimed or size-limited firmware captures lose motion or time: C1, C2, C3, C5, C8.
3. Small per-step errors with a constant sign build up when the correction has a dead band: B1.

## Not covered

Live Klipper with a running MCU; a real 10-minute Finish ASAP; touch input and multi-machine prints; bead curing, swivel pulleys and cable merging; mode switching and zeroing under load; M906/M92/M669 mid-print; Autocal collection and force tuning.

## Decision

Stopped. Every planned area has been searched once and reviewed. The best next step is to fix B1, C1 and C2 rather than search further.
