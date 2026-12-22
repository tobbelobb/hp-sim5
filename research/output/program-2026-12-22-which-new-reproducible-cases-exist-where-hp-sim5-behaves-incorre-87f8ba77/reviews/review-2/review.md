# Review 2: firmware in the loop (session e767825c)

Revision `7b74650b`, host firmware `44e53d36…` (not rebuilt). I took no part in the work. No tracked file changed.

All nine symptoms are real and new. Four stand as reported apart from small wording or severity changes (2, 4, 7, 9). Five need a material correction (1, 3, 5, 6, 8). The largest is case 6: retraction does not add plastic to the simulated bead; it inflates a filament total, and a test asserts that total on purpose.

## Verdicts

| # | Case | Verdict | Severity: reported → mine |
| --- | --- | --- | --- |
| 1 | Long live RRF command lost | Confirmed with changes | High → medium-high |
| 2 | Klipper file loses 85.9 s per long idle | Confirmed | High → medium-high |
| 3 | Live SD print not shown | Confirmed with changes | High → medium |
| 4 | `M666 F0` / `WINCH_RESET_SPOOL_HISTORY` break Klipper compile | Confirmed | Medium-high → medium |
| 5 | Torque pulse in a macro has zero length | Confirmed with changes | Medium-high → medium |
| 6 | Every retraction adds plastic | Confirmed with changes: accounting only | Medium → low |
| 7 | RRF expressions crash the host firmware | Confirmed; caused by the host build | Medium → medium-low |
| 8 | Live `G4` takes no simulated time | Confirmed with changes: follows from tested behaviour | Medium-low → low |
| 9 | Klipper compile skips arcs | Confirmed | Low |

## What I reproduced and what I only read

I wrote my own checks for all nine symptoms. For 3, 5, 6 and 8 they reuse the researcher's `_live.mjs` to start the firmware, so a fault in that helper would affect both of us. Cases 1, 2, 4, 7 and 9 do not depend on it, except that my case 7 check is the researcher's script pointed at a patched binary.

I tested the cause of cases 1, 4 and 7 by changing scratch copies, and of case 2 by restoring the lost ticks. For case 5 I varied the macro. For 3, 6, 8 and 9 I read the cause in the code.

I did not check: the 270° arc and eight-move macro (1), HP3, HP5 and COPacabana (4), live Klipper, any physical board, or the browser on screen.

## 1. Long live command lost

**Which limit.** The output buffer pool: 384 usable buffers × 1024 bytes = 393,216 bytes for headers and body together. I measured 170 header bytes + 393,046 body bytes, exactly that. With only the buffer count raised in a scratch build, the same line arrived whole (458,169 bytes, 7,666 rows).

The second limit is also real. With large buffers, a 1600 mm line returned exactly 10,000 rows, and 15,662 once that cap was raised too. ([data](evidence/reply_limit.txt))

**Would a real client hit it?** Yes. The shipped terminal prints `Error sending "G1 X400 F3000 E30": terminated`, and the next `M114` says X400 ([session](evidence/terminal_session.txt)). The shipped `draw_squares.gcode`, run as a macro on a hot HP4, is also lost whole ([data](evidence/sd_print.txt)).

**Corrections**
- The reproducer adds `M109 S200` to the config, and the report does not say so. With the shipped HP4 config the nozzle is cold, no extruder rows are sent, and the same line works. Typing `M109 S200` first triggers the fault.
- Without extrusion, an 800 mm HP4 line stayed at 355–373 kB from F3000 down to F600, so it fits. On HP5 it failed at F2000 without extrusion.
- "Falls with slower moves until segments reach 0.5 mm" is true but misleading: with `S130 T0.5` that point is F3900, already above the F3000 used here.
- An error is printed, so the loss is not silent. The lasting offset with no session fault is the defect. That is why I would lower the severity.

**Smaller reproducer.** Post one line and compare `Content-Length` with the bytes received. No physics is needed.

## 2. Klipper idle wrap

**Derivation.** The interval is 32 bits and the shipped dictionary says `CLOCK_FREQ=50000000`: 2³² / 50,000,000 = 85.899 s. For a 95 s dwell the file holds 9.109–9.121 s, which matches the 95 s dwell plus ramp, less one wrap. At 200 s two wraps are missing.

**Cause.** Adding 2³² back to those intervals gives 97.962 s, against 97.963 s in Klippy's own log. The file itself does not hold the lost wraps, so a fix needs information from elsewhere, such as the other steppers or the compiler.

**Both playback paths are affected.** The headless scheduler and the browser worker's message protocol use the same player and gave the same wrong 12.062 s. I ran the worker code in Node, not in a browser. ([data](evidence/klipper_wrap.txt))

**Severity.** Once triggered it is silent and the extruder stays offset. But the longest gap without extrusion in the shipped Benchy and logo G-code is 2.4–6.9 s ([data](evidence/shipped_idle.txt)), so ordinary prints do not reach it. Long dwells and very slow travels do.

**Smaller reproducer.** One 95 s dwell, compared with the "print time" Klippy logs. No RRF run is needed.

## 3. Live SD print not shown

Confirmed for `M32` and for `M23` + `M24`: after 3 s the simulator has 0 of 10 mm of filament. With the next command sent at once it got 9.87 mm; with `M400` straight after, 8.70 mm. So `M400` is not a workaround. The shipped `draw_squares.gcode` started with `M32` also shows no motion. ([data](evidence/sd_print.txt))

The setup is possible for a user, because the shipped virtual card holds G-code files. But the documentation describes the terminal as a tool for single G-code lines and `compile_gcode.py` as the way to print a file. I found no document that offers `M32`. Call it an unsupported route that fails without a message. Medium.

## 4. Winch commands break the Klipper compile

Confirmed, including the hang. In a scratch copy of Klippy, `flush_step_generation()` after each `wait_moves()` made all five jobs I tried compile, including the hanging one. That is stronger than the report's one job per command. ([data](evidence/klipper_winch_commands.txt))

- It also fails when `M666 F0` is the last line, after the nozzle has returned to the origin, and for `M666 F1` after an earlier `F0`.
- It does not fail for `M666 F1` when flex is already on, or for `M666 A1`.
- The shipped Benchy has `M666 F1` before any move, so it is not affected.
- The compile fails loudly in the common case. Medium.

## 5. Torque pulse in a macro

Confirmed: on and off land in the same step for every macro I tried with only a `G4` between them. ([data](evidence/macro_torque.txt))

**Two separate effects**
- **Zero length** always happens, because torque rows carry no time.
- **Early start** needs an axis that went idle before the last move. With only A moving, or with an ordinary `G1` that moves all axes, the torque starts at the right time. The heading should not say "comes too early" without that condition.

A pulse held across a B move also ended early: 0.506 s instead of 1.064 s.

**Deliberate in part.** `rrfCanPlayer.test.js:171` requires untimed torque rows to attach to the next bucket. The test does not cover a dwell, so the lost pulse is still a defect, but the report should cite it. I found no shipped macro that uses `M569.4`, and Autocal sends torque as separate commands. Medium.

## 6. Retraction primes counted as plastic

**The number is right.** From the source G-code, independently of the player: 263,015.6 mm of positive E, 252,429.6 mm net, a difference of 10,586.0 mm or 4.19 %. All of it is 5,293 stationary 2 mm primes. ([data](evidence/retraction.txt))

**The meaning is not.**
- The simulated bead takes its size from nozzle position, layer height and path (`printContact.js:33-98`). Neither that code nor the strand renderer (`strand_batch.js:173-185`) reads the filament length, so no 4.2 % of extra plastic is laid or touched by the nozzle.
- Counting primes is deliberate. `inspectionToolsController.js:86` keeps them so that the reference "accounts for all filament", and `bundledCanStepJumps.test.js:41-44` asserts 263,016 mm for Benchy "just as the quality reference does".
- The quality score counts them on both sides, so it stays consistent.

What remains: `extrusions[].length` overstates net filament for anyone who sums it, and primes add extra deposit events at one spot. I found no document that states this limit.

**Suggested wording:** "Recorded filament length counts every prime after a retraction (Benchy +4.19 %); bead geometry is unaffected." Low, or list it as a documentation gap.

## 7. RRF expressions

**It comes from the host build, not from upstream RRF.** `RRF/host/include/Core.h:125` returns a null stack pointer. With a real frame address in a scratch build, `G1 X{1+2}`, `if` and `while` all passed. ([data](evidence/expressions_patched.txt))

**Three more faults are separate:**
- `echo` still segfaults, in `StringRef::cat` called from `ExpressionValue::AppendAsString`. The report's "probably related" is wrong.
- `var` no longer aborts, but then fails with `unknown variable 'x'`.
- `M291` segfaults in `GCodes::GetMessageBoxDevice`.

I did not trace these three to a line in the host code. No shipped config or G-code uses expressions, so medium-low.

## 8. Live `G4`

Confirmed: 1.604 s with and without a 5 s dwell, also between two `M400`. ([data](evidence/live_dwell.txt))

The test in `rrfLiveMotion.test.js:40` is named "…without the time the host waited between replies", so dropping that time is intended. The report should cite it. An explicit `G4` is a side effect the test does not mention. Low.

## 9. Klipper skips arcs

Confirmed: exit 0 with `Unknown command:"G2"` in the log. `M600` behaves the same. The upload guide already tells users to turn off arc fitting, but for the reference path, as the report says. Low is fair.

## New lead, not in the report

The host server can crash when a client disconnects while a command is running. It died with a segfault at the next command in 3 of 9 trials, and survived the one control without a disconnect. Stopping the terminal in mid-command could trigger it on a server that stays up. I did not find the cause. ([data](evidence/disconnect_crash.txt), [script](evidence/disconnect_crash.sh))

## Novelty

I found none of the nine in the 2026-12-11 agenda, `OSSIFICATION.md`, `RRF/README.md` or the Klipper fixture README. The `OSSIFICATION.md` row on Klipper live playback covers live buffering and history, not files, so it does not cover case 2. The 2026-12-11 agenda lists `WINCH_RESET_SPOOL_HISTORY` as not covered.

## What would change my assessment

- **1:** a documented workflow that sends long moves or macros on a heated machine would make it high.
- **2:** an ordinary sliced job with more than 85.9 s between extrusions would make it high.
- **5:** a shipped or documented macro with a torque pulse would make it medium-high.
- **6:** any feature that turns `extrusions[].length` into volume, mass or bead size would make it medium.

## Notes on the evidence files

The `.mjs` files need a copy of `_live.mjs` with absolute imports, named `_live_copy.mjs`, beside them; `klipper_wrap.mjs` stands alone. `disconnect_crash.sh` calls a small helper that started the server on a private copy of the virtual card. `patched_firmware_build.sh` shows how I built the changed firmware outside the repository. My scratch directory is removed.
