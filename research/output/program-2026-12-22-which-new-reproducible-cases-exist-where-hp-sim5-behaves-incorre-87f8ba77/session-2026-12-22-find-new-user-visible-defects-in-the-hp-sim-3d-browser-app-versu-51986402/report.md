# New user-visible defects in the hp-sim-3d browser app

> Reviewed. Where they differ, [review 1](../reviews/review-1/review.md) and the [program agenda](../agenda.md) supersede the severities and wording below. Only finding 2 loses a replay and only finding 5 loses a print; finding 1 keeps the print running at the old speed.

Revision `7b74650ba13bccd769d1b63d4c09507c8ebb9aec`. HEAD did not move and no tracked file changed during the work.

Six findings, none of them in the physics engine. The first three can cost a visitor a print or its replay.

| # | Severity | Finding | Main number |
|---|---|---|---|
| 1 | Medium–high | Finish ASAP gives up after 10 minutes of wall time | Benchy (3.90 h) stops at about 32 % and continues at the old speed |
| 2 | Medium | Pressing the machine while a print is being recorded ends the replay there, without notice | 0.92 s kept of a 90.17 s job |
| 3 | Medium | Dragging inside a replay unpauses and moves the hidden live machine | Live nozzle moved about 170 mm |
| 4 | Low–medium | Zooming, panning or resizing erases the Position Trace | 100 points → 0 |
| 5 | Low | Ctrl+R / Cmd+R resets the print and suppresses the reload | Print lost at 6.09 s |
| 6 | Low | The first beads of each layer are drawn one layer too low | 0.4 mm low, for half a bead width |

Reproducers run from the repository root. In the commands below, `$S` is this directory:

```
S=research/output/program-2026-12-22-which-new-reproducible-cases-exist-where-hp-sim5-behaves-incorre-87f8ba77/session-2026-12-22-find-new-user-visible-defects-in-the-hp-sim-3d-browser-app-versu-51986402
```

Each exits 1 while its defect exists; the slowest took 6 s. They import the production app modules through `repro/harness.mjs`, which supplies a stub page and a clock. Findings 1–5 were also confirmed in headless Chrome with `nice flock /tmp/hp-sim5-heavy.lock node $S/repro/browser_confirm.mjs` ([output](evidence/browser_confirm.txt)). Finding 6 was not checked in Chrome.

## 1. Finish ASAP gives up after 10 minutes (medium–high)

**Trigger.** Start a long job, such as the shipped Benchy, press **Finish ASAP** and leave it. After 10 minutes the app goes back to the speed and pause state it had before. The only message is a console warning. If the print was paused before Finish ASAP, the code restores that pause too, so the job would stop entirely (read from code, not run).

| Check | Measured | Expected | |
|---|---:|---:|---|
| Control: ASAP active after 599 s | 1 | 1 | PASS |
| Job still has queued motion | 1 | 1 | PASS |
| ASAP active after 601 s, job unfinished | 0 | 1 | FAIL |
| Speed still above the visitor's 2× | 0 | 1 | FAIL |

**Size.** Benchy on HP4 is 7,019,089 steps of 2 ms, or 3.90 simulated hours. Finishing within 10 minutes needs 23.4× real time. The native engine ran at 7.5× in the captured run and between about 4× and 12× across other runs on this shared machine. At 7.5×, ASAP stops at 32 % with 2.7 h left at 1×. Any job longer than 10 minutes times the achieved speed-up is affected, so slower computers hit it sooner.

**Browser.** With the page clock advanced by 601 s, Chrome logged "Finish ASAP exceeded expected duration; returning to linear playback." The target speed went from 256× to 1× with 6,401 commands still queued, and the job then ran at 0.92 simulated seconds per wall second.

**Reproducer.** `node $S/repro/repro_finish_asap_gives_up.mjs` ([output](evidence/repro_finish_asap_gives_up.txt))

**Oracle.** The control's name and [README lines 33–36](../../../../hp-sim-3d/README.md), which name **Cancel ASAP** as the way to restore the previous speed and pause state. README line 50 recommends Finish ASAP on slower hardware, and lines 182–184 give Benchy as about 4 h. No limit is documented.

**Cause.** `hp-sim-3d/app/commandJobController.js:639` sets `deadline: performance.now() + 10 * 60 * 1000`. Lines 686–696 warn on the console and call `finalizeAsapMode()`, which restores the old speed and pause state (587–627).

**Novelty.** Not in the earlier agenda, gap map or docs. The one related test only checks that time away from the page is excluded from the limit.

**Limits.** The clock was advanced artificially in both environments; I did not wait out a real 10 minutes. The 32 % figure is extrapolated from native engine speed, not from a full Benchy run in Wasm.

## 2. A press on the machine silently truncates the replay (medium)

**Trigger.** Turn on **Keep Print Replay**, start a job, and press once on the machine, for example when trying to orbit. The print completes normally. **Replay** then covers only the time before the press, with no explanation.

| Check | Measured | Expected | |
|---|---:|---:|---|
| Control, no press: replay end | 4 s | 4 s | PASS |
| Control, no press: extrusion events | 1260 | 1260 | PASS |
| One press at 1 s: replay end | 1 s | 4 s | FAIL |
| One press at 1 s: extrusion events | 0 | 1260 | FAIL |

**Size.** Everything after the press is lost. In Chrome, a press about 1 s into Squares left 0.92 s of a 90.17 s job and 0 of 40,645 extrusion events.

**Reproducer.** `node $S/repro/repro_replay_truncated_by_click.mjs` ([output](evidence/repro_replay_truncated_by_click.txt))

**Oracle.** `hp-sim-3d/index.html:155` says to enable the option "to scrub the finished job in this tab. Reset or a new job clears it." README lines 60–75 list what discards a replay, and touching the machine is not listed. They also say sample density is halved "to keep the whole duration".

**Cause.** A grab creates entities (`hp-sim-3d/app/hangprinter_input.js:446-458`), which changes `world.structureVersion`. `hp-sim-3d/app/printTrack.js:84-87` then stops recording for good. `printReview.js:82-93` offers the short track as if complete.

**Novelty.** `printReview.test.js:184` checks that capture stops when the topology changes, so stopping is deliberate. The untested and undocumented part is that an ordinary press triggers it and the visitor is not told.

**Limits.** Unpressed Squares runs on HP4, HP5 and Slideprinter kept their structure version for 5,000 steps, so replays without a press are not affected there.

## 3. Dragging inside a replay moves the hidden live machine (medium)

**Trigger.** Pause the live machine, open **Replay**, and drag on the machine shown. The replay stays on screen while the live machine behind it starts running and is pulled. After **Exit replay** it is still running.

| Check | Measured | Expected | |
|---|---:|---:|---|
| Control, no press: live time during replay | 0 s | 0 s | PASS |
| Control, no press: paused after exit | 1 | 1 | PASS |
| Drag: replay still on screen | 1 | 1 | PASS |
| Drag: live time during replay | 1 s | 0 s | FAIL |
| Drag: live nozzle displacement | 0.102 mm | 0 mm | FAIL |
| Drag: paused after exit | 0 | 1 | FAIL |

**Size.** Live time advances for as long as the visitor drags. The displacement depends on the part and pull: the Node script grabs a spool. In Chrome, a 2 s drag advanced live time from 92.65 to 96.01 s and moved the nozzle by about (99, 139, 33) mm.

**Reproducer.** `node $S/repro/repro_replay_press_runs_live_machine.mjs` ([output](evidence/repro_replay_press_runs_live_machine.txt))

**Oracle.** README lines 60–75: the replay "uses a separate display copy", and "**Exit replay** restores the live view and prior pause state".

**Cause.** `handlePointerDown` (`hp-sim-3d/app/hangprinter_input.js:372`) never checks whether a replay is open. Because the review disables the Pause button (`printReview.js:95-102`), lines 463–469 take the fallback that clears `pauseState.paused` directly. On exit, `printReview.js:47-59` does not restore the pause.

**Novelty.** No earlier finding, test or document covers input during a replay.

**Limits.** The Chrome check used the replay shortened by finding 2. The cause does not depend on replay length, and the Node script uses a complete one.

## 4. Zooming, panning or resizing erases the Position Trace (low–medium)

**Trigger.** Turn on **Position Trace**, let the machine draw, then scroll to look closer. The trace disappears. If the machine is paused or finished, it does not come back.

| Check | Points kept | Expected | |
|---|---:|---:|---|
| Control: orbit | 100 | 100 | PASS |
| Control: Follow nozzle camera shift | 100 | 100 | PASS |
| Zoom in button | 0 | 100 | FAIL |
| Mouse wheel | 0 | 100 | FAIL |
| Window resize | 0 | 100 | FAIL |

**Size.** The whole trace goes, whatever its length or the zoom step. In Chrome, one wheel notch while paused took it from 17 points to 1. From code, panning, pinching and double-click focus call the same function. Loading a PlaneA replay turns the trace on, so those visitors meet this without choosing the option.

**Reproducer.** `node $S/repro/repro_zoom_erases_trace.mjs` ([output](evidence/repro_zoom_erases_trace.txt))

**Oracle.** The trace is a set of world positions, so moving the camera cannot invalidate it. The code says the same about beads at `viewController.js:172`: "Camera changes do not invalidate world-space deposits." The trace has its own **Clear** button (`index.html:213`), and README lines 289–291 promise it survives switching tabs.

**Cause.** `hp-sim-3d/app/viewController.js:171-174` calls `clearPositionTrace({ keepMarkers: true })`. Callers: 198 (pan, pinch), 223 (resize), 286 (double-click) and 373 (zoom).

**Novelty.** Not in earlier findings, docs or tests.

**Limits.** No document states outright that the trace survives zooming. The oracle is the geometry and the comparison with orbiting.

## 5. Ctrl+R resets the print and suppresses the reload (low)

**Trigger.** Press Ctrl+R (Cmd+R on a Mac) during a print. The app treats it as its own `R` shortcut.

| Check | Measured | Expected | |
|---|---:|---:|---|
| Control, `R` alone: Reset pressed | 1 | 1 | PASS |
| Control, Ctrl+X: nothing pressed | 0 | 0 | PASS |
| Ctrl+R: Reset pressed | 1 | 0 | FAIL |
| Ctrl+R: browser reload suppressed | 1 | 0 | FAIL |
| Cmd+R: Reset pressed | 1 | 0 | FAIL |
| Ctrl+S: reference path toggled | 1 | 0 | FAIL |

**Size.** A reload would lose the print too. The extra harm is that the page does not reload, so a visitor trying to load a new version stays on the old one. In Chrome the print went from 6.09 s to 0 s and stopped.

**Reproducer.** `node $S/repro/repro_ctrl_r_resets_print.mjs` ([output](evidence/repro_ctrl_r_resets_print.txt))

**Oracle.** Browser convention: Ctrl+R and Cmd+R reload the page, and `preventDefault()` on the keydown is the standard way for a page to block that.

**Cause.** The key handler at `hp-sim-3d/app/viewController.js:509-526` never checks `ctrlKey`, `metaKey` or `altKey`.

**Novelty.** Not in earlier findings, docs or tests.

**Limits.** The keys were synthetic. I observed the blocked default action, not a real browser failing to reload.

## 6. The first beads of each layer are drawn one layer too low (low)

**Trigger.** Print any part whose next layer starts close to where the previous one ended, as a perimeter without a long travel move does. A small notch appears at each layer start.

| Check | Measured | Expected | |
|---|---:|---:|---|
| Control, first layer: largest drop | 0 mm | 0 mm | PASS |
| 0.8 × 0.4 mm bead: largest drop | 0.4 mm | 0 mm | FAIL |
| 0.8 × 0.4 mm bead: length per layer | 0.4 mm | 0 mm | FAIL |
| 2 × 1 mm bead: largest drop | 1.0 mm | 0 mm | FAIL |
| 2 × 1 mm bead: length per layer | 1.0 mm | 0 mm | FAIL |

**Size.** The drop is one full layer height. On this square perimeter it lasts half a bead width per layer. In a scratch zigzag infill it recurred up to 1.1 mm (0.8 mm bead) and 3 mm (2 mm bead) into the layer.

**Reproducer.** `node $S/repro/repro_layer_start_lands_low.mjs` ([output](evidence/repro_layer_start_lands_low.txt))

**Oracle.** Geometry: when the nozzle rises exactly one bead height over a supported course, the new bead fills that gap and its centre lies half a bead below the nozzle.

**Cause.** `hp-sim-3d/app/printContact.js:83-86` skips a cell last touched less than two bead widths of travel ago, to stop repeated samples on one pass from stacking. It does not check whether the nozzle has risen. `landedPos` (94–95) then comes from the old course.

**Novelty.** Not in the gap map, work packages or tests. `printContact.test.js:56` states that raising the nozzle still adds a course.

**Limits.** Tested directly on the production `PrintSurface`, not in a full print. README line 115 documents that samples "on the same pass" share a layer, and the material model is described as illustrative. I did not check the effect on nozzle contact force.

## Refuted candidates

- **Pressing HP5 without pulling disturbs it by 0.6–0.9 mm.** Rebuilding the engine world changes the tip by at most 1.5 µm. HP5 with line layering amplifies that to 0.26 mm; without layering it decays to 2 nm. This is sensitivity of that machine, not a grab error.
- **Wrong velocity written on release.** The formula can be off by up to 0.55 m/s on a rigid member, but the value is overwritten and nozzle motion does not change.
- **HP5 "Cable constraints did not converge".** Caused by a zero-length step in my own harness.
- **Bed and print contact worsens some machines.** With collisions on, Squares quality fell from 38.8 to 21.0 on Four High Anchors, but rose on most machines (HP4 53 to 70). Nozzle drag on a hanging effector is a plausible explanation, and the contact model is documented as illustrative.
- **Slideprinter sinks 102 mm without bed contact.** It is unconstrained vertically there, as documented.
- **The reference path ignores G2/G3.** Documented in the upload guide.

## What held

- Finish ASAP runs exactly the commanded duration for Squares: 45,083 steps, 90.166 s.
- Preset extrusion adds up to the commanded 1,240 mm on HP4, HP5 and Slideprinter.
- Contact state is rebuilt after a grab.
- Orbiting and Follow nozzle keep the trace.

## Not covered

- A real 10-minute Finish ASAP run, or a complete Benchy in the browser.
- Touch input, embedded-page suspension, and multi-machine prints in the browser.
- Klipper uploads and malformed uploads. From code, some upload errors reach only the console.
- The flight recorder, the `.hp5.json` viewer and the external command socket, beyond reading code.
- Changing Closed Loop Motors or motor strength during a print.
- Reference parsing of G20, words without spaces, line numbers and G92 frame shifts. The code appears not to handle these; I did not test them.
