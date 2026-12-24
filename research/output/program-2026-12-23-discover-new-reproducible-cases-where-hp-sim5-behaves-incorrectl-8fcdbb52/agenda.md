# Discover new, reproducible cases where hp-sim5 behaves incorrectly (user-facing bugs or wrong physics). Do not fix them. For each, produce the smallest possible reproducer and quantitative evidence of the failure.

## Current understanding (2026-12-23, revision 48008789)

Three investigations found eight defects. The manager re-ran every reproducer at the source revision and each one exits 1.

| # | Finding | Severity | Investigation | Status |
|---|---|---|---|---|
| 1 | `scripts/compile_gcode.py` compiles RRF with `preheat=False`. A job asking for 4 mm extrudes 0 mm with exit 0 and no warning. The logo example extrudes 0 mm instead of 49,708 mm. | high | user-facing (856a88de) F1 | fix: PR #278 |
| 2 | The CLI's default `--machine hp4` (no layering) doesn't match the app's start-up state (Line Layering on). Moves play 1.50× too far (149.996 mm for 100 mm). | high | consistency (6141967b) F1 | fix: PR #279 |
| 3 | A `G1 Z400 F18000` move at the configured 300 mm/s loses 641 steps on the 4:1 spool. The effector ends at Z −204 mm instead of 400 mm on HP4/HP5r, with both firmwares. Cause: spool targets change only once per 2 ms frame (`remoteSpoolSystem.js:444`); interpolating them at 1 ms lands the move. | high (wrong physics) | consistency (6141967b) F2 | fix: PR #281 (the target now moves evenly through each engine step) |
| 4 | The homing search linearises the start's turn count and ignores buildup (`hangprinter_homing.h:206`, shared by RRF, Klipper and forward-transform). On layered presets the error is 0.56–8.6 mm while homing reports DONE. Real hardware is unaffected (Q≈0.007). | high (simulated machines only) | wrong physics (145fbe9a) | fix: PR #282, with the homing header commits pushed to klipper master, RepRapFirmware 3.7-dev-rebase-4 and forward-transform main |
| 5 | The reference-path parser drops G2/G3 arcs. A perfect print scores 13.84/100 and progress reaches 178.5 %. | high | user-facing F2 | fix: PR #280 |
| 6 | The reference parser assumes absolute E, but the shipped RRF configs set M83. Firmware extrudes 5.5× the reference. | medium | user-facing F3 | fix: PR #280 (also N-numbered lines, G20 under RRF, and each firmware's G90/G91 rule for E) |
| 7 | The Four High Anchors (skycam) configs demand ≥3 N per axis, but gravity supplies 1.06 N in total. With flex compensation the mover sits +0.31 to +0.37 mm high. | low | consistency F3 | not scheduled |
| 8 | Leads not developed further. Matching an upload to its G-code by substring is intended: `cube_v2.can` reuses `cube.gcode`. The maintainer reports it causes no trouble in practice, so it is not a bug. `N`-numbered lines and G20 are fixed in #280. | not a bug / fixed | user-facing | closed |

Negative results: swivel-pulley wrap (autocal, firmware, Rust engine), spool winding history (C vs Python), the buildup formula across all implementations, line stretch and storage corrections, torque conversion, USD unit scaling, RRF vs Klipper settings and compiled motion, plant vs firmware with flex on, and byte-identical preset recompiles. All are consistent; see each report.

## Open questions

- Where else do fixed 2 ms frame targets cause aliasing, for example fast XY moves, extruder or homing?
- Does the 4 mm tolerance in `tests/python/test_homing.py` for layered homing mainly reflect finding #4 rather than stepped layers?

- PR #281 removes the accidental speed limit that frame-held targets imposed. The default stepper's position mode has no speed-dependent torque loss, so the simulator can no longer lose steps from speed alone. Is a speed-dependent torque curve needed so it reflects real step loss?

## Maintainer decisions (2026-12-24)

- PR #281's four stepper parameters are approved. Open-loop mode simulates a SOYO SY57STH56-2804A stepper at 24 V. Closed-loop mode simulates ODrive BLDC servos.
- Next: make the open-loop steppers realistic by closing gap A26 (the model keeps 0.93 of its torque at 12.75 rev/s; the datasheet shows 0.53). Give closed-loop mode the ODrive limits from tobbelobb/hangprinter. Both come as PRs stacked on #281.
- Homing after #282: layered presets still sometimes stop with NO_FIT. The simulator's stepped layers leave about 0.2 mm of fit error against the firmware's smooth spiral, so the error estimate sits close to the 6 mm give-up limit. Remaining error is a median of 0.8–2 mm, up to 3.3 mm. Deferred by the maintainer; take no further action for now.

## Follow-up work (2026-12-24)

- #281 also adds the stepper winding model (approved). #283 adds iron losses and tests for pull-out, mid-band instability and the chopper. A26 is narrowed: above 10 rev/s the model still keeps more torque than the datasheet. #284 adds the ODrive closed-loop model and a Servo Tracking setting. The app defaults to perfect tracking. Every collection path defaults to the ODrive, with an explicit override.
- `hp5_sheave_friction` was ill-conditioned because of how it started. The spools entered torque mode one per step. Fixed in #281 (97f7890d); tolerances tightened to 1% and 3%.
- [Autocal servo significance](../session-2026-12-24-autocal-servo-significance/report.md): the headless benchmark is deterministic (SD 0 over 5 repeats). Perfect servos are reproducibly worse than the ODrive on HP3, HP5 and slideprinter.

## Open items (scope capped by the maintainer on 2026-12-24; filed as GitHub issues #285–#289)

- Why Autocal does worse on perfect servos: #285.
- Homing on layered presets: occasional NO_FIT failures and 0.8–3.3 mm remaining error from stepped layers: #287.
- Gap A26 above 10 rev/s. The closed-loop mid-band behaviour has not been compared with hardware: #288.
- #281 fails Fast tests on its own: the HP4 checkpoint was regenerated in #283 (bca2ce18). Merge the #281/#283/#284 stack together.
- `test_autocal_benchmark.py` passes only a fixed list of environment variables to the benchmark, so `HP_SIM5_SERVO_SPEEDUP` has no effect there: #286.
- #7 (skycam tension): #289.

## Next decision

None. The program is paused under the scope cap; the open items above remain.
