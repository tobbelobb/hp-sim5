# Discover new, reproducible cases where hp-sim5 behaves incorrectly (user-facing bugs or wrong physics). Do not fix them. For each, produce the smallest possible reproducer and quantitative evidence of the failure.

## Current understanding (2026-12-23, revision 48008789)

Three investigations found eight defects. The manager re-ran every reproducer at the source revision and each one exits 1.

| # | Finding | Severity | Investigation | Status |
|---|---|---|---|---|
| 1 | `scripts/compile_gcode.py` compiles RRF with `preheat=False`. A job asking for 4 mm extrudes 0 mm with exit 0 and no warning. The logo example extrudes 0 mm instead of 49,708 mm. | high | user-facing (856a88de) F1 | fix: PR #278 |
| 2 | The CLI's default `--machine hp4` (no layering) doesn't match the app's start-up state (Line Layering on). Moves play 1.50× too far (149.996 mm for 100 mm). | high | consistency (6141967b) F1 | fix: PR #279 |
| 3 | A `G1 Z400 F18000` move at the configured 300 mm/s loses 641 steps on the 4:1 spool. The effector ends at Z −204 mm instead of 400 mm on HP4/HP5r, with both firmwares. Cause: spool targets change only once per 2 ms frame (`remoteSpoolSystem.js:444`); interpolating them at 1 ms lands the move. | high (wrong physics) | consistency (6141967b) F2 | fix: PR #281 (the target now moves evenly through each engine step) |
| 4 | The homing search linearises the start's turn count and ignores buildup (`hangprinter_homing.h:206`, shared by RRF, Klipper and forward-transform). On layered presets the error is 0.56–8.6 mm while homing reports DONE. Real hardware is unaffected (Q≈0.007). | high (simulated machines only) | wrong physics (145fbe9a) | fix needs three firmware submodule PRs; awaiting maintainer decision |
| 5 | The reference-path parser drops G2/G3 arcs. A perfect print scores 13.84/100 and progress reaches 178.5 %. | high | user-facing F2 | fix: PR #280 |
| 6 | The reference parser assumes absolute E, but the shipped RRF configs set M83. Firmware extrudes 5.5× the reference. | medium | user-facing F3 | fix: PR #280 (also N-numbered lines and G20 under RRF) |
| 7 | The Four High Anchors (skycam) configs demand ≥3 N per axis, but gravity supplies 1.06 N in total. With flex compensation the mover sits +0.31 to +0.37 mm high. | low | consistency F3 | not scheduled |
| 8 | Leads not developed: a firmware upload is matched to its G-code reference by substring (`cube_v2.can` picks up `cube.gcode`). `N`-numbered lines give an empty reference, and `G20` inches are drawn as mm. | unverified | user-facing | open |

Negative results: swivel-pulley wrap (autocal, firmware, Rust engine), spool winding history (C vs Python), the buildup formula across all implementations, line stretch and storage corrections, torque conversion, USD unit scaling, RRF vs Klipper settings and compiled motion, plant vs firmware with flex on, and byte-identical preset recompiles. All are consistent; see each report.

## Open questions

- Where else do fixed 2 ms frame targets cause aliasing, for example fast XY moves, extruder or homing?
- Does the 4 mm tolerance in `tests/python/test_homing.py` for layered homing mainly reflect finding #4 rather than stepped layers?

- PR #281 removes the accidental speed limit that frame-held targets imposed. The default stepper's position mode has no speed-dependent torque loss, so the simulator can no longer lose steps from speed alone. Is a speed-dependent torque curve needed so it reflects real step loss?

## Next decision

Fix PRs #278–#281 are open. The maintainer decides whether to fix #4 across the RRF, Klipper and forward-transform submodules. #7 and the unverified leads in #8 remain open.
