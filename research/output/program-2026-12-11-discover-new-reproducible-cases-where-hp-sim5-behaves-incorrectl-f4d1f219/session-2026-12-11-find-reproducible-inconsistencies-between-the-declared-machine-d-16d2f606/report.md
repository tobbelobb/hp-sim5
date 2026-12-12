# Do the declared machine definitions agree? (scene, RRF, Klipper, catalogue, Autocal)

Base `research/sim-failure-hunt` at `01071e99`. Physics uses this worktree's native addon; RRF host binary, klippy and parsedump come from the main checkout (same pinned commits; every Klipper config is byte-identical between checkouts). Run reproducers from this directory with `/home/torbjorn/repos/hp-sim5-failhunt/.venv/bin/python`; each prints FAIL and exits 1 while the defect is present. The program manager reran all three; all failed as below. Nothing fixed.

## Method

1. Static comparison of every catalogued USD scene / RRF config / Klipper config set: anchors, anchor mode, reeving U/N/O, attachments E, swivel axes V and pulley radii R; spool radius R, buildup Q, gear teeth L/H, steps J, rotation_distance; mover weight W, stiffness S, force limits I/X, guy wires Y, flattening K/V, tensions T/Z, compliance M666.1 C (`evidence/rrf_vs_klipper.txt`, `evidence/guy_wires.txt`).
2. End to end: for each unlayered machine, RRF plans 300–1000 mm moves with its catalogued config; the step totals drive the catalogued scene in the production headless world (`repro/sim_pose_from_steps.mjs`, `evidence/large_move_sweep.jsonl`).
3. Each mismatch measured in firmware steps and simulated effector mm.

## Finding 1 (high for the Klipper path): layered slideprinter Klipper config declares a 30 mm spool; RRF and the simulator use ≈ 39 mm

`repro/repro_slideprinter_layered_klipper_radius.py` (≈ 10 s; `evidence/slideprinter_layered_klipper_radius.txt`)

- The catalogue entry "Slideprinter with line layering" (and the `_multi_unit`, `_hexagon`, `_single_pinholes` layered entries) pairs `public/klipper/slideprinter/printer-slideprinter-linux-mcu-with-buildup.cfg` (`rotation_distance: 188.496` = 2π·30, radius 30.000 mm) with `RRF/run/vsd/sys/config_slideprinter_w_line_layers.g` (`M666 Q0.6366 R39.1845`). Every other layered Klipper config uses the RRF radius (hp3, skycam, cubecorners: 246.2035 = 2π·39.1845; hp4: 146.41 = 2π·46.6045/2).
- Oracle: the RRF config, the four other layered Klipper configs and the simulator's layered spool (effective radius 39.000 mm, 2026-11-17 end-to-end session) agree on ≈ 39 mm. The unlayered pair is the control and gives identical steps.
- Numbers, `G1 X100` from home, real Klipper (batch mode) vs RRF host:

  | | Klipper steps A, B, C | RRF steps | Simulated X move (layered scene) |
  | --- | --- | --- | --- |
  | unlayered (control) | 45, −1459, 1481 | 45, −1459, 1481 | 100.017 / 100.017 mm |
  | layered | 45, −1437, 1504 | 34, −1107, 1144 | Klipper 130.48 mm, RRF 99.59 mm |

  Klipper/RRF = 1.31 on every axis: a pure radius scale from the first step, ≈ 31 mm extra per 100 mm. The shipped stream `public/mcu_commands/slideprinter/draw_squares_bigger_buildup.txt` peaks at 1.16–1.22× the unlayered stream's step counts, where the larger layered spool should need ≈ 0.77×.
- Consequence: a layered slideprinter job compiled with `scripts/compile_gcode.py --firmware klipper` and played on the layered scene comes out ≈ 31 % oversized; Klipper's buildup model is centred on the wrong radius.
- Novelty: not in catalog, topics, implementation map or tests (`test_hp5_geometry.py` checks only HP5's rotation_distance). Distinct from B4 (`gear_ratio` convention) and from the 2026-11-17 F1 (0.47 % gap between R39.1845 and the simulator's 39.000 mm).

## Finding 2 (low–medium, tooling): Klipper compilation fails for 4 of 21 catalogued machines

`repro/repro_klipper_compile_placeholder_pins.py` (≈ 1 min; `evidence/klipper_compile_placeholder_pins.txt`; runs the main checkout's `compile_gcode.py`, configs identical)

- The unlayered `printer-slideprinter-linux-mcu.cfg` still has `gpiochipREPLACE_ME_WITH_FAKE_GPIO_CHIP_NUMBER` pins. Only the live gpio-sim terminal path fills these in (`scripts/make-fake-pin-chip.sh`, `klipperTerminalRecovery.js`). The batch path passes the config unchanged; Klippy rejects it ("Pin ... is not a valid pin name") and no `.serial` is written. Affected: slideprinter, `_multi_unit`, `_hexagon`, `_single_pinholes`. The other 17 compile.
- Oracle: the compile script documents Klipper output for any catalogued machine, and the catalogue names this file as these machines' Klipper config. RRF compiles for the same machines.
- Novelty: not documented; `test_compile_gcode.py` does not cover the catalogued Klipper configs.

## Finding 3 (low, Autocal CLI): `--find-radii` crashes for HP5, HP5r and COPacabana

`repro/repro_autocal_find_radii_swaps_machine.py` (≈ 2 s; `evidence/autocal_find_radii_swap.txt`)

- Without `--rrf-config`, `_resolve_sim_config` switches to the line-layering variant whenever a spool search is on; `autocal/headless_sim.py` (≈ lines 193–202) then sees Q ≠ 0 and starts a layered world. For hangprinter_5, hangprinter_5_pulley_reduced and copacabana it raises `ValueError: ... has no variant with line_layering=True` before collection.
- The swap itself is intended and unit-tested (`test_resolve_sim_config_spool_modes_enable_layering`), so it is reported only as information: `--machine-type hangprinter_4 --find-radii global` runs `config_hp4_w_line_layers.g` (R46.6045, Q = 2/π) on a layered world, while the catalogued machine of that name is unlayered with R30. This conflicts with `research/architecture.md` ("known or initial fit values, not physical scene overrides"). The FAIL criterion is the crash only.
- The supervised research path (`autocal_jobs.py`) passes `--rrf-config` and is unaffected; the reproducer includes this control.
- Novelty: not documented.

## Negative results (definitions that agree)

- Scene vs RRF geometry at large moves (flex off, 300–1000 mm): hp3, hp4, hp4_worn_bearings, four_high_anchors, hp5, hp5_pulley_reduced land within 0.14 mm; slideprinter variants within 0.07 mm in XY. RRF anchors, reeving and 30 mm spool scale match the scenes, so Autocal benchmark truth (`SIM_3D_TRUE_ANCHORS`, `SIM_HP5_TRUE_ANCHORS`, `imperfect_machine` "catalogued M669 plus shifts") is correct for HP3, HP4, HP5 and HP5r. Exceptions: cubecorners up to 2.6 mm (known 6-DOF tilt, 2026-11-17 F2); copacabana 0.87 mm with flex off, 0.23 mm with M666 F1.
- Mover mass W matches scene masses (0.081 kg hp3/hp4/hp5/hp5r, 0.108 skycam, 0.216 cubecorners, 13.9 copacabana).
- M666 S equals `cablePath:stiffnessPerUnitLength` everywhere. K0.015 mm²/N equals the simulator default 1.5e-8 m²/N. Scene 50 pole pairs match J200.
- RRF vs Klipper agree on anchors, anchor mode, U, N, copacabana E/V/R, cubecorner attachments, W, S, X, Q, K/V, T/Z, M666.1 C. rotation_distance = 2πR·L/(H·U) everywhere except Finding 1 (hp3 layered 246.20 vs 246.2035, 0.0014 %).
- Guy wires Y match the scene spool-to-guide length for hp3, hp4, hp5, hp5r, copacabana.

## Minor mismatches with negligible measured consequence

Klipper hp3 D guy wire 528.3 vs scene/RRF 398.9, and min force 2.5 N vs RRF 3 N (also 2.5 N in the unlayered Klipper slideprinter). skycam firmwares declare D guy wire 398.9 vs scene 528.3. cubecorners 117.2 vs 119.4. The slideprinter family declares 528.3 though its spools ride on the mover. Effect with RRF flex on: 0–2 microsteps (≤ 0.12 mm of line); none with flex off. Slideprinter scenes have a 0.081 kg mover under −Z gravity with no table while RRF says W0.006; the mover hangs 41–75 mm below the anchor plane and its height varies 5–14 mm over ±300 mm moves, with in-plane error ≤ 0.07 mm (earlier sessions zeroed gravity for this reason).

## Limitations

Finding 1's consequence uses step totals applied as a slow ramp in the headless world, not timed `.serial` playback through `KlipperMcuCommandPlayer` (same fixed 2π/3200 step angle, so the static result carries over). Large-move sweep uses static settles with linear ramps; speed and trajectory feasibility untested. Finding 3 reproduces the layering decision from code; no full Autocal job.

## Suggested follow-ups

1. Catalogue-wide test comparing Klipper rotation_distance·MA/2π with RRF R for every machine pair, plus guy wire and minimum force.
2. Substitute placeholder pins in the Klipper batch compile, or ship real pins in the unlayered slideprinter config.
3. Decide whether `--find-radii` may change the physical machine; document it and give HP5, HP5r and COPacabana a clear error or unlayered radius search.
4. Speed feasibility: a sudden velocity jump made the U = 4 axis on HP4 and HP5r slip at ≈ 6 rev/s with 1 N·m holding torque; check whether RRF's 300 mm/s (M203) on these presets is achievable in the simulator.
