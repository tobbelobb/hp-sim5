# Consistency between machine definitions, firmware configs, compile/playback paths and the simulated plant

Investigation: `session-2026-12-23-find-consistency-bugs-between-machine-definitions-machines-shipp-6141967b`
Revision under test: `480087892310407c15b087ca8f45bf78e74c915a` (main). Nothing outside this directory was edited.
Environment: Linux x64, Node v26.13.0, `.venv` Python. Checked-in host RRF build `RRF/build/rrf_simulator`, Klipper submodule (`scripts/klipper_file.py` batch mode), `public/wasm/cable_solver.wasm` (built 10:48 today after the last solver source change at 10:41). The native addon was not used. No builds, servers or test suites were run.

**Evidence types.** All numbers are simulation results. No hardware was measured. Firmware outputs come from the real host planners through the documented user path, `scripts/compile_gcode.py`. They are scheduled by the browser's production players (`scripts/headless_commands.mjs`) and played in the production headless world (`hp-sim-3d/app/headlessWorld.js`, Wasm solver, catalogue scene). A few static checks drive the scene directly to firmware step totals (`reproducers/sim_pose_from_steps.mjs`). Statements about *why* something happens are marked as inference where I did not prove them.

Run every reproducer from this directory with `/home/torbjorn/repos/hp-sim5/.venv/bin/python`. Each one prints FAIL and exits 1 while the defect is present.

## Findings

### F1. CLI default `--machine hp4` (no layering) against the app's start-up state (HP4 with Line Layering on): motion is 1.5× too large, and the Squares print strays 493 mm *(confirms lead (c))*

- **Severity: high.** Two documented defaults disagree, and the result is grossly wrong physical motion with no error. A 100 mm X move goes 150 mm, and a 100 mm Z move goes 162.6 mm (`scratch` runs). The shipped Squares job, `public/gcode/draw_squares_bigger.gcode`, should stay inside ±600 mm in X/Y on the bed (Z within 0.2 mm). Played in the app's default state it spans X −1008…+922 mm and Z −176…+159 mm, so the nozzle dives through the bed. It deviates up to 493 mm from the intended path and ends 169 mm from home (`evidence/F1_squares.txt`). A 6-loop zigzag ends 370 mm off with 526 missed steps, because the spools fight each other (`evidence/F1_zigzag_layered.json`).
- **Likelihood: medium–high.** Two things guard against it:
  - `compile_gcode.py` prints "keep … Line Layering off in Settings" after compiling.
  - The in-app upload guide builds its command from the current toggle, so it suggests `hp4_w_line_layers` while layering is on.

  Neither guard catches a user who runs the script as its docstring shows, or with no `--machine`, and then uploads the file into a freshly opened app. The `.can`/`.serial` file carries no machine identity, and the app does not check it.
- **Confidence: high.** The same result comes from both firmwares (RRF X ratio 1.500, Klipper 1.500).
- **Cause:**
  - `scripts/compile_gcode.py:104` defaults to `--machine hp4`, and its docstring examples (`:7`, `:10`) also use `hp4`. In `machines/catalog.json` that is "Hangprinter version 4 without line layering": `config_hp4.g`, `R30 Q0`.
  - The app starts on the HP4 scene (`hp-sim-3d/app/appBootstrap.js:245`) with Line Layering checked (`hp-sim-3d/index.html:131`, `hp-sim-3d/app/appState.js:7`). That state is the catalogue machine `hp4_w_line_layers`, whose spool radius is about 47 mm when homed (`config_hp4_w_line_layers.g`: `R46.6045 Q0.6366`).
  - The ratio 46.6/30 ≈ 1.55 matches the measured 1.50–1.63.
- **Reproducer:** `reproducers/repro_cli_default_machine_vs_app_layering.py [--firmware klipper]` (~10 s, exit 1). It reads the CLI default and the app defaults from the source, then compiles `G28; G1 X100 F3000` with the CLI default. Output (`evidence/F1_rrf.txt`, `evidence/F1_klipper.txt`):

  | played on hp4.usda | final displacement (mm) | expected |
  |---|---|---|
  | layering off (what the CLI machine means) | [100.006, −0.003, 0.008] | [100, 0, 0] |
  | layering on (app start-up) | **[149.996, −2.259, 1.836]** | [100, 0, 0] |

- **Novelty:** the program listed this as an unconfirmed lead. It is not in `research/catalog.md`, the topic notes or the GitHub issues. Earlier work checked layered presets only with matching configs (2026-11-19 playback-paths session; 2026-12-11 F1 was a Klipper radius typo).

### F2. A single move at the shipped firmware speed limit drops the HP4 / HP5r effector about 600 mm. Spool targets change once per 2 ms frame, so the simulated motor slips at ≈6 rev/s.

- **Severity: high (wrong physical behaviour).** Both shipped firmware configs allow 300 mm/s:
  - RRF `M203 X18000 Y18000 Z18000`: `config_hp4.g:68`, `config_hp5_pulley_reduced.g:70`.
  - Klipper `max_velocity: 300`: `printer-hp4-linux-mcu.cfg:9`.

  On the 4:1 top axis (HP4 D, HP5r I) a 300 mm/s vertical move needs 6.37 spool rev/s. Compiled and played through the production path, `G28; G1 Z400 F18000` misses about 640 steps on the top spool. The effector ends at Z −204 mm instead of +400 mm, an error of −604 mm (RRF; Klipper −601 mm). At 270 mm/s it lands at +400.02 mm. Other combinations pass: layered HP4 (4.1 rev/s, larger drum) and HP3 (1:1).
- **Why it is wrong and not motor physics (proved by a diagnostic, mechanism partly inferred):** I replayed the *same* firmware commands with the same motor and torque law, changing only how often the spool target is updated. Targets were linearly interpolated at 1 ms or 0.5 ms instead of 2 ms (`scratch/play_interp.mjs`). The move then lands exactly at +400.019 mm (`evidence/F2_interpolation_diagnostic.txt`). Raising the solver's physics substeps does **not** help (−204.0, −204.0, −203.1 mm at 1, 2 and 4 substeps), because the target still changes only once per frame:
  - `RemoteSpoolSystem` sets `commandedAngle` once per frame (`hp-sim-3d/app/remoteSpoolSystem.js:444`). The players schedule one `Move` per 2 ms (`headlessWorld.js:45` requires 0.002 s).
  - The open-loop detent force uses `phase = wrap(angle − target)` (`src/wasm/cable_solver/src/engine.rs:3017`).
  - At 6.37 rev/s with 50 pole pairs, the target therefore jumps about 230° electrical per frame. Inference: averaged over the frame, the available detent torque shrinks to about sinc(115°) ≈ 0.45 of the 1 N·m holding torque. The scene's viscous term (`dampingCoeff 0.011` × 40 rad/s ≈ 0.44 N·m, `hp4.usda:34`) then leaves no margin for the line load.

  A real driver steps at about 20 kHz, so its field has no such staircase. Motor strength ×4 also avoids the slip. With 0.5 ms updates the plant's own limit lies between 6.4 and 10.6 rev/s (F30000 still fails with interpolation), so only the 2 ms update rate puts it below the configured speed.
- **Likelihood: medium.** The shipped presets stay at or below 3.2 rev/s per spool. I scanned the logo6 hp4 and hp5r `.can` with the production scheduler (`scratch/frame_rate_scan.mjs`), so presets are safe. A user hits it with any job or console move that travels mostly vertically at more than about 280 mm/s: `G1 Z… F18000`, a fast raise or park, or a jog. The voice says "skipped step" and the effector falls.
- **Confidence:** high for the outcome (both firmwares, two machines). High that the 2 ms update rate is decisive (diagnostic). Medium for the torque-budget explanation.
- **Reproducer:** `reproducers/repro_config_max_speed_exceeds_scene_motor.py [--machine hp4|hp5_pulley_reduced] [--firmware rrf|klipper]` (~10 s, exit 1). It reads the speed limit from the config and runs at 0.9× and 1.0× of it. Results for five runs are in `evidence/F2_runs.txt`: hp4 RRF −604.0 mm, hp4 Klipper −601.2 mm, hp5r −604.0 mm; hp4_w_line_layers and hp3 pass.
- **Novelty:** the 2026-12-11 consistency session left "speed feasibility" as unchecked follow-up 4. It noted that a ramp with a sudden jump slipped the 4:1 axis near 6 rev/s. That was not verified through the firmware path, and the cause was not found. Not in the catalogue or issues. `research/topics/coupled-cable-solve-gaps.md` §1–2 discusses pull-out *within* the solve, which is a different mechanism.

### F3 (low). Four High Anchors: the firmware asks for line tension that an all-top-anchor machine cannot hold, so with flex compensation on the mover sits 0.3–0.37 mm high

- **Severity: low.** Sub-millimetre and nearly constant, but a clear config–plant contradiction:
  - All four anchors are above the mover (`M666 A2`), so the only tension is gravity: `W0.108` gives 1.06 N in total.
  - The configs still require at least 3 N per axis: `config_skycam.g:33` `M666 I3.0`, and Klipper `winch_min_force: 3.0` in both skycam cfgs.
  - With the shipped `M666 V1 F1` (`:32`), RRF reels in the stretch for that unattainable tension, which lifts the mover.
- **Measured** (RRF plan, motors pinned to the command; `evidence/F3_skycam.txt`):
  - shipped: Z error +0.331, +0.305 and +0.365 mm at (300,0,0), (0,−300,300) and (0,0,600);
  - flex off: ≤ 0.089 mm;
  - same config with `I0.3`: ≤ 0.041 mm.

  Changing the mismatched D guy wire (398.9 → 528.3) has no effect. The *mechanism* (reel-in of home stretch at an infeasible minimum force) is an inference from these controls.
- **Likelihood:** anyone simulating Four High Anchors with the shipped config. It is not noticeable without measurement.
- **Reproducer:** `reproducers/repro_skycam_min_force_unrealizable.py` (~25 s, exit 1).
- **Novelty:** the 2026-12-11 session measured skycam only with flex off (≤ 0.14 mm) and called its guy-wire mismatch negligible. Not reported before.

## Negative results (checked, consistent or judged intended)

- **Static RRF ↔ Klipper parameters at HEAD.** I reran the 2026-12-11 comparison (adapted parser for `intrinsic` EA, plus strained-storage and flex-enable checks; `scratch/rrf_vs_klipper.py`, output in `evidence/rrf_vs_klipper_head.txt`). All pairs agree on anchors, anchor mode, U, N, W, S, X, Q, K, V/strained storage, T, Z, B, P and rotation_distance. The exceptions are the known minor ones: hp3 D guy wire, 2.5 N vs 3 N minimum force, and hp3 layered 246.2000 vs 246.2035.
- **Klipper step pins, microsteps, full steps and extruder.** Every cfg matches the upload map `STEP_PIN_AXIS_MAP`, has no inverted dir pins, and uses 16×/200 steps. Extruder settings are 33.5 mm with pin gpio24, except the AVR slideprinter cfg (not catalogued). RRF `M584`/`M569` maps contain no S0 in catalogued configs. Each player's hard-coded extruder mm/step matches its own firmware config (RRF 1/95.922, Klipper 33.5/3200), although the two firmwares differ from each other by 0.42 %.
- **RRF vs Klipper compiled motion for the same G-code.**
  - One 300 mm move on hp4: final steps within 1 µstep.
  - Six zigzag loops spanning ±400–1000 mm on hp3, hp4, hp5 and hp4 layered: within 2 µsteps.
  - Homing and stretch reel-in variants: G28; G28+M666 F1; G28 twice; F0→F1; F1 mid-job; re-home away from origin. All agree within 1 µstep.

  The one divergence is a job without G28. RRF refuses it ("insufficient axes homed"), while Klipper plays it without reeling in the home stretch. That follows the documented behaviour of `7c3fa7db` and is low impact.
- **Plant vs firmware with shipped flex compensation on, stepper model:**
  - hp3, hp4, hp5 and hp5r land within 0.043 mm at 300–600 mm targets;
  - cubecorners within 0.25 mm (known tilt);
  - copacabana within 0.9 mm (known payload-sag discrepancies).

  A strained-storage round trip (hp4 zigzag RRF → plant) returns within 0.013 mm unlayered and 0.005 mm layered. Data: `evidence/flex_sweep.jsonl`.
- **Layered machines (not covered by earlier sweeps).** The firmware's continuous buildup model (R, Q = 2/π) is compared with the plant's discrete layers plus ramp, using the scene's stored 1, 2 and 4 m:
  - spool-side deviation up to 1.6–2.0 mm within a turn, mean −0.28…−0.42 mm over ±10 turns (`scratch/spool_curve.mjs`);
  - hp4 layered X sweep ±500 mm: oscillating error ≤ 1.16 mm (`evidence/layered_sweep.jsonl`).

  This is discrete-versus-continuous winding. The homed R values were evidently fitted to the plant (47.0 vs 46.6, 39.0 vs 39.18, 59.0 vs 58.7 mm), so I judge it intended modelling and do not report it. hp4 and hp5 layered declare R 46.6045 vs 46.618 for identical 2.0 m stored spools, a 0.03 % difference, which is negligible.
- **Scene vs firmware details.** Scene lines per axis match N everywhere (hp4 2/2/2/3, hp5 and hp5r 2/2/2/2/4, skycam 2/2/2/2). Copacabana's scene spool flattening 3.062e-7 m/N equals K/R = 0.015/49, and its initial storage tensions equal T/Z.
- **Shipped RRF presets are fresh.** Recompiling Squares for hp4, hp4 layered, hp3 and hp5r with `compile_machine_commands`' preheat path gives byte-identical `.can` files. Klipper `.serial` files are not byte-reproducible, so I did not compare them further.
- **Research tooling** passes layering explicitly or derives it from the catalogue, so the F1 mismatch is user-facing only.
- **Not developed:** every hp5-family RRF config prints "axes are no longer homed" while `config.g` runs. G28 clears it, and I saw no effect on motion.

## Reproducer and evidence index

| Finding | Reproducer | Evidence |
|---|---|---|
| F1 | `reproducers/repro_cli_default_machine_vs_app_layering.py` | `evidence/F1_rrf.txt`, `F1_klipper.txt`, `F1_squares.txt`, `F1_zigzag_layered.json` |
| F2 | `reproducers/repro_config_max_speed_exceeds_scene_motor.py` | `evidence/F2_runs.txt`, `F2_interpolation_diagnostic.txt` (`scratch/play_interp.mjs`) |
| F3 | `reproducers/repro_skycam_min_force_unrealizable.py` | `evidence/F3_skycam.txt` |
| helpers | `reproducers/play_commands.mjs` (production-world playback of scheduled firmware commands), `sim_pose_from_steps.mjs`, `_common.py` | `evidence/layered_sweep.jsonl`, `flex_sweep.jsonl`, `rrf_vs_klipper_head.txt` |
