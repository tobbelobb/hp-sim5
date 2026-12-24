# User-facing bugs in hp-sim5's input paths (G-code compile, reference path, config defaults)

Investigation: `session-2026-12-23-find-user-facing-bugs-probe-how-the-simulator-and-its-cli-config-856a88de`
Revision under test: `480087892310407c15b087ca8f45bf78e74c915a` (main). Working tree clean apart from this program's directory.
Environment: Linux x64, Node v26.13.0, Python 3.14.4 (`.venv`), the checked-in host RRF build `RRF/build/rrf_simulator`, the Klipper submodule. No build, browser, dev server or full test suite was run. Nothing outside this directory was edited.

**Evidence types.** Every number below comes from running real code. F1 and the arc control run the shipped host RepRapFirmware and Klipper planners through `scripts/compile_gcode.py`, which is the documented user path. F2 and F3 run the shipped browser module `parseGcodeText` and `QualityMonitor` under Node. None of it is hardware measurement. The "perfect print" in F2 is a synthetic input: samples placed exactly on the path the firmware executes.

## How the user paths work today

The browser plays only firmware output, either RRF `.can` or Klipper `.serial`. Uploading a `.gcode` file does two things: it opens a guide that tells the user to run `scripts/compile_gcode.py`, and it keeps the G-code as the **reference path**. The app draws that path and scores print quality against it (`commandJobController.js:497-529`, `inspectionToolsController.js:187-267`). So there are two parsers for one user file:
- the firmware's own parser, which decides the motion;
- `parseGcodeText`, which decides the reference overlay, part bounds, progress and quality score.

The old direct G-code upload player (`moveCommander.js`), which the 2026-11-18 and 2026-11-19 hunts studied, no longer exists.

## Findings

### F1. `compile_gcode.py` drops all extrusion from G-code that does not heat the tool, then reports success. This includes the repository's own example jobs.

- **Severity:** wrong output, and silent for short jobs. The command exits 0, prints `Wrote …` and tells the user to upload the file. The print has motion but no filament.
- **Likelihood:** high for Hangprinter users. Hangprinter start G-code often heats outside the file. All shipped example G-code works this way: `public/gcode/Hangprinter_logo6.gcode`, `clay_chair.gcode`, `draw_squares*.gcode` and the Logo2 files contain no `M104`/`M109`. Slicer files that contain `M109` are not affected.
- **Confidence:** high that it happens. Medium that maintainers will call it a bug (see Novelty).
- **Cause:** `scripts/compile_gcode.py:132` calls `compile_rrf(args.gcode, machine['rrf_config'], target)` with the default `preheat=False` (`:32`, `:39-41`). The catalogue compiler compiles the same files with `preheat=True` (`scripts/compile_machine_commands.py:19`; documented in `hp-sim-3d/README.md:300`). The host RRF then refuses cold extrusion. Its warning `Tool 0 was not driven because its heater temperatures were not high enough` is rate-limited in `RepRap::Spin` (`RRF/ReprapFirmware/src/Platform/RepRap.cpp:796-801`), so a short job finishes before any warning is printed. Nothing in `compile_gcode.py` checks that a job with E words produced extruder packets. It only checks for an empty file (`:136-140`).
- **Reproducer:** `.venv/bin/python reproducers/repro_compile_gcode_cold_nozzle.py` (~13 s, exits 1). Output is saved in `evidence_F1.txt`:

| Input | Path | Exit | Extruded | Expected |
|---|---|---|---|---|
| 5-line job (`G28`, `M83`, two `G1 … E2`) | `compile_gcode.py --firmware rrf` | 0 | **0.000 mm**, 0 warnings printed | 4.000 mm |
| same file | `compile_gcode.py --firmware klipper` | 0 | 3.999 mm (Klipper config has `min_extrude_temp: 0`) | 4.000 mm |
| `public/gcode/Hangprinter_logo6.gcode` | `compile_gcode.py` (README usage) | 0 | **0.0 mm**; 487 firmware warnings mixed into planner output | — |
| same file | shipped catalogue preset `Hangprinter_logo6_hp4_no_buildup.can` (`compile_machine_commands.py`, preheat) | — | 49,708.5 mm | — |

  Extrusion is read from the decoded `.can` extruder steps (`M92 E95.922`, `M584 E44.0` in `config_hp4.g`). The Klipper value comes from the production player via `scripts/headless_commands.mjs`. So one input gives three different answers depending on the path: RRF CLI, Klipper CLI, or the RRF catalogue compiler.
- **Novelty:** Seen before and not reported. The 2026-12-22 firmware session (`…-e767825c/report.md:188`) listed "Cold nozzle: RRF compiles a job without E if nothing heats the tool, and prints a warning" under *checked and not reported*. I think it should be reopened, for three reasons:
  1. Short jobs print **no** warning.
  2. Long jobs exit 0 and print a success message, with the warnings buried among the planner output.
  3. The repo's own example files and the catalogue compiler handle the same input differently.

  Not in `research/catalog.md`, the topic notes or the GitHub issues.

### F2. The reference path and quality reference drop `G2`/`G3` arcs that the RRF compile path executes

- **Severity:** wrong output. The reference overlay, progress and quality score are wrong for any arc-fitted file. It is silent.
- **Likelihood:** medium. Arc fitting is available in PrusaSlicer, OrcaSlicer, ArcWelder and CAM/laser tools. The RRF compile path accepts these files without complaint. The Klipper path refuses them with a clear message (`scripts/klipper_file.py:22-24`).
- **Confidence:** high.
- **Cause:** `hp-sim-3d/app/inspectionToolsController.js:62`: `if (!(letter === 'G' && (code === 0 || code === 1))) continue;`. Arcs are skipped and the parser position is **not** advanced, so the next `G1` is drawn from the arc's start point. Its extrusion is also lost.
- **Firmware control:** `.venv/bin/python reproducers/rrf_arc_check.py` exits 0. For each CAN address, RRF's sum of |steps| for `G3 X20 Y10 I0 J10` matches a 50-segment polyline of the same arc (C motor: 494 = 494). It differs from the chord (C motor: 408). So the arc is real motion in the compiled print.
- **Reproducer:** `node reproducers/repro_reference_overlay_drops_arcs.mjs` (<1 s, exits 1). Output is saved in `evidence_F2.txt`. The input is a 40 × 40 mm rounded square with 10 mm corner radius: 4 lines and 4 `G3` arcs, 7.142 mm of filament, 142.83 mm long.

| | Reference from arc file | Reference from equivalent polyline (control) |
|---|---|---|
| segments | 4 | 132 |
| reference filament | **4.000 mm** (−44 %) | 7.142 mm |
| max distance from executed path to reference | **7.654 mm** | 0.000 mm |
| quality score of a perfect print | **13.84** | 100.00 |
| progress at end | **178.5 %** | 100.0 % |
| "within 0.5 mm" | **17.2 %** | 100.0 % |
| contour max | 27.229 mm | 0.000 mm |

- **Same root cause, rarer inputs** (spot checks only, no separate reproducer). RRF executes both of the following, and the overlay mishandles them:
  - `N`-numbered lines: RRF moves normally; the overlay draws an **empty** reference.
  - `G20` inches: RRF scales by 25.4 (E steps 194.9 = 2.032 mm); the overlay draws the move in millimetres.
- **Novelty:** Partly known. The 2026-11-19 hunt (`…-1596692d/report.md:238`) saw that the overlay skips arcs. At that time it judged there was "no in-product contradiction", because the old upload player skipped them too. That player has since been replaced by firmware compilation, which executes arcs. The contradiction is new to the current architecture and was not reported. The 2026-12-22 app session listed G20 and line-number parsing as "not tested" (`…-51986402/report.md:195`).

### F3. For G-code without `M82`/`M83`, the reference path assumes absolute E but RRF extrudes relatively, so reference and print disagree on filament

- **Severity:** wrong output in the reference, progress and quality. The disagreement grows with file length.
- **Likelihood:** low to medium. Slicers almost always write `M82` or `M83`. Hand-written and generated files often do not. All shipped G-code declares a mode, so presets are not affected.
- **Confidence:** high on the numbers. On classification: RRF faithfully reproduces what the real machine does with these configs. The defect is that the app's reference parser assumes a different default than the firmware it now depends on.
- **Cause:** `hp-sim-3d/app/inspectionToolsController.js:27` (`extrusionAbsolute: true`) against `M83` in every shipped RRF config (16 of 16 configs; for example `RRF/run/vsd/sys/config_hp4.g:4`). RRF carries that `M83` into the file job. Klipper defaults to absolute (`klipper/klippy/extras/gcode_move.py:29`), so the two firmware paths also disagree on the same file.
- **Reproducer:** `.venv/bin/python reproducers/repro_overlay_extrusion_mode_default.py` (~2 s, exits 1). Output is saved in `evidence_F3.txt`. The job is `G92 E0` and then `G1 X10·i E i` for i = 1..10, with no M82/M83. RRF extrudes **55.000 mm**. The reference path holds **10.000 mm**, a 5.50× disagreement. The tool is preheated so that F1 does not interfere.
- **Novelty:** New in the current architecture. The 2026-11-18 finding #1 was the reverse: the old upload player defaulted to relative E while the overlay was absolute. That player is gone.

## Leads checked that turned out correct or out of scope (negative results)

- `parseGcodeText` handles all of these correctly: lowercase words, `;` and `(…)` comments, `G01`/`G00` (parsed as integer 1/0), `G91` with M83 or M82 (RRF's `G91` does not affect E, `GCodes2.cpp:600-606`, and the overlay agrees), `G92 E`, `G92 X`, and zero-length primes.
- Words without spaces (`G1X10Y10E1`): RRF itself reads `10E1` as 100 (exponent), so a no-space file moves to Y = 100 mm with no extrusion. That is the firmware's real parser, not a simulator defect. It is noted here because users could be surprised by it.
- `compile_gcode.py` argument handling: nickname case and whitespace, output extension check (case-insensitive, and the browser lower-cases too), output equal to input, missing output directory, empty or comment-only jobs (clear error), missing `G28` ("insufficient axes homed", clear error). The guide's default output name (`uploadGuide.js:44-50`) agrees with `Path.with_suffix`.
- `machines/catalog.json` against `catalog.js`: same lookup rules, no duplicate names or nicknames. For every non-layered catalogue machine, scene spool radii equal the firmware `M666 R` used by `configure_session` validation (`src/python/hp_sim5_research/configuration.py`).
- `scripts/headless_commands.mjs` without an RRF config still assigns HP4 extruder steps (address 44) to E. Extruder values are recognised by their fixed-point format, not their address.
- A new job clears the previous job's reference before loading its own (`commandJobController.js:332`), so an unmatched upload is not scored against a stale path.
- The URL parameters (`rerun_ws`, `perf`, `extended_autocal`, `gcode_ws`/`rrf_ws`, `research_ws`, `installation`) only control research and bridge features. None of them changes machine or physics settings.

## Observations not developed into findings (lower confidence or documented)

- **Default mismatch between the CLI and the app.** The README example `compile_gcode.py … --machine hp4` selects the *non-layered* HP4. The app starts with Line Layering **on** (`hp-sim-3d/index.html:131`). A `.can` carries no machine or layering metadata and the player does not check it. The CLI's final message does tell the user to switch layering off, and the in-app guide gives the matching nickname. I did not measure the size of the motion error. The headless world refused to start because the native addon is stale ("Native Rust physics build is stale"), and rebuilding it was out of budget. Inferred from configs only: the motion scale is about R_layered/R = 46.6/30.
- `findUploadedReference` (`uploadPresetConfig.js:59-74`) matches by substring. `cube_v2.can` silently picks a previously uploaded `cube.gcode` as its reference if `cube_v2.gcode` was not uploaded in this page load. The console logs the match.
- The file picker accepts `.json` (`index.html:175`), but only `*.hp5.json` is handled. Any other `.json` produces only a console warning.
- `EXTRUDER_MM_PER_STEP_RRF = 1/95.922` and the Klipper rotation distance of 33.5 mm are hard-coded in the players (`rrfFirmwareModel.js:3`, `klipperFirmwareModel.js:22`). This is fine for every catalogue config. A user who edits `M92 E` or `rotation_distance` would see extrusion scaled silently. This belongs to the same family as the known microstepping finding D3 from 2026-12-11.

## Reproducer index

All paths are relative to this directory. Run from any working directory. A nonzero exit means the defect is present.

| Finding | Command | Runtime |
|---|---|---|
| F1 | `.venv/bin/python reproducers/repro_compile_gcode_cold_nozzle.py` | ~13 s |
| F2 | `node reproducers/repro_reference_overlay_drops_arcs.mjs` | <1 s |
| F2 control | `.venv/bin/python reproducers/rrf_arc_check.py` (exits 0 = RRF follows arcs) | ~1 s |
| F3 | `.venv/bin/python reproducers/repro_overlay_extrusion_mode_default.py` | ~2 s |

`reproducers/rrf_capture.py` is a shared helper. It runs the host RRF exactly as `compile_rrf` does but keeps the CAN CSV, and it decodes `.can` files (the inverse of `RRF/csv2can.py`). Raw outputs are in `evidence_F*.txt`. The small scratch inputs and outputs used during probing are in `scratch/`.
