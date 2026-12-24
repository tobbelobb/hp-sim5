# Why the HP4 logo print shows periodic red dots

**Question.** In the browser, an HP4 logo print with line layering on scored 66 and showed red dots repeating along the perimeters. Do they come from a firmware setting, motor cogging, servo tracking or something else, and is it something a real machine would do?

**Answer, in the simulator.** The dots come from line layering. The simulator winds each spool turn at a constant radius and then climbs one 2 mm layer in a ~4° ramp. RRF's `M666 Q` assumes a smooth spiral. The gap between these two models is a line-length error that repeats once per spool revolution: 1.57 mm peak to peak at the spool, 0.78 mm at the effector ([`layer_mismatch.py`](evidence/layer_mismatch.py)). Red starts at 0.5 mm. With layering off, the same open-loop print scores 98.7 with no red at all. Cogging and the open-loop motor model are therefore not the cause. Closed loop on the ODrive drives adds a second, separate error: the servo lags at corners.

## Runs

Complete `Hangprinter_logo6` print, RRF, native solver, collisions off, revision `cbde4809`. Raw outputs are in [`runs.jsonl`](evidence/runs.jsonl) and [`phase.jsonl`](evidence/phase.jsonl).

| Machine | Motors | Score | Red extrusions | Contour RMS | Red when the spool is at its worst angle vs its best |
| --- | --- | --- | --- | --- | --- |
| hp4_w_line_layers | open loop | 65.5 | 13.2% | 0.35 mm | A 35/7%, B 37/6%, C 49/5% |
| hp4 | open loop | 98.7 | 0% | 0.010 mm | flat |
| hp4_w_line_layers | closed, ODrive | 45.6 | 20.2% | 0.85 mm | A 35/14%, B 40/13%, C 54/10% |
| hp4 | closed, ODrive | 78.6 | 2.2% | 0.17 mm | flat (1–3%) |

Short 40 s runs: closed loop with perfect servo tracking, or with 10× faster servos, scored the same as open loop (66.9). Only the ODrive drive as configured differs.

- **Layering.** Red is spread evenly along the path. It is not concentrated near segment starts or stops: 12–16% red at every distance from a G-code vertex. It locks to spool angle: on each of the lower spools, red rises sharply in one 10–20° window. A control phase with no physical meaning stays at 10–18%. The worst points sit at fixed line lengths, so consecutive perimeters turn red at the same places. That is the regular pattern seen in the browser.
- **ODrive.** Red appears only within 5 mm of a G-code vertex (10% red at 0–2 mm, 1.8% at 2–5 mm, 0% beyond). The servo following error has a median of 0.23 rad (`servoError`). The drive lags behind its target and cuts corners. It does not lock to spool angle.

## Is it realistic?

- The mechanism is real: discrete winding layers versus a smooth buildup model. The size is not. The `hp4_w_line_layers` preset winds a 2 mm line one turn per layer, as on a spool exactly one line wide, which gives `Q = 2/π ≈ 0.64 mm`. RRF's own example (0.5 mm line on an 8 mm-wide spool) gives `Q ≈ 0.008 mm`, about 80 times less. There, about 16 turns sit side by side at one radius, so the once-per-revolution error mostly disappears. What remains is a slow error spread over a whole layer, metres of line. In a print it would show up as a smooth distortion, not as dots. No real HP4 spool winding has been measured to confirm this.
- ODrive corner lag follows from the configured position-only loop (`pos_gain` 47/s, about 20 ms lag, no velocity feedforward modelled). It is plausible for an ODrive running that config. Whether HP4 firmware sends feedforward was not checked.

## Resolved follow-up: headless `printContact` instability

At revision `cbde4809`, enabling `printContact` (the browser's Collisions toggle) in the headless world went unstable within the first 40 s (effector up to 2.6 m/s and contour RMS 14–55 mm, with layering on or off and in open or closed loop). The browser print did not show this because the browser lifted `hp4.usda` by 150 mm via `hp-sim-3d/app/printInstallation.js` before baking, whereas headless runs loaded raw `public/usd_scenes/hp4.usda` whose lower cables dropped below Z = 0 and snagged on the bed edge (up to 4 line contacts). Baking the clearance lifts directly into `public/usd_scenes/*.usda` and removing `printInstallation.js` (PR #291) resolved the divergence: the same 40 s `hp4_w_line_layers` open-loop run with `--contact` now stays at 0.326 m/s peak, 0.266 mm contour RMS, 0 missed steps, score 74.3.

## Reproduce

```sh
node research/output/session-2026-12-24-logo-red-dots/evidence/logo_red_dots.mjs --machine hp4_w_line_layers --open-loop --dump /tmp/lrd/ll_open > /tmp/lrd/ll_open.json
.venv/bin/python research/output/session-2026-12-24-logo-red-dots/evidence/analyze.py /tmp/lrd/ll_open
.venv/bin/python research/output/session-2026-12-24-logo-red-dots/evidence/layer_mismatch.py
```

Each print takes about 4 minutes on 2 vCPUs. The step dumps are about 60 MB each and are not kept.
