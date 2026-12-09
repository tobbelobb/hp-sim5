# Pilot results (2026-12-09)

Two runs of `pilot.json` on Colab. Artifacts are in `gdrive://hp-sim5-artifacts` under the run IDs below. The first attempt failed in both runs before collection; see "Runner" below.

| Run | Outcome |
| --- | --- |
| `a14tp-stock-z0-p231-s1` | Completed in 640 s. 11 probes, 44 levels, 2,814 trace rows. |
| `a14tp-soft-z20-p481-s1` | Autocal stopped during the checked bootstrap: `equal_strain_4` saved 0 sweeps. All six compliance probes aborted because a held anchor drifted 0.06–0.07 mm. |

## Stock run against the design

- **H1, parity:** passes. At the 4 shared reads the probe and data-point corrections are identical.
- **H2, completeness:** passes. 44/44 levels are traced and carry `drum_stored_rest_m` on every axis.
- **H4, bound:** holds. Traced and untraced sensor increments differ by at most about 0.0001 mm.
- **H3, truth:** unresolvable in this cell. Scored as designed, against the quiet-window means Autocal uses, every arm misses truth by 1–4% per step: about 0.01 mm on loading and 0.04 mm on the return.

  | Arm | Window-mean RMS (mm) | Same-instant RMS (mm) |
  | --- | --- | --- |
  | traced | 0.02508 | 0.00279 |
  | untraced | 0.02512 | 0.00280 |
  | raw | 0.02527 | 0.00284 |

  The miss comes from the encoder average, not the simulator.
  - The truth sample is taken with the window's last encoder sample. Pairing it with that sample gives the same-instant column (33 sensor steps, maximum 0.0069 mm), near the encoder's 0.005 mm quantization. Held axes give 0.0036 mm RMS.
  - Over the five sweeps (40 points, 1.26 m of arc per axis), drum storage follows `raw_angles_deg × 30 mm` with slope 0.99991–0.99996 and 0.004–0.007 mm residual RMS.
  - After every probe force step, the sensor drum overshoots by 0.05–0.12 mm within 28 ms. It then relaxes at about 0.005 mm per 50 ms for about one second, within the collector's quiet threshold. The window mean therefore sits 0.010–0.024 mm short of the final reading, opposite in sign to the step.
  - On held lines, the window-mean motion is 0.01–0.03 mm, a few encoder counts. The earlier "62%" ratio was this lag plus quantization.

  The same lag affects Autocal's settled compliance estimator, independently of A14: loading and unloading steps lose 2–4% of their arc, and the second loading step about 0%. Replacing each traced level's window mean with its last sample moves the settled EA from 19,675.0 N to 19,635.8 N: from +1.49% to +1.29% of truth. Unloading moves from +1.42% to +1.12%, and joint L1/L3 from 37,951 N to 37,958 N. The lag explains a small part of the settled bias; most of it has another cause. Both are outside this study's scope.

  The traced and untraced arms differ by at most 0.00008 mm. They cannot be ranked against a 0.0028 mm floor over 33 steps.
- **H5, estimators:** traced and untraced settled EA are 19,675.0 and 19,673.8 N, against a true per-path EA of 19,386.6 N. Joint L1/L3 gives about 37,950 N in both arms and is not export-acceptable.

## Runner

Colab VMs have no Rust toolchain. `scripts/build_test_artifacts.build_headless_physics` runs `build_native_physics.mjs --ensure`, which calls `rustc` before checking freshness, unless `HP_SIM5_NATIVE_ENGINE` is set. The runner ships a prebuilt engine and probes it, but does not set that variable. `run_cell.py` sets it when `rustc` is absent, so the grid was unaffected. The runner now sets it on Colab itself, and passes it to experiments (`src/python/hp_sim5_sim/colab.py`, `runner.py`). Before that fix, every native headless run on Colab since 2026-12-03 (`722d96cb`) would have failed at the same step.

## Revisions before the grid

Made after the pilot and before any grid run. `design.md` is unchanged otherwise.

1. **Soft line dropped.** EA ÷ 10 stops Autocal before the first probe completes, so it cannot test the probe estimators. The grid is stock-line only: prewind {0, 20 N} × probe multiples {`2,3,1`, `4,8,1`} × seeds 1–3, plus a repeat of (20 N, `4,8,1`, seed 2). That makes 13 runs, with IDs `a14tpg-*` so no pilot ID is reused.
2. **H3 is scored with same-instant pairing.** Each arm's material correction (arm − raw) is added to the encoder increment taken at the truth sample's instant. Window-mean errors are still reported, as a secondary measure.
3. **H3 gets a power rule.** A cell is `unresolvable` when the mean arm separation `|untraced − traced|` is below twice the standard error of the mean traced error.
   - Otherwise the paired gain `|e_untraced| − |e_traced|` is bootstrapped over probes, with 10,000 draws and a fixed seed.
   - The verdict is `fail` if its 95% interval lies wholly below 0, `better` if wholly above, and `pass` otherwise.
   - Expected outcome: default-force cells are `unresolvable`. Only the high-force, prewound cells can approach a resolvable separation of about 0.001 mm.
4. **H6 also compares the pilot with its grid twin.** `a14tp-stock-z0-p231-s1` is compared with `a14tpg-stock-z0-p231-s1`; the pilot ran with 2 workers, the grid with 6.
