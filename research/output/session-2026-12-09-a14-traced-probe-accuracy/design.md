# A14 traced-probe accuracy: design

Written before any run of this study. Results go in `report.md`; deviations from this design are listed there.

## Question

PR #187 gives compliance probes the sweep's own winding replay when their levels record a trace place ("traced"). Older probes replay their own cycle from an unknown start ("untraced" fallback). On simulated collections:

1. Does the traced material increment match the simulator's true stored-material change, and does it beat the untraced fallback and no conversion at all?
2. Does the fallback stay within its stated bound?
3. Do the probe compliance estimators change, and in which direction relative to the true EA?
4. Is a collection reproducible, so that a single run per cell and seed means something?

## Truth

Every probe level stores the simulator's force observation taken with its settled encoder sample. This change adds `drum_stored_rest_m` to each proximal strand: the unstretched material of that path on the drum. The rest material paid out on an axis is minus the change in its mean over the drum's parallel paths. Autocal never reads this field.

## Machines and grid

HP3, via `autocal.tools.imperfect_machine` seeds 1–3. Each seed moves the low anchors in height and the top anchor sideways, and scales every line's EA by a factor in 1 ± 0.2. The firmware keeps the catalogued anchors, so its configured `M666 S` is off by that factor, as on a real machine.

| Factor | Levels |
| --- | --- |
| Line | stock (scene EA 20,000 N × scale, `M666 S20000`); soft (both ÷ 10), a stress case for drum storage |
| Prewind | none; 20 N per strand in the scene, declared as `M666 Z = U·N·20 N` (known S6 prewind) |
| Probe force multiples | default `2,3,1`; high `4,8,1` |
| Seed | 1, 2, 3 |

That makes 24 cells, plus a repeat of (soft, 20 N, `4,8,1`, seed 2). Every run is headless full-auto with `--max-steps 1 --sweep-points 4` and no recording. Runs execute on Colab through `scripts/hp_sim5_run.py`, and artifacts go to `gdrive://hp-sim5-artifacts`. A two-run pilot of the grid's corners checks the pipeline first. The pilot is not pooled with the grid unless it is reproduced exactly.

## Arms

Every arm scores the same dataset, so collection noise cancels in the comparisons:

- **traced**: the shared trace replay (`_traced_probe_material`) at the configured model.
- **untraced**: the probe-local replay from an unknown start (`_probe_material_lengths`). Held lines use the instantaneous conversion at the step's higher sensor force, as the untraced estimators do.
- **raw**: the encoder increment, with no storage conversion.

*Revised after the PR #187 review:* both arms are now scored through the production `ProbeMaterial`. Traced uses the shared replay. Untraced uses the dataset without level trace places, which replays the whole probe cycle, all axes and settle samples, once. See [report.md](report.md#rescore-after-review).

## Metrics

Per adjacent probe step: the sensor-axis error of each arm against truth (mm), and the same for held axes. Per cell: RMS and maximum absolute error, and the paired difference `|e_untraced| − |e_traced|`. For each estimator (settled, continued, loading, unloading, joint), traced and untraced EA against the scene's true per-path EA.

## Hypotheses and decision rules

- **H1, parity.** At every read shared by a probe level and a data point, the traced probe correction equals the data point's. Pass: maximum difference exactly 0 in every run.
- **H2, completeness.** Every probe level is traced and carries truth on every axis. Any run where this fails is reported and excluded from H3–H5.
- **H3, truth.** Traced sensor error RMS is no larger than untraced in every line × prewind × probe cell, pooled over seeds. Expected magnitudes, from `rho = 1/(1 + T/EA)`:
  - stock: below 0.001 mm, so all three arms should agree to within encoder resolution (RRF reports 0.01°, 0.005 mm of line at R = 30 mm).
  - soft with high probe force: the arms separate by about 0.01 mm. Untraced and raw should then show the larger error.

  Failing H3 in any cell counts against the PR's claim and gets investigated before merge.
- **H4, bound.** For every step, `|untraced − traced| ≤ (1 − rho_min)·|raw|`, where `rho_min` is the lower of `rho` at the probe's highest force and the prewound base `rho_init`. Pass: no violation.
  - *Revised after the PR #187 review:* net displacement `|raw|` is not a bound when a line reverses within a step. H4 now uses accumulated motion on every axis; see [report.md](report.md#rescore-after-review).
- **H5, estimators.** Traced and untraced EA differ by less than the run-to-run spread across seeds in stock cells. In soft cells the difference is reported with its sign relative to the true EA. No pass/fail threshold is pre-set, because other phenomena (friction, cogging, the uncalibrated anchors) bias both arms equally.
- **H6, reproducibility.** The repeated cell gives an identical trace motion hash. If it does not, the spread between the two runs becomes the noise floor for H5.

## Known limits

- One machine family (HP3, U = 1).
- `--max-steps 1` gives 5 sweeps and about 8 probes per run, which caps per-cell sample size.
- The soft line is a stress case, not a claim about real Hangprinter line.
- The level's force observation is taken with the last quiet encoder sample, while its `mu_deg` is the mean of the quiet window. Motion within that window is below the collector's settling threshold.
