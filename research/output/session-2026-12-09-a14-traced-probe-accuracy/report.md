# A14 traced-probe accuracy: report

PR #187 changes how Autocal's compliance probes convert drum motion to rest material. Probes whose levels record a trace place now use the sweep's own winding replay ("traced"). Probes recorded before the change replay their own cycle from an unknown start ("untraced"). This study tests that change on simulated HP3 collections against simulator truth.

- Pre-registered design: [design.md](design.md).
- Pilot, and the revisions made before the grid: [pilot.md](pilot.md).
- Aggregate: [evidence/aggregate.json](evidence/aggregate.json).
- Code: [run_cell.py](run_cell.py), [make_manifest.py](make_manifest.py), [aggregate.py](aggregate.py).

## Result

- **H1 parity: pass.** At every trace read that a probe level shares with a data point, the traced correction equals the data point's exactly. That is 46 shared reads over 12 runs, with a maximum difference of 0.
- **H2 completeness: pass.** All 692 probe levels in the 12 completed runs are traced, and all carry simulator truth.
- **H3 accuracy against truth: unresolvable in all four cells, as the pilot predicted.**
  - At feasible probe forces, traced and untraced material differ by a mean of 0.00003–0.0003 mm per step.
  - The measurement floor is about 0.0025 mm RMS per step: simulator drum storage paired with the encoder at the same instant.
  - The arms cannot be ranked with these sample sizes. Neither arm is worse than no conversion by more than that floor.
- **H4 bound: pass.** The difference `|untraced − traced|` never exceeds `(1 − rho_min)·|raw|`. Across 489 steps, the largest difference is 29% of its bound.
- **H5 estimators.**
  - Traced settled EA is 0.004–0.027% above untraced in every run.
  - Across seeds, the settled estimate errs from −0.96% to +1.49% of the scene's per-path EA, which is two orders of magnitude more.
  - The change does not move the estimators detectably.
- **H6 reproducibility: pass.** Each of these pairs gives an identical trace-motion hash and identical EA estimates:
  - the repeated cell;
  - the pilot run (2 Colab workers, revision `11b0bee1`) and its grid twin (6 workers, `bab60c29`).

  Collections are deterministic, so one run per seed is meaningful.
- **Envelope.**
  - Probe multiples `4,8,1` (peak levels up to 28 N) reduce the probes kept per run from 11–20 to 6–17, because the held-anchor drift guard (0.05 mm) aborts more of them.
  - One of six high-force runs (`a14tpg-stock-z20-p481-s1`) failed: a fixed anchor drifted 1.62° (limit 1.5°) while the base force was being restored.
  - In the pilot, a line with EA ÷ 10 stopped Autocal before its first probe.

PR #187's claim holds in this form: traced probes use the same material coordinate as the sweep fit, exactly, and at no measurable cost in accuracy. The study does not show an accuracy gain. At Hangprinter probe forces against EA ≈ 20 kN, drum storage changes the sensor increment by under 0.002 mm. That is below what the simulated encoder can resolve.

## Setup

- **Machine and grid.** HP3, imperfect machines from `autocal.tools.imperfect_machine` with seeds 1–3: anchor shifts, and every line's EA scaled within 1 ± 0.2. The firmware keeps the catalogued anchors and `M666 S20000`. The grid crosses:
  - prewind: none, or 20 N per strand, declared as `M666 Z = U·N·20 N`;
  - probe force multiples: `2,3,1` or `4,8,1`.

  That gives 12 runs, plus one repeat. Each is a headless full-auto collection with `--max-steps 1 --sweep-points 4`, run on Colab (`colab-cpu-8c`, 6 workers, 47 min wall). Artifacts are in `gdrive://hp-sim5-artifacts` under the IDs in [provenance.json](provenance.json).
- **Truth.** `drum_stored_rest_m` from the simulator force observation, added for this study: the unstretched material on each drum. Autocal never reads it.
- **Arms**, all scored on the same dataset:
  - traced: the shared trace replay;
  - untraced: the probe-local replay from an unknown start;
  - raw: no conversion.

## Measurement floor and the deviation from the design

The design scored each arm against truth using the level's quiet-window encoder mean. The pilot showed that this measures something else (A17, below). After each force step, the drum relaxes for about 1 s inside the collector's quiet threshold. The window mean therefore lags the final reading by 0.010–0.024 mm, which is about 0.024 mm RMS in every cell.

The truth sample is taken with the window's last encoder sample. Pairing the two leaves the encoder quantization of 0.01°, about 0.005 mm, plus noise.

H3 therefore adds each arm's correction (arm − raw) to that same-instant encoder increment. It also uses a power rule fixed before the grid: a cell is resolvable only when the mean arm separation reaches twice the standard error of the mean traced error. The window-mean scores are kept as a secondary measure.

| Cell (prewind, probe) | Runs | Steps (probes) | Same-instant sensor RMS (mm): traced / untraced / raw | Window-mean RMS (mm), traced | Mean (max) arm separation (mm) | 2 SE (mm) | Paired gain, 95% CI (mm) | H3 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0 N, `2,3,1` | 3 | 153 (51) | 0.00267 / 0.00267 / 0.00267 | 0.0242 | 0.000026 (0.000079) | 0.00043 | [−0.000005, +0.000005] | unresolvable |
| 0 N, `4,8,1` | 3 | 96 (32) | 0.00248 / 0.00244 / 0.00256 | 0.0246 | 0.00031 (0.00085) | 0.00051 | [−0.00013, −0.000002] | unresolvable |
| 20 N, `2,3,1` | 3 | 162 (54) | 0.00245 / 0.00245 / 0.00246 | 0.0247 | 0.000027 (0.000085) | 0.00039 | [−0.000004, +0.000006] | unresolvable |
| 20 N, `4,8,1` | 2 | 78 (26) | 0.00260 / 0.00261 / 0.00277 | 0.0246 | 0.00025 (0.00043) | 0.00059 | [−0.00006, +0.00007] | unresolvable |

Held axes give 0.0027 mm at default force and 0.005–0.0055 mm at high force, identical across arms to 0.00002 mm.

**The one interval below zero.** In the 0 N, `4,8,1` cell, the paired-gain interval lies just below zero, which slightly favours untraced. The gain is `|e_untraced| − |e_traced|` per step. When the noise is much larger than the arm separation, its sign follows whichever way the step's residual leans, not the material law.

Split by direction, the mean same-instant residual in that cell is −0.0005 mm on loading and +0.0010 mm on unloading. Each has a standard error of about 0.0003 mm. The material correction truth would need is the negative of these.

| Direction | Correction truth needs (mm) | Traced (mm) | Untraced (mm) |
| --- | --- | --- | --- |
| Loading | +0.0005 | +0.0008 | +0.0006 |
| Unloading | −0.0010 | −0.0016 | −0.0011 |

In the 20 N, `4,8,1` cell, unloading needs −0.0013 mm. Traced gives −0.0013 mm and untraced −0.0009 mm, so traced is closer there.

The arms differ by about one standard error, and the two cells lean opposite ways. The power rule classifies both as unresolvable; that verdict was fixed before the grid and stands.

**Why the arms differ at all on loading,** where nothing is unknown: their winding-force inputs differ.
- The traced replay winds each trace row at the proximal strand tension recorded during the motion, the A3 station.
- The untraced fallback winds at the mean of the two commanded levels, divided across strands.
- During a torque step, the line winds mostly near the new, higher tension. The traced correction is therefore 1.07–1.68× the untraced one for the same loading step (median 1.33×, 5th–95th percentile 1.17–1.62×).
- That ratio is the A3 force-station correction at work. Simulator truth at this resolution cannot confirm or refute it.

## Threats to validity

- **One family, one simulator.** HP3 only (U = 1, N = 2–3). Simulator drum storage is the reference. Its storage law has its own T0 tests (S5/S6 package) but no hardware validation.
- **Small effect by construction.** No feasible cell has a large enough `(1 − rho)·arc` to resolve the arms. The soft line that would have provided one stopped Autocal.
- **Three seeds per cell, two in one cell.** The high-force, prewound cell lost seed 1 to the envelope failure, and the high-force cells keep fewer probes. Their pooled steps (96 and 78) are fewer than the default cells' (153 and 162).
- **Truth pairing.** The last trace sample stands in for the instant of the truth sample. The baseline level has no trace, so its window mean is used; these are the 11–20 `from_baseline` steps per run. The pilot's per-step comparison agrees to a maximum of 0.0068 mm.
- **Baseline trace place.** The grid predates the collector fix in which a probe baseline takes the trace place of the measurement it reuses. In the grid, the baseline carried a read 16–145 reads later.
  - On the pilot dataset, that moves baseline corrections by at most 0.0002 mm (`ProbeSpoolReplay` baselines against `dataset_spool_corrections` at the reused data points).
  - This is below the 0.0025 mm floor. It does not change any verdict, but H1's shared-read count would be higher with the fix.
- **Post-hoc revisions.** H3's pairing and power rule were changed after the pilot, using one run's data. Pre-registration therefore covers only the grid; [pilot.md](pilot.md) records the revisions.

## Findings outside A14

- **A17, compliance-probe settling lag** (tracked in the [map](../../../PHYSICS_implementation_map.md#a17) and the M8-X3 package, milestone `probe-settling`):
  - Present in every run: the window-mean RMS of about 0.024 mm against a same-instant floor of about 0.0025 mm.
  - On pilot seed 1 it shifts the settled EA by 0.2 percentage points.
  - Across the grid, the settled estimator errs from −0.96% to +1.49% of the per-path EA. Seed 1 without prewind is the outlier; the other 11 runs lie between −0.96% and +0.17%.
- **Runner:** native headless runs on Colab failed whenever the VM had no Rust toolchain, the case since `722d96cb`. This is fixed in `7f19ddcb`.

## Reproduce

```sh
.venv/bin/python research/output/session-2026-12-09-a14-traced-probe-accuracy/make_manifest.py
.venv/bin/python scripts/hp_sim5_run.py batch research/output/session-2026-12-09-a14-traced-probe-accuracy/full.json \
    --backend colab --high-mem --workers 6 --store gdrive://hp-sim5-artifacts --output full-results.json --summary
.venv/bin/python research/output/session-2026-12-09-a14-traced-probe-accuracy/aggregate.py \
    research/output/session-2026-12-09-a14-traced-probe-accuracy/full.json --fetch-dir output/a14-study/runs \
    --output aggregate.json --twin a14tpg-stock-z0-p231-s1=a14tp-stock-z0-p231-s1
```

`run_cell.py SCRATCH --analyse-only ...` re-scores a fetched run in about 7 s. The pilot run re-scored locally reproduces the Colab estimates exactly.
