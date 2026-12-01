# Time-Series Compliance System-ID, Controlled Live Ablations, Probe Scheduling & Friction Robustness

**Date:** 2026-12-01  
**Branch:** `autocal/timeseries-compliance-sysid`  
**Stopping criteria:** Unchanged (`autocal/stopping.py` untouched; `--patience 8`, default `HP5_GOOD_RMS_MM = 0.050 mm`).  
**Artifact preservation:** All 12 live runs (raw `sweeps.json` with full per-step compliance time-series `trace`s, `sweeps.headless/manifest.json`, `sweeps.full_auto_log.jsonl`, `truth.json`, `scene.usda`) are persisted on `gdrive://hp-sim5-artifacts` and mirrored locally in `output/experiments/<experiment_id>/`.

> **Live vs Oracle distinction:** Every table below strictly separates **Live Runs** (end-to-end autocal using only live estimated parameters, including live `M666 S` and unchanged stopping criteria) from **Oracle Refits** (offline diagnostic refits of the recorded dataset using true physical `EA`, never used during live collection).

---

## Executive Summary

1. **Controlled Live Ablations (Item 1 — Causality):**
   - **Motor friction alone (`4×` + stiction `0.25`, `h=0`, `0` bearing)** did **not** block early convergence: `hp5r` converged in **5 sweeps** (`good-fit`, `rms = 0.0061 mm`, `acc = 0.79 mm`, `rmsAnc = 0.55 mm`, `EA = 17,542 N` / `-2.5%`).
   - **Cable hysteresis alone (`h=0.35, τ_rec=90 s`)** pushed `rms` right up to the `0.050 mm` `good-fit` cliff (`0.0496 mm`, jumping `4.5×` after sweep 4) and degraded anchor error ~3× (`acc = 3.24 mm`, `rmsAnc = 2.16 mm`) while our time-series SLS estimator still recovered `EA = 17,479 N` (`-2.9%` vs legacy endpoint `-24%`).
   - **Wheel bearing friction alone (`0.002 Nm`)** doubled auto-tuned `force_mid` (`0.794 -> 1.556 N`) and induced a **`-5.84 mm` top-anchor Z bias** (`rmsAnc = 2.98 mm`) even at `rms = 0.0372 mm` (`good-fit`), persisting identically in the true-`EA` oracle refit (`-6.03 mm` top-Z bias). This arises from directional sheave tension loss across the 4:1 top-anchor pulley train vs 2:1 lower anchors.
   - **Combined full `hp5r_hyst_stickslip`** pushes `rms` above `0.050 mm` (`0.0715 mm` at 12 sweeps, `stable-estimate`), preventing `good-fit` and adding a `+13.7%` stiff bias to `subsweep` compliance probes (`20,462 N`) as combined motor + bearing friction resists loading steps.

2. **Probe Scheduling vs Cable Hysteresis (Item 3):**
   - Moving compliance probes from `subsweep` (after every sub-sweep, 45 cycles) to `sweep-end` (only after the final sub-sweep, 22 cycles) or `boot2 + sweep-end` (only 4 cycles) **monotonically reduced 12-sweep oracle geometry residuals**:
     - `subsweep` (45 probes): `0.0795 mm` (live `rms = 0.0715 mm`)
     - `sweep-end` (22 probes): `0.0751 mm` (**-5.5%**, live sw 12 `rms = 0.0619 mm`)
     - `boot2 + sweep-end` (4 probes): `0.0705 mm` (**-11.3%**, live sw 12 `rms = 0.0677 mm`)
   - Even more dramatically, `sweep-end` eliminated the combined-friction stiff bias in `EA`: `+13.7%` (`20,462 N`) → **`+3.6%` (`18,646 N`)** on `sweep-end` and **`-0.8%` (`17,857 N`)** on `boot2 + sweep-end`.
   - Under `sweep-end` on noisy `hp5r_hyst_stickslip`, `--compliance-probe-schedule adaptive` correctly kept probing (`rel_k_std > 0.05`), whereas on clean `hp3-ea08` it stopped after **2 probed sweeps (8 cycles)** and achieved **`EA = 16,001.7 N` (`+0.01%`)**, **`acc = 0.20 mm`**, `rms = 0.0023 mm`.

3. **Friction-Robust Measurement & Fitting (Item 2):**
   - **`--fit-sensor-force-offset` + `sweep-end` (`fric-offset-only`):** Live `EA = 18,149.8 N` (**`+0.83%`** vs `18,000 N` true!), `rms = 0.0594 mm` (-17% vs `full-subsweep`), **`acc = 1.90 mm`**, **`rmsAnc = 1.26 mm`** (best live full-`hp5r_hyst_stickslip` anchor accuracy across all arms).
   - **`--fit-sensor-force-offset` + `--adapt-friction-force-floor` + `sweep-end` (`fric-offset-floor`):** Raised `F_sensor` p10 from `1.08 -> 1.88 N` and median from `3.48 -> 6.05 N` within existing safety limits, cutting live `rms` by **25%** (`0.0715 -> 0.0537 mm`, within `0.0037 mm` of `good-fit`) and cutting lower-anchor (`A..D`) error in **half** (`1.08 -> 0.55 mm`). Trade-off: raising the baseline force floor also compressed compliance-probe force headroom, raising `EA` to `20,812 N (+15.6%)` and `top_dz` to `+2.68 mm` (`rmsAnc = 1.30 mm`).
   - **Next offline iteration enabled by preserved datasets:** Separate the geometry-sweep force floor from compliance-probe baseline force, and model directional sheave bearing loss $\Delta T_{\text{sheave}}$ (2:1 vs 4:1) to remove the remaining top-Z bias.

4. **Force-Dependent Stiffness `EA(F)` Detection (Item 4):**
   - Across all 12 linear-`EA` simulated live runs, `force_dependent_stiffness` reported **0 / 12 false positives** (`linear_within_uncertainty`, `confounded_by_friction_reversal`, or `insufficient_force_levels`), while unit tests confirm accurate `detected_stiffening` recovery (`ea_low`, `ea_high`, `d_ea_per_n`) on nonlinear-`EA` traces.

5. **Multi-Machine Time-Series E2E (HP3):**
   - `hp3-ea08` (`adaptive` + time-series): 6 sweeps, 2 probed sweeps, `sim = 3041 s`, `rms = 0.0023 mm`, `acc = 0.20 mm`, **`M666 S = 16,001.7 N` (`+0.01%`)**.
   - `hp3-hyst-stickslip` (`all` + time-series): 11 sweeps, `sim = 4450 s` (`-130 s` vs pre-timeseries `4580 s`), `rms = 0.0320 mm`, `acc = 1.41 mm`, **`M666 S = 16,781.9 N` (`-6.8%` vs pre-timeseries `-11.5%`)**.

---

## Complete 12-Run Results (`gdrive://hp-sim5-artifacts`)

### Table 1 — Controlled Live Ablations (HP5r seed 1, `EA_true = 18,000 N`, default `all + subsweep`)

| Experiment ID | Active Physics | Sweeps (Probed/Cyc) | Stop Reason | Sim (s) | Live RMS (mm) | Live Acc / RMS Anc / Top dZ (mm) | Live `M666 S` (`err%`) | Oracle RMS Anc (mm) | Oracle+dF RMS Anc (`dF`) | `EA(F)` Status |
|---|---|---:|---|---:|---:|---|---:|---:|---|---|
| `hp5r-ts-20261201-abl-clean-ea09` | `EA=0.9×` only | 7 (7/28) | `good-fit` | 3486 | 0.0369 | 1.15 / 0.76 / -1.15 | 17,468 (-3.0%) | 0.70 | 0.70 (`0.00 N`) | `linear_within_uncertainty` |
| `hp5r-ts-20261201-abl-motor-fric-only` | `4×` motor + stiction `0.25` | **5** (5/20) | `good-fit` | 2948 | **0.0061** | **0.79 / 0.55 / -0.79** | 17,542 (-2.5%) | 0.54 | 0.54 (`0.00 N`) | `linear_within_uncertainty` |
| `hp5r-ts-20261201-abl-hyst-only` | `h=0.35, τ=90 s` | 6 (6/24) | `good-fit` | 2762 | **0.0496** | 3.24 / 2.16 / -0.49 | 17,479 (-2.9%) | 2.48 | 2.13 (`+1.71 N`) | `confounded_by_friction_reversal` |
| `hp5r-ts-20261201-abl-bearing-only` | `0.002 Nm` bearing | 7 (7/28) | `good-fit` | 2718 | 0.0372 | **5.84 / 2.98 / -5.84** | 18,658 (+3.7%) | 3.09 | 3.09 (`0.00 N`) | `insufficient_force_levels` |
| `hp5r-ts-20261201-abl-full-subsweep` | All three combined | 12 (12/45) | `stable-estimate` | 4688 | 0.0715 | 2.18 / 1.40 / +2.18 | 20,462 (+13.7%) | 1.08 | **0.82 (`+1.57 N`)** | `linear_within_uncertainty` |

### Table 2 — Probe Scheduling & Friction-Robustness on Full `hp5r_hyst_stickslip` (seed 1, `EA_true = 18,000 N`)

| Experiment ID | Flags | Sweeps (Probed/Cyc) | Stop Reason | Sim (s) | Live RMS (mm) | Live Acc / RMS Anc / Top dZ (mm) | Live `M666 S` (`err%`) | 12-sw Oracle RMS (mm) | `EA(F)` Status |
|---|---|---:|---|---:|---:|---|---:|---:|---|
| `hp5r-ts-20261201-abl-full-subsweep` | default (`all`, `subsweep`) | 12 (12/45) | `stable-estimate` | 4688 | 0.0715 | 2.18 / 1.40 / +2.18 | 20,462 (+13.7%) | 0.0795 | `linear_within_uncertainty` |
| `hp5r-ts-20261201-sched-sweep-end` | `--compliance-probe-placement sweep-end` | 13* (13/22) | `timeout@3450s` | 4792 | 0.0619† | 2.25 / 1.59 / +2.25 | 18,646 (+3.6%) | 0.0751 (-5.5%) | `linear_within_uncertainty` |
| `hp5r-ts-20261201-sched-boot2-sweep-end` | `--compliance-bootstrap-sweeps 2` + `sweep-end` | 13* (2/4) | `timeout@3450s` | 4745 | 0.0677† | 2.40 / 1.45 / +2.40 | **17,857 (-0.8%)** | **0.0705 (-11.3%)** | `linear_within_uncertainty` |
| `hp5r-ts-20261201-sched-adaptive-sweep-end` | `--compliance-probe-schedule adaptive` + `sweep-end` | 13* (13/22) | `timeout@3450s` | 4792 | 0.0619† | 2.25 / 1.59 / +2.25 | 18,646 (+3.6%) | 0.0751 (-5.5%) | `linear_within_uncertainty` |
| `hp5r-ts-20261201-fric-offset-only` | `sweep-end` + `--fit-sensor-force-offset` | 14 (14/25) | `stable-estimate` | 5025 | 0.0594 | **1.90 / 1.26 / +1.90** | **18,150 (+0.8%)** | — | `linear_within_uncertainty` |
| `hp5r-ts-20261201-fric-offset-floor` | `sweep-end` + `--fit-sensor-force-offset` + `--adapt-friction-force-floor` | 13 (13/24) | `stable-estimate` | 4862 | **0.0537** | 2.68 / 1.30 / +2.68 (lower `0.55`) | 20,812 (+15.6%) | — | `confounded_by_friction_reversal` |

*\*Timed out at `3450 s` during sweep 13; all 13 sweeps and logs were preserved on Drive. †Live RMS at sweep 12 from `sweeps.full_auto_log.jsonl`.*

### Table 3 — Multi-Machine Time-Series E2E Validation (HP3)

| Experiment ID | Scenario & Flags | Sweeps (Probed/Cyc) | Stop Reason | Sim (s) | Live RMS (mm) | Live Acc / RMS Anc (mm) | Live `M666 S` (`err%`) | `EA(F)` Status |
|---|---|---:|---|---:|---:|---|---:|---|
| `hp3-ts-20261201-e2e-adaptive-ea08` | HP3 `EA=0.8×` (`16 kN`), `adaptive` | 6 (**2/8**) | `stable-estimate` | 3041 | **0.0023** | **0.20 / 0.17** | **16,001.7 (+0.01%)** | `linear_within_uncertainty` |
| `hp3-ts-20261201-e2e-hyst-stickslip` | HP3 `EA=0.9×` (`18 kN`), `h=0.35, 4× fric`, `all` | 11 (11/44) | `stable-estimate` | 4450 | 0.0320 | 1.41 / 1.17 | **16,781.9 (-6.8%)** | `linear_within_uncertainty` |

---

## Default vs Opt-In Decisions

- **Default ON:** Time-series compliance capture (`level.trace`) + SLS / friction-reversal system identification (`autocal/compliance_sysid.py`) + quiet-tail sample reuse (cuts probe sim time ~52–56%, fixes viscoelastic stiffness bias, zero regressions on clean HP3/HP5r).
- **Opt-In Flags (defaults unchanged):**
  - `--compliance-probe-schedule adaptive` (default `all`): proven faster on 7/7 Subjob 2 pairs and `+0.01% EA` on `hp3-ea08`, kept opt-in pending further multi-seed `hp3_hyst_stickslip` verification.
  - `--compliance-probe-placement sweep-end` (default `subsweep`): lowers residual and `EA` stiff bias on `hp5r_hyst_stickslip`, kept opt-in because `subsweep` stopped 1 sweep earlier on `hp5r_hyst_stickslip`.
  - `--fit-sensor-force-offset` and `--adapt-friction-force-floor`: promising live reductions in RMS (`0.0715 -> 0.0537 mm`) and lower-anchor error (`1.08 -> 0.55 mm`), kept opt-in while we decouple compliance-probe force headroom and model pulley-sheave bearing loss.

## Related Artifacts

- Subjob 1 (Periodic cogging vs antiphase): [research/output/session-2026-12-01-periodic-cogging-vs-antiphase/](../session-2026-12-01-periodic-cogging-vs-antiphase/)
- Subjob 2 (Adaptive compliance-probe scheduler): [research/output/session-2026-12-01-adaptive-compliance-probe/REPORT.md](../session-2026-12-01-adaptive-compliance-probe/REPORT.md)
- Prioritized Simulator & CI Physics Gaps: [research/topics/cdpr-physics-gaps.md](../../topics/cdpr-physics-gaps.md)
- Unified 12-run machine-readable summary: [all_12_analysis.json](./all_12_analysis.json)
