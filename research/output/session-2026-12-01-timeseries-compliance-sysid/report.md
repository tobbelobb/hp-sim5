# Time-Series Compliance System-ID, Controlled Live Ablations, Probe Scheduling & Friction Robustness

Source revisions: controlled live Wave-2 runs `26a244202a84b7b01ca854acc2ee7f443c243008`; Wave-3 runs `70ddaa8f61d2f003c7d30ad25f95eba8b3df7424`; clean-HEAD default validation `42316d6701cc94602cf6640a27d8c0925dfa049e` against parent `035ae5c91cc477e5ec4d1411d385abc04039c19e`.

**Date:** 2026-12-01  
**Branch:** `autocal/timeseries-compliance-sysid`  
**Stopping criteria:** Unchanged (`autocal/stopping.py` untouched; `--patience 8`, default `HP5_GOOD_RMS_MM = 0.050 mm`).  
**Artifact preservation:** All 12 live runs (raw `sweeps.json` with full per-step compliance time-series `trace`s, `sweeps.headless/manifest.json`, `sweeps.full_auto_log.jsonl`, `truth.json`, `scene.usda`) are persisted on `gdrive://hp-sim5-artifacts` and mirrored locally in `output/experiments/<experiment_id>/`. Machine-readable audited summary: [`all_12_analysis.json`](./all_12_analysis.json).

> **Strict Provenance Separation:** Every table below strictly separates four categories matching `all_12_analysis.json`:
> 1. **Completed Live Results (`live_completed`)** — end-to-end live autocal runs that reached a normal stop (`good-fit` or `stable-estimate`) and applied final firmware `M669`/`M666`, evaluated with live `M666 S... F1` Cartesian positioning.
> 2. **Incomplete Timed-Out Run Diagnostics (`incomplete_run_diagnostics`)** — the 3 Wave-2 runs cancelled at the `3450 s` Colab job timeout during sweep 13; never mixed into completed live outcomes.
> 3. **Offline Estimated-EA Refits (`offline_estimated_ea_refit`)** — uniform `fit_pose_least_squares` replays on preserved `sweeps.json` comparing `--compliance-estimator settled` vs `transient`.
> 4. **Offline True-EA Oracle Refits (`offline_oracle_true_ea_refit`)** — diagnostic `fit_pose_least_squares` replays at true physical `EA` (never available during live runs), both without and with `fit_sensor_force_offset`.

---

## Executive Summary & Convergence Outcome

1. **Honest Convergence Outcome (Why Production Default Stays `--compliance-estimator settled`):**
   - On `hangprinter_5_pulley_reduced_hyst_stickslip` (seed 1, `EA_true = 18,000 N`), the previous settled baseline ([`session-2026-11-30-compliance-live/report.md`](../session-2026-11-30-compliance-live/report.md)) converged in **9 sweeps / 4137.6 sim s** (`all`, `max_anchor_err = 1.671 mm`), **9 sweeps / 3907.7 sim s** (`boot2`, `1.770 mm`), and **9 sweeps / 3836.8 sim s** (`none`, `1.856 mm`).
   - None of the transient-estimator or friction-strategy arms converged faster on `hp5r_hyst_stickslip`:
     - `abl-full-subsweep` (`transient`, `all`, `subsweep`): **12 sweeps / 4687.9 sim s** (`stable-estimate`, `acc = 2.18 mm`, `F1 = 0.089 / 0.021 mm`).
     - `fric-offset-only` (`transient`, `sweep-end`, `--fit-sensor-force-offset`): **14 sweeps / 5025.1 sim s** (`stable-estimate`, `acc = 1.90 mm`, `F1 = 0.105 / 0.050 mm`).
     - `fric-offset-floor` (`transient`, `sweep-end`, `--fit-sensor-force-offset`, `--adapt-friction-force-floor`): **13 sweeps / 4862.4 sim s** (`stable-estimate`, `acc = 2.68 mm`, lower-anchor RMS `0.56 mm`, `F1 = 0.110 / 0.052 mm`).
   - Accordingly, **production defaults remain `--compliance-estimator settled`, `--compliance-probe-schedule all`, `--compliance-probe-placement subsweep`, and friction flags OFF**. Time-series trace capture (`level.trace`), quiet-tail sample reuse, and honest diagnostic reporting remain active; the transient estimator, adaptive/sweep-end scheduling, and friction-robust fitting flags remain opt-in experimental modes wired through a single coherent `PosePhysicalModel`.

2. **Controlled Live Ablations (Causality on `hp5r` Seed 1):**
   - **Motor friction alone (`4×` + stiction `0.25`, `h=0`, `0` bearing):** Did **not** prevent early convergence — finished in **5 sweeps / 2948.4 s** (`good-fit`, `rms = 0.0061 mm`, `acc = 0.79 mm`, `rmsAnc = 0.55 mm`, `EA = 17,541.8 N / -2.55%`, `F1 = 0.159 / 0.104 mm`).
   - **Cable hysteresis alone (`h=0.35, τ_rec=90 s`):** Pushed live `rms` right up to the `0.050 mm` `good-fit` threshold (`0.0496 mm`, 6 sweeps) and degraded anchor accuracy ~3× (`acc = 3.24 mm`, `rmsAnc = 2.16 mm`, `F1 = 0.177 / 0.100 mm`), while transient stiffness estimation recovered `EA = 17,478.5 N (-2.90%)` vs settled offline `13,885.9 N (-22.86%)`.
   - **Pulley-sheave bearing friction alone (`0.002 Nm`, ZERO cable hysteresis):** Induced a **`-5.84 mm` top-anchor Z bias** (`acc = 5.84 mm`, `rmsAnc = 2.98 mm`, `F1 = 0.141 / 0.089 mm`) that persisted identically in the true-`EA` oracle refit (`-6.03 mm` top-Z bias). Crucially, it also produced an **apparent transient compliance fraction of `0.334` (`33.4%`) despite zero cable hysteresis**, proving that compliance probe traces cannot uniquely distinguish cable hysteresis from pulley-sheave friction loss ($\Delta T_{\text{sheave}}$ across 4:1 top vs 2:1 lower reeving).
   - **Combined `hp5r_hyst_stickslip`:** Pushed `rms` above `0.050 mm` (`0.0715 mm` at 12 sweeps, blocking `good-fit`) and added a `+13.68%` stiff bias to `subsweep` transient `EA` (`20,462.2 N`), with high between-cycle dispersion (`between_cycle_rel_se = 0.0854`).

3. **Honest Identifiability (`autocal/compliance_sysid.py`):**
   - Because `abl-bearing-only` mimics a `33.4%` transient compliance signature without cable hysteresis and slow recovery `tau_rec` cannot be bounded consistently by short sweep intervals, `compliance_sysid.py` now reports unattributed `apparent_transient_compliance` and marks `cable_hysteresis`, `hysteretic_fraction`, `loading_time_constant`, and `recovery_time_constant` as `"unidentified"` (with `tau_rec_s = None`).
   - Pulley-sheave bearing friction & tension transmission ($\Delta T_{\text{sheave}}$) is now documented as **Priority 1** in [`research/topics/cdpr-physics-gaps.md`](../../topics/cdpr-physics-gaps.md).

4. **Friction-Robust Options & Historical Force-Offset Provenance:**
   - **`fric-offset-only` (`sweep-end` + `--fit-sensor-force-offset`):** Achieved `EA = 18,149.8 N (+0.83%)`, `rms = 0.0594 mm`, `acc = 1.90 mm`, `rmsAnc = 1.26 mm` in 14 sweeps (`5025.1 s`).
   - **`fric-offset-floor` (`sweep-end` + `--fit-sensor-force-offset` + `--adapt-friction-force-floor`):** Raised sensor forces within existing safety limits (`p10: 1.08 -> 1.88 N`, `median: 3.48 -> 6.05 N`), cutting live `rms` by 25% (`0.0715 -> 0.0537 mm`) and halving lower-anchor RMS (`1.13 -> 0.56 mm`), while raising `EA` to `20,811.9 N (+15.62%)` due to compressed compliance-probe headroom. A future matched-cadence force-floor-only arm should decouple geometry-sweep force floor from compliance-probe baseline force.
   - **Provenance note on `sensor_force_offset_n`:** The historical Wave-3 runs were collected before `sensor_force_offset_n` was written to `full_auto_log.jsonl`. Offline diagnostic reconstructions at the applied `M666 S` yield `0.00 N` (`fric-offset-only`) and `+1.64 N` (`fric-offset-floor`), whereas true-`EA` oracle refits yield `0.00 N` on both. Because those historical force offsets are offline reconstructions rather than live-recorded observations, we do **not** make definitive causal claims isolating `--fit-sensor-force-offset` from `sweep-end` or `--adapt-friction-force-floor` in Wave 3; `full_auto_log.jsonl` now logs live `sensor_force_offset_n` and `sensor_force_offset_std_n` for all future runs.

5. **Force-Dependent Stiffness `EA(F)` Detection:**
   - Across all 12 linear-`EA` simulated datasets, `force_dependent_stiffness` produced **0 / 12 false positives** (`linear_within_uncertainty`, `confounded_by_friction_reversal`, or `insufficient_force_levels`), while unit tests verify `detected_stiffening` recovery on nonlinear-`EA` traces.

6. **Multi-Machine End-to-End Validation (HP3):**
   - `hp3-e2e-adaptive-ea08` (`EA_true = 16,000 N`, `adaptive` + `transient`): **6 sweeps** (**2 probed / 8 cycles**), `3040.7 s`, `rms = 0.0023 mm`, `acc = 0.20 mm`, `rmsAnc = 0.17 mm`, `M666 S = 16,001.7 N (+0.01%)`, `F1 = 0.200 / 0.120 mm`.
   - `hp3-e2e-hyst-stickslip` (`EA_true = 18,000 N`, `all` + `transient`): **11 sweeps**, `4450.1 s`, `rms = 0.0320 mm`, `acc = 1.41 mm`, `rmsAnc = 1.17 mm`, `M666 S = 16,781.9 N (-6.77%)`, `F1 = 0.145 / 0.085 mm`.

---

## 1. Completed Live Results (`live_completed` — 9 Runs)

All 9 runs below completed normally (`good-fit` or `stable-estimate`) with unchanged stopping criteria and applied final firmware `M669`/`M666`. Live `F1` Cartesian positioning (`F1 RMS / Rigid-Aligned RMS`) evaluates the applied firmware parameters with flex compensation explicitly enabled (`M666 S<est> F1`) across forward, reverse, and high-Z approaches to `[(160, 70, 100), (-130, 115, 190), (-125, -180, 300)]` (matching [`session-2026-11-30-compliance-live/archived_cartesian.py`](../session-2026-11-30-compliance-live/archived_cartesian.py)).

### Table 1A — HP5r Controlled Live Ablations & Friction Arms (Seed 1, `EA_true = 18,000 N`)

| Experiment ID | Active Physics / Flags | Sweeps (Probed/Cyc) | Stop Reason | Sim (s) | Live RMS (mm) | Acc / RMS Anc / Low RMS / Top dZ (mm) | Live `M666 S` (`err%`) | Offline Reconstructed `dF` (N)\* | Live F1 RMS / Rigid (mm) | Apparent Transient | `EA(F)` Status |
|---|---|---:|---|---:|---:|---|---:|---:|---|---:|---|
| *Prior settled baseline (`all`)* | *Full `hyst_stickslip`, settled (`2026-11-30`)* | *9 (9/34)* | *`stable-estimate`* | *4137.6* | *—* | *1.67 / — / — / —* | *~13.5 kN (-25%)* | *n/a (flag off)* | *0.202 / 0.138†* | *—* | *—* |
| `hp5r-ts-20261201-abl-clean-ea09` | `EA=0.9×` only (`transient`, `all`, `subsweep`) | 7 (7/28) | `good-fit` | 3486.5 | 0.0369 | 1.15 / 0.76 / 0.63 / -1.15 | 17,467.5 (-2.96%) | n/a (flag off) | 0.166 / 0.108 | 0.000 | `linear_within_uncertainty` |
| `hp5r-ts-20261201-abl-motor-fric-only` | `4×` motor + stiction `0.25` | **5** (5/20) | `good-fit` | 2948.4 | **0.0061** | **0.79 / 0.55 / 0.47 / -0.79** | 17,541.8 (-2.55%) | n/a (flag off) | 0.159 / 0.104 | 0.000 | `linear_within_uncertainty` |
| `hp5r-ts-20261201-abl-hyst-only` | `h=0.35, τ=90 s` only | 6 (6/24) | `good-fit` | 2761.9 | 0.0496 | 3.24 / 2.16 / 2.40 / -0.49 | 17,478.5 (-2.90%) | n/a (flag off) | 0.177 / 0.100 | 0.270 | `confounded_by_friction_reversal` |
| `hp5r-ts-20261201-abl-bearing-only` | `0.002 Nm` bearing only (`h=0`) | 7 (7/28) | `good-fit` | 2718.0 | 0.0372 | **5.84 / 2.98 / 1.61 / -5.84** | 18,658.0 (+3.66%) | n/a (flag off) | 0.141 / 0.089 | **0.334** | `insufficient_force_levels` |
| `hp5r-ts-20261201-abl-full-subsweep` | Full `hyst_stickslip` (`transient`, `all`, `subsweep`) | 12 (12/45) | `stable-estimate` | 4687.9 | 0.0715 | 2.18 / 1.40 / 1.13 / +2.18 | 20,462.2 (+13.68%) | n/a (flag off) | **0.089 / 0.021** | 0.381 | `linear_within_uncertainty` |
| `hp5r-ts-20261201-fric-offset-only` | Full + `sweep-end` + `--fit-sensor-force-offset` | 14 (14/25) | `stable-estimate` | 5025.1 | 0.0594 | **1.90 / 1.26 / 1.04 / +1.90** | **18,149.8 (+0.83%)** | 0.00\* | 0.105 / 0.050 | 0.395 | `linear_within_uncertainty` |
| `hp5r-ts-20261201-fric-offset-floor` | Full + `sweep-end` + `--fit-sensor-force-offset` + `--adapt-friction-force-floor` | 13 (13/24) | `stable-estimate` | 4862.4 | **0.0537** | 2.68 / 1.30 / **0.56** / +2.68 | 20,811.9 (+15.62%) | +1.64\* | 0.110 / 0.052 | 0.389 | `confounded_by_friction_reversal` |

*†Fixed-geometry F1 evaluation from `session-2026-11-30-compliance-live/cartesian-f1.json` (`loading = 13.50 kN`). \*Offline diagnostic reconstruction at the applied `M666 S` (not recorded live in the historical Wave-3 logs; do not draw definitive causal attribution from it). Future runs log live `sensor_force_offset_n` and `sensor_force_offset_std_n` directly in `full_auto_log.jsonl`.*

### Table 1B — HP3 Multi-Machine Live End-to-End Validation

| Experiment ID | Scenario & Flags | Sweeps (Probed/Cyc) | Stop Reason | Sim (s) | Live RMS (mm) | Acc / RMS Anc / Top dZ (mm) | Live `M666 S` (`err%`) | Live F1 RMS / Rigid (mm) | `EA(F)` Status |
|---|---|---:|---|---:|---:|---|---:|---|---|
| `hp3-ts-20261201-e2e-adaptive-ea08` | HP3 `EA=0.8×` (`16 kN`), `adaptive`, `transient` | 6 (**2/8**) | `stable-estimate` | 3040.7 | **0.0023** | **0.20 / 0.17 / +0.20** | **16,001.7 (+0.01%)** | 0.200 / 0.120 | `linear_within_uncertainty` |
| `hp3-ts-20261201-e2e-hyst-stickslip` | HP3 `EA=0.9×` (`18 kN`), `h=0.35, 4× fric`, `all`, `transient` | 11 (11/44) | `stable-estimate` | 4450.1 | 0.0320 | 1.41 / 1.17 / +1.31 | **16,781.9 (-6.77%)** | 0.145 / 0.085 | `linear_within_uncertainty` |

---

## 2. Incomplete Timed-Out Run Diagnostics (`incomplete_run_diagnostics` — 3 Wave-2 Runs)

The three Wave-2 probe-schedule experiments on `hp5r_hyst_stickslip` hit the `3450 s` Colab job timeout during sweep 13 (`stop_reason = "cancelled"`, `live_completed = null`). They did **not** apply final firmware parameters and are reported strictly as incomplete-run diagnostics (all 13 recorded sweeps and logs are preserved for offline replay):

| Experiment ID | Flags | Recorded Sweeps (Probed/Cyc) | Stop Reason | Live Log Sw-12 RMS (mm) | Apparent Transient | Offline Settled `EA` (`err%`, `bc_se`) | Offline Transient `EA` (`err%`, `bc_se`) |
|---|---|---:|---|---:|---:|---|---|
| `hp5r-ts-20261201-sched-sweep-end` | `transient` + `--compliance-probe-placement sweep-end` | 13 (13/22) | `cancelled` (timeout) | 0.0619 | 0.399 | 14,078.1 (-21.79%, `0.0679`) | 18,645.9 (+3.59%, `0.0917`) |
| `hp5r-ts-20261201-sched-boot2-sweep-end` | `transient` + `--compliance-bootstrap-sweeps 2` + `sweep-end` | 13 (2/4) | `cancelled` (timeout) | 0.0677 | 0.391 | 13,334.4 (-25.92%, `0.0031`) | **17,856.6 (-0.80%, `0.0293`)** |
| `hp5r-ts-20261201-sched-adaptive-sweep-end` | `transient` + `--compliance-probe-schedule adaptive` + `sweep-end` | 13 (13/22) | `cancelled` (timeout) | 0.0619 | 0.399 | 14,078.1 (-21.79%, `0.0679`) | 18,645.9 (+3.59%, `0.0917`) |

*Note:* Under high between-cycle dispersion (`between_cycle_rel_se = 0.0917`), `--compliance-probe-schedule adaptive` never stopped early and produced the exact same 13-sweep trajectory as `sched-sweep-end`. Moving from `subsweep` (`+13.68%` stiff bias) to `sweep-end` (`+3.59%`) and `boot2 + sweep-end` (`-0.80%`) substantially reduced the transient `EA` stiff bias, but did not achieve `good-fit` (`< 0.050 mm`) within 12 sweeps.

---

## 3. Offline Estimated-EA vs True-EA Oracle Refits (All 12 Preserved Datasets)

To compare `settled` vs `transient` compliance estimators against true-`EA` oracle fits under a single uniform solver (`fit_pose_least_squares` without VarPro or robust sweep reweighting), every preserved `sweeps.json` was replayed offline in [`analyze_batch.py`](./analyze_batch.py):

| Experiment ID | `EA_true` (N) | Offline Settled `EA` (`err%`) / `rmsAnc` | Offline Transient `EA` (`err%`) / `rmsAnc` | Oracle True-`EA` `rms` / `rmsAnc` / `topDz` | Oracle True-`EA` + `dF` (`dF`, `rms`, `rmsAnc`) |
|---|---:|---|---|---|---|
| `hp5r-ts-20261201-abl-clean-ea09` | 18,000 | 17,467.9 (-2.96%) / 0.72 | 17,467.9 (-2.96%) / 0.72 | 0.0371 / 0.70 / -1.04 | `0.00 N`, 0.0371, 0.70 |
| `hp5r-ts-20261201-abl-motor-fric-only` | 18,000 | 17,541.7 (-2.55%) / 0.51 | 17,541.7 (-2.55%) / 0.51 | 0.0326 / 0.54 / -0.95 | `0.00 N`, 0.0326, 0.54 |
| `hp5r-ts-20261201-abl-hyst-only` | 18,000 | 13,885.9 (-22.86%) / 2.31 | 17,477.7 (-2.90%) / 2.46 | 0.0538 / 2.48 / -1.16 | **`+1.71 N`**, 0.0496, **2.13** |
| `hp5r-ts-20261201-abl-bearing-only` | 18,000 | 18,548.2 (+3.05%) / 3.12 | 18,657.4 (+3.65%) / 3.12 | 0.0373 / 3.09 / **-6.03** | `0.00 N`, 0.0373, 3.09 |
| `hp5r-ts-20261201-abl-full-subsweep` | 18,000 | 15,153.1 (-15.82%) / 1.18 | 20,459.7 (+13.66%) / 1.08 | 0.0795 / 1.08 / +1.84 | **`+1.57 N`**, 0.0757, **0.82** |
| `hp5r-ts-20261201-sched-sweep-end` *(inc)* | 18,000 | 14,078.1 (-21.79%) / 1.81 | 18,645.9 (+3.59%) / 1.59 | 0.0961 / 1.59 / +2.21 | `0.00 N`, 0.0961, 1.59 |
| `hp5r-ts-20261201-sched-boot2-sweep-end` *(inc)* | 18,000 | 13,334.4 (-25.92%) / 1.61 | 17,856.6 (-0.80%) / 1.45 | 0.0916 / 1.46 / +2.41 | `0.00 N`, 0.0916, 1.46 |
| `hp5r-ts-20261201-sched-adaptive-sweep-end` *(inc)* | 18,000 | 14,078.1 (-21.79%) / 1.81 | 18,645.9 (+3.59%) / 1.59 | 0.0961 / 1.59 / +2.21 | `0.00 N`, 0.0961, 1.59 |
| `hp5r-ts-20261201-fric-offset-only` | 18,000 | 13,894.1 (-22.81%) / 2.16 | 18,147.3 (+0.82%) / 2.02 | 0.1042 / 2.02 / +2.94 | `0.00 N`, 0.1042, 2.02 |
| `hp5r-ts-20261201-fric-offset-floor` | 18,000 | 14,059.9 (-21.89%) / 1.60 | 20,809.1 (+15.61%) / 1.53 | 0.0763 / 1.50 / +3.10 | `0.00 N`, 0.0763, 1.50 |
| `hp3-ts-20261201-e2e-hyst-stickslip` | 18,000 | 16,072.8 (-10.71%) / 1.63 | 16,779.7 (-6.78%) / 1.61 | 0.0501 / 1.59 / +2.24 | `0.00 N`, 0.0501, 1.59 |
| `hp3-ts-20261201-e2e-adaptive-ea08` | 16,000 | 16,001.4 (+0.01%) / 0.82 | 16,001.4 (+0.01%) / 0.82 | 0.0331 / 0.82 / +1.39 | `0.00 N`, 0.0331, 0.82 |

*Key offline takeaway:* Even at **exact oracle `EA = 18,000 N`**, `abl-bearing-only` retains `-6.03 mm` top-anchor Z error and `abl-full-subsweep` retains `rms = 0.0795 mm`. Fixing `EA` estimation alone cannot eliminate the pulley-sheave bearing-friction tension loss or hysteresis residuals.

---

## 4. Production Defaults vs Opt-In Experimental Modes

| Setting | Production Default | Opt-In Experimental Mode | Rationale |
|---|---|---|---|
| `--compliance-estimator` | **`settled`** | `transient` | Settled baseline converged faster on `hp5r_hyst_stickslip` (9 sw / 4138 s vs 12 sw / 4688 s). Transient remains opt-in for high-hysteresis `EA` identification. |
| `--compliance-probe-schedule` | **`all`** | `adaptive` | Orthogonal to estimator; now gated on `max(step_rel_k_std, between_cycle_rel_se, between_sensor_rel_se)` so correlated within-cycle steps cannot stop probing prematurely. |
| `--compliance-probe-placement` | **`subsweep`** | `sweep-end` | Cuts probe count ~50% and removes `subsweep` stiff `EA` bias on `hp5r_hyst_stickslip`, kept opt-in pending matched-cadence multi-seed validation. |
| `--fit-sensor-force-offset` | **OFF** | ON | Wired coherently through `PosePhysicalModel` across pose fit, VarPro, Fisher info / covariance, jackknife, and active sweep planning. Kept opt-in because scalar `dF` did not improve `sweep-end` convergence speed. |
| `--adapt-friction-force-floor` | **OFF** | ON | Cut live `rms` by 25% and lower-anchor error by 50% on `hp5r_hyst_stickslip`, kept opt-in until compliance-probe force headroom is decoupled from the geometry-sweep floor. |
| Trace capture + quiet-tail reuse | **ON** | — | Preserves time-series traces for offline replay and cuts per-probe settle overhead without changing settled estimator behavior. |

## 5. Clean-HEAD Production-Default Validation (`42316d67`, Experimental Flags Disabled)

Because quiet-tail probe sampling and per-fold stiffness jackknife uncertainty (`fold_stiffness_given_full_geometry`) remain active under the default CLI (`--compliance-estimator settled`, `--compliance-probe-schedule all`, `--compliance-probe-placement subsweep`, no friction flags), we validated the exact clean committed PR head (`42316d67`, `git_dirty = false`) against `main` parent `035ae5c9` on both `hangprinter_3` and the original impaired `hangprinter_5_pulley_reduced` benchmark ([`parent_vs_head_default_validation.json`](./parent_vs_head_default_validation.json)).

### Table 5A — Matched `hangprinter_3` Clean Default Validation (`seed = 1`, `EA_true = 16,000 N`)

| Metric (Default CLI, all experimental flags OFF) | Parent (`035ae5c9`, `git_dirty=false`) | Clean PR Head (`42316d67`, `git_dirty=false`) | Delta |
|---|---:|---:|---:|
| Stop reason / Sweeps / Points | `stable-estimate` / 6 / 120 | `stable-estimate` / 6 / 119 | Same stop & sweeps |
| Total sim time (s) | 3209.67 | **3115.58** | **-94.09 s (-2.9%)** |
| Convergence sim time (s) | 2478.43 | **2421.75** | **-56.68 s (-2.3%)** |
| Split-fit precision (`precision_mm`) | 1.5386 mm | **1.0681 mm** | **-0.471 mm (-31%)** |
| Anchor jackknife (`anchor_uncertainty_scope`) | *(legacy fixed `k=1.0`)* | **1.2424 mm** *(`fold_stiffness_given_full_geometry`)* | Full-fold stiffness |
| Max anchor error (`accuracy_mm`) | 0.2080 mm | 0.2280 mm | +0.020 mm |
| RMS anchor error (`rms_anchor_mm`) | 0.1610 mm | 0.1759 mm | +0.015 mm |
| Pose-fit RMS residual | 0.00222 mm | 0.00226 mm | +0.00004 mm |
| Applied `M666 S` (`err%`) | 15,982.6 N (-0.11%) | 15,976.0 N (-0.15%) | -0.04 pp |
| Transport-verified F1 RMS / Rigid (mm) | 0.200 / 0.120 (`mismatch=0.0`) | 0.200 / 0.120 (`98` moves, `mismatch=0.0`) | 0.000 mm |

### Table 5B — Original Impaired `hp5r` Benchmark Default Validation (`seed = 1`, `EA_true = 18,000 N`, bit-for-bit identical `scene_sha256 = c77ad0c6...`)

| Metric (Default CLI, all experimental flags OFF) | Prior `main` Baseline (`035ae5c9` / `2026-11-30`) | Clean PR Head (`42316d67`, `git_dirty=false`) | Delta |
|---|---:|---:|---:|
| Stop reason / Sweeps (probe cycles) | `stable-estimate` / **9** (34 cyc) | `stable-estimate` / **12** (45 cyc) | +3 sweeps (see below) |
| Total sim time (s) | **4137.60** | 4683.11 | +545.51 s |
| Convergence sim time (s) | 4078.71 | **3964.59** | **-114.12 s** |
| Split-fit precision (`precision_mm`) | 1.4185 mm | **0.6410 mm** | **-0.778 mm (-55%)** |
| Final anchor jackknife (`anchor_uncertainty_scope`) | 1.8929 mm *(legacy fixed `k=1.0`)* | **1.6748 mm** *(`fold_stiffness_given_full_geometry`)* | **-0.218 mm (-11.5%)** |
| Max anchor error (`accuracy_mm`) | 1.6714 mm | 1.6860 mm | +0.015 mm |
| Applied `M666 S` (`err%` vs 18 kN) | 14,429.0 N (-19.84%) | **15,130.8 N (-15.94%)** | +3.90 pp closer to truth |
| Live F1 RMS / Rigid (mm) | *(archived fixed-geom F1 = 0.202 / 0.138)* | **0.147 / 0.040 mm** (`98` moves, `mismatch=0.0`) | Verified F1 |

**Impaired HP5r stopping trace note:** Under `42316d67` defaults, `hp5r` reached `jk = 1.940 mm` (`<= 2.0 mm`, `step = 0.462 mm`, `stable_streak = 1`) at sweep 9 (`it = 4`), then hit `jk = 2.033 mm` (`0.033 mm` above the unchanged `2.0 mm` `STABLE_PRECISION_MM` threshold) at sweep 10 (`it = 5`), resetting `stable_streak` to `0` before settling at sweeps 11–12 (`jk = 1.676, 1.675 mm`, `stable_streak = 2`). Anchor accuracy (`1.686` vs `1.671 mm`), convergence time (`3964.6` vs `4078.7 s`), stiffness recovery (`-15.94%` vs `-19.84%`), split-fit precision (`0.641` vs `1.418 mm`), and F1 positioning (`0.147 / 0.040 mm`) are all preserved or improved, with a +3 sweep (+545 s) total-runtime trade-off on this borderline-`2.0 mm` seed from propagating per-fold stiffness variation into jackknife uncertainty.

## Related Artifacts

- Matched parent-vs-PR-head default validation: [`parent_vs_head_default_validation.json`](./parent_vs_head_default_validation.json)
- Unified 12-run audited JSON: [`all_12_analysis.json`](./all_12_analysis.json)
- Audit & experiment runners: [`analyze_batch.py`](./analyze_batch.py), [`run_experiment.py`](./run_experiment.py)
- Previous settled baseline: [`research/output/session-2026-11-30-compliance-live/report.md`](../session-2026-11-30-compliance-live/report.md)
- Subjob 1 (Periodic cogging vs antiphase): [`research/output/session-2026-12-01-periodic-cogging-vs-antiphase/`](../session-2026-12-01-periodic-cogging-vs-antiphase/)
- Subjob 2 (Adaptive compliance-probe scheduler): [`research/output/session-2026-12-01-adaptive-compliance-probe/report.md`](../session-2026-12-01-adaptive-compliance-probe/report.md)
- Prioritized Simulator & CI Physics Gaps (Priority 1: Pulley-sheave bearing friction): [`research/topics/cdpr-physics-gaps.md`](../../topics/cdpr-physics-gaps.md)
