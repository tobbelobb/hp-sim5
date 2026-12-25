# Physics gap ablations: print accuracy and held-out COPacabana error

Measured on `2026-12-25` from repository revision `29928232` using [`scripts/reference_data/ablate_physics_gaps.mjs`](../../../scripts/reference_data/ablate_physics_gaps.mjs). Raw JSON output is preserved in [`evidence/ablation_results.json`](evidence/ablation_results.json).

## Goal and stopping rule

Replace subjective 1–5 importance judgements in `physics/status.json` with reproducible millimetre ablations against the project's primary accuracy benchmarks, and defer any open gap whose measured effect falls below the benchmark noise floor:

| Benchmark metric | Noise floor (`noise_mm`) | Basis |
| --- | ---: | --- |
| `held_out_error_mm` | `0.50 mm` | DaRUS-4614 FARO repeat scatter across visits is `0.40–0.70 mm` (mean `0.57 mm`); CI calibrated holdout regression margin is `0.50 mm`. |
| `print_accuracy_mm` | `0.10 mm` | Approved EX1 payout bound and cross-firmware round-trip tolerance (`0.10 mm`); paired 1-vs-4 substep solver difference on HP4 Logo is `0.20 mm` RMS. |
| `autocal_anchor_mm` | `0.50 mm` | Robustness pass margin is `0.50 mm`; stock split-fit repeatability across seeds/runs is `0.37–1.15 mm`. |

Under the stopping rule, any open gap with measured `impact_mm < noise_mm` is deferred automatically unless required as a prerequisite for an above-noise gap.

## Suite 1 — Print accuracy ablations (HP4 Print Logo, 10,000 steps)

Paired step-by-step 3D nozzle-tip displacement (`tip_rms_mm`, `tip_max_mm`) and change in `QualityMonitor` tracking RMS (`delta_tracking_rms_mm`) on stock `public/usd_scenes/hp4.usda` (`Hangprinter_logo6_hp4.can`, `dt = 2 ms`, 10,000 steps = 20 s). Open-loop baseline tracking RMS is `0.0389 mm` (`shapeRms = 0.0182 mm`, `maxTilt = 0.0040°`, `0%` slack strands); closed-loop perfect-tracking baseline is `0.0292 mm`.

| Ablation | Gap | Tip RMS (mm) | Tip Max (mm) | Δ Tracking RMS (mm) | vs 0.10 mm noise |
| --- | --- | ---: | ---: | ---: | --- |
| Lowered HP4 (`-150 mm`, undoing PR #291 lift) vs current raised HP4, contact on (pre-lift bed snag, 180 missed steps) | A25 (pre-PR #291) | **49.100** | 136.161 | +52.417 | Resolved by PR #291 |
| ODrive closed-loop servo (`speedup = 1`) vs perfect tracking (simulator drive already modelled & decided in PR #284) | EX3 (sim M2) | **5.952** | 6.435 | +6.258 | Decided in PR #284 |
| Layered spool (`Q > 0`) with `20 N` vs `0 N` prewind (firmware cannot combine `Q` and `V`) | A5 | **0.357** | 2.018 | -0.174 | **Above** |
| Numerical solver noise: 1 vs 4 substeps (open-loop / closed-loop) | NOISE | 0.200 / 0.188 | 0.242 / 0.221 | +0.150 / +0.167 | Reference |
| Prewound storage tension `20 N` vs `0 N` on stock HP4 | A15 | **0.183** | 0.377 | +0.168 | **Above** |
| Ambient thermal drift `+5 K` (`-50 ppm` HMPE rest length) | EX2 | 0.088 | 0.094 | +0.066 | Below |
| Line hysteresis (`h = 0.35`, `τ = 90 s`) on HP4 print | A12 | 0.045 | 0.073 | +0.007 | Below (above on COPacabana) |
| Open-loop stepper windings removed (ideal current source) | EX3 | 0.045 | 0.051 | +0.038 | Below |
| Layered spool (`Q > 0`) with vs without radial flattening `K = 0.015` | A5 | 0.028 | 0.330 | +0.002 | Below |
| Pulley bearing friction (`0.002 N·m`) on HP4 print | A2 | 0.021 | 0.026 | +0.015 | Below (above on Autocal) |
| Open-loop stepper iron losses (`62 Ω`) removed | A26 | 0.020 | 0.023 | -0.008 | Below |
| Carriage rotation tip shift & slack strand incidence on current HP4 (`0%` slack) | A8 | 0.013 | 0.018 | — | Below |
| Guide pinhole capstan friction (`μ = 0.05` vs `0`) | A10 | 0.010 | 0.013 | +0.007 | Below |
| Bed, bead and line contact (`E4`) on vs off on current raised HP4 (post-PR #291 clearance check) | A23, A25 | 0.009 | 0.164 | +0.003 | Below |
| Series structural compliance (`0.1 mm/N`) on HP4 print | A9 | 0.008 | 0.016 | +0.002 | Below (above on COPacabana) |
| Raised carriage (`+150 mm`) & longer nozzle vs lowered control, contact off | A24 | 0.008 | 0.011 | -0.003 | Below |
| Motor friction & cogging (`M4/M6`) zeroed vs catalog / 4× stress | EX7 | 0.004 / 0.003 | 0.007 / 0.008 | -0.001 / +0.002 | Below |
| Motor windage (`M5`) zeroed vs catalog default | A10 | 0.001 | 0.002 | -0.001 | Below |
| 2% rope compliance error (missing `85.5 mm` effector-side reeving) | A11 | 0.0002 | 0.0011 | 0.0000 | Below |

## Suite 2 — Held-out hardware ablations (COPacabana DaRUS-4614)

For each physics variant of `public/usd_scenes/copacabana.usda`, the 7 machine-instance kinematic parameters (`anchor_scale`, `home_offset`, `encoder_scale`) are re-fitted on `20_Std_Load13900` PlaneA against the production WASM solver and scored blind on the 7 held-out PlaneA runs (35 poses) and 8 held-out 100 Hz CircPath trajectories (4,776 samples). Baseline: PlaneA `2.3206 mm`, CircPath `6.4581 mm`.

| Ablation | Gap | Held-out PlaneA (mm) | Δ PlaneA (mm) | Held-out CircPath (mm) | Δ CircPath (mm) | Max \|Δ\| (mm) | vs 0.50 mm noise |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| Rigid rope control (`1000× EA`) | L1 | 18.836 | +16.515 | 31.436 | +24.978 | **24.978** | Control |
| Add `L3` series structural compliance (`0.025 mm/N` per cable) | A9 | 4.343 | +2.022 | 8.684 | +2.226 | **2.226** | **Above** |
| Set `S6` prewind storage tension `Z = 0` vs `Z = T` | A15 | 2.321 | +0.000 | 8.494 | +2.036 | **2.036** | **Above** |
| Inject `L6` line hysteresis (`h = 0.35`, `τ = 90 s`) | A12 | 3.154 | +0.833 | 7.673 | +1.215 | **1.215** | **Above** |
| Disable `S3` radial flattening (`K = 0`) | S3 | 2.346 | +0.025 | 6.775 | +0.317 | 0.317 | Below |
| Disable `L5` viscous line damping (`0` vs `5`) | EX4 | 2.323 | +0.002 | 6.457 | -0.001 | 0.002 | Below |
| Disable `B2` guide pinhole friction (`μ = 0` vs `0.005`) | A10 | 2.321 | +0.000 | 6.458 | +0.000 | 0.000 | Below |

## Reproduce

```sh
node scripts/reference_data/ablate_physics_gaps.mjs --suite all \
  --out research/output/session-2026-12-25-physics-gap-ablations/evidence/ablation_results.json
```
