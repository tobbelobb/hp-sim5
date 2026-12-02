# Adaptive Compliance Probe Scheduler (Subjob 2)

## Summary
Evaluated `--compliance-probe-schedule adaptive` (stop probing once `>= 2` probed sweeps, `>= 8` loading steps, `>= 6.0` effective IRLS steps, `>= min(3, num_active_sensors)` distinct sensors covered, and `rel_k_std <= 0.05`) against `--compliance-probe-schedule all` across 8 paired multi-machine scenarios (16 Colab runs on pre-timeseries `main`, commit `34890129`).

- **14 / 16 runs completed** and were uploaded to `gdrive://hp-sim5-artifacts` (`hp5r-stickslip-s2` timed out at `3600 s` in both arms under 6-worker CPU contention).
- **Sim time & probe count:** `adaptive` was faster on **7 / 7 completed pairs** (`-0.8%` to `-29.5%` total sim time) and reduced probed sweeps from `5–11` down to `2–4` (automatically keeping probes enabled through sweep 4 on noisier `hp5r-stickslip-s3`).
- **Stiffness agreement:** Final applied `M666 S` agreed within `0.05%–3.9%` across all 7 pairs (`hp3-ea08`: `15,962` vs `15,981 N` vs `16,000 N` true; `hp5r-nominal`: `19,562` vs `19,572 N` vs `20,000 N` true).
- **Accuracy caveat (legacy endpoint estimator):** On `hp3_hyst_stickslip` seeds 1 & 2, `adaptive` had `+0.48 mm` and `+0.67 mm` higher anchor error (`1.06 -> 1.53 mm`, `1.65 -> 2.32 mm`), whereas clean/nominal machines (`hp3_ea08`, `hp5r_nominal`) matched within `0.02 mm`.
- **Decision:** Keep `--compliance-probe-schedule all` as the default for now, ship `--compliance-probe-schedule adaptive` as an opt-in CLI mode, and re-evaluate `adaptive` paired with the new time-series compliance estimator + `sweep-end` placement in `session-2026-12-01-timeseries-compliance-sysid`.

## Paired Results (`gdrive://hp-sim5-artifacts`)

| Scenario | Seed | Mode | Schedule | Sweeps | Probed Sw | Steps | Sim (s) | Stop Reason | Acc (mm) | Prec (mm) | M666 S (N) | True EA (N) | Experiment ID |
|---|---:|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---|
| `hp5r_hyst_stickslip` | 1 | eq-strain | `all` | 9 | 9 | 36 | 4138 | `stable-estimate` | 1.67 | 1.42 | 14429.1 | 18000 | `adaptive-probe-20261201-hp5r-stickslip-s1-all` |
| `hp5r_hyst_stickslip` | 1 | eq-strain | `adaptive` | 9 | 2 | 8 | 3908 | `stable-estimate` | 1.77 | 1.33 | 13859.6 | 18000 | `adaptive-probe-20261201-hp5r-stickslip-s1-adaptive` |
| `hp5r_hyst_stickslip` | 3 | eq-strain | `all` | 5 | 5 | 10 | 2606 | `good-fit` | 2.07 | 1.11 | 13137.4 | 18000 | `adaptive-probe-20261201-hp5r-stickslip-s3-all` |
| `hp5r_hyst_stickslip` | 3 | eq-strain | `adaptive` | 5 | 4 | 8 | 2585 | `good-fit` | 2.03 | 1.02 | 13335.4 | 18000 | `adaptive-probe-20261201-hp5r-stickslip-s3-adaptive` |
| `hp3_hyst_stickslip` | 1 | eq-strain | `all` | 11 | 11 | 44 | 4580 | `stable-estimate` | 1.06 | 1.03 | 15929.9 | 18000 | `adaptive-probe-20261201-hp3-stickslip-s1-all` |
| `hp3_hyst_stickslip` | 1 | eq-strain | `adaptive` | 7 | 2 | 8 | 3228 | `stable-estimate` | 1.53 | 0.60 | 15660.1 | 18000 | `adaptive-probe-20261201-hp3-stickslip-s1-adaptive` |
| `hp3_hyst_stickslip` | 2 | eq-strain | `all` | 10 | 10 | 40 | 4364 | `stable-estimate` | 1.65 | 1.21 | 15850.3 | 18000 | `adaptive-probe-20261201-hp3-stickslip-s2-all` |
| `hp3_hyst_stickslip` | 2 | eq-strain | `adaptive` | 10 | 2 | 8 | 4118 | `stable-estimate` | 2.32 | 2.06 | 15634.1 | 18000 | `adaptive-probe-20261201-hp3-stickslip-s2-adaptive` |
| `hp3_ea08` | 1 | eq-strain | `all` | 6 | 6 | 24 | 3207 | `stable-estimate` | 0.21 | 1.50 | 15981.2 | 16000 | `adaptive-probe-20261201-hp3-ea08-s1-all` |
| `hp3_ea08` | 1 | eq-strain | `adaptive` | 6 | 2 | 8 | 3073 | `stable-estimate` | 0.23 | 1.13 | 15962.1 | 16000 | `adaptive-probe-20261201-hp3-ea08-s1-adaptive` |
| `hp5r_nominal` | 1 | eq-strain | `all` | 6 | 6 | 24 | 3085 | `good-fit` | 1.24 | 0.69 | 19572.3 | 20000 | `adaptive-probe-20261201-hp5r-nominal-all` |
| `hp5r_nominal` | 1 | eq-strain | `adaptive` | 6 | 2 | 8 | 2946 | `good-fit` | 1.23 | 0.85 | 19562.2 | 20000 | `adaptive-probe-20261201-hp5r-nominal-adaptive` |
| `hp3_ea08` | 1 | no-eq | `all` | 7 | 7 | 28 | 2467 | `stable-estimate` | 0.70 | 2.10 | 15965.0 | 16000 | `adaptive-probe-20261201-hp3-ea08-noeq-s1-all` |
| `hp3_ea08` | 1 | no-eq | `adaptive` | 7 | 3 | 12 | 2345 | `stable-estimate` | 0.72 | 1.27 | 15917.5 | 16000 | `adaptive-probe-20261201-hp3-ea08-noeq-s1-adaptive` |

*Note:* Both `adaptive-probe-20261201-hp5r-stickslip-s2-{all,adaptive}` timed out at 3600 s wall time due to 6-worker contention on Colab; subsequent Colab batches use `--workers 4`.
