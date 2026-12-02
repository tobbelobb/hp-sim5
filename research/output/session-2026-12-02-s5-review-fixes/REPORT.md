# S5 review fixes: session traces, legacy fallback, pair matching

Follow-up to the [S5 winding-history report](../session-2026-12-02-s5-winding-history/REPORT.md), which this partly supersedes. Branch `physics/review-autocal-fixes` from `a3bc2f1b`.

## Changes

- **Collector sessions.** `spool_trace` is a list of sessions, one per collector process. Each has a `session_id`, `mm_per_degree`, an `encoder_rezeroed` flag, the number of encoder reads it made (`read_count`), the read numbers of the stored rows (`read`), and columnar `angles_deg` and `forces_n` (null force = position mode). Every point stores `spool_trace_session` and `spool_trace_reads`, the reads made before it, so replay no longer depends on timestamps.
- **Compaction.** The collector stores a read only if an axis moved more than 0.05° or the forces changed. On the archived worn run that keeps 3,790 of 17,791 rows, and the replayed correction is unchanged to 0.0001 mm at every point. Tolerances of 0.02, 0.1 and 0.2° keep 4,480, 3,459 and 3,198 rows, also with no change.
- **Merge checks** (`_merge_spool_traces`). Snapshots of one session keep the longest, and must be prefixes of each other. A new session must use the same `mm_per_degree` and start within 1 mm of where the previous session stopped on every axis. Old dict-format traces cannot be merged.
- **Replay checks** (`_spool_trace` in `pose_fit.py`). Replay fails on malformed sessions, ragged columns, a mid-history re-zero, a scale differing from the config, and a point that is not in the trace. A dataset that mixes traced and untraced points fails, as does an empty trace.
- **Legacy datasets.** Datasets without `spool_trace` warn and use the per-pass model that S5 deleted (`extract_spool_history`, `_compute_pass_spool_overrides`, `spool_rest_correction_mm`). The S5 points-only fallback broke them. Refit from the true anchors (k = 0.8788, Δ = 0) on `b1mp-acc-clean` gives:

  | Code | Top Z (mm) | Worst anchor (mm) |
  | --- | --- | --- |
  | a3bc2f1b, points-only fallback | −1.483 | — |
  | before S5 | −0.217 | 1.118 |
  | this branch | −0.260 | 1.110 |

  The 0.04 mm gap comes from tensions: this branch estimates them once by point equilibrium, while the old code took them from each trial pose.
- **Finite base.** `SpoolStack` takes an optional `base_arc_mm`, as the simulator's `SpoolEnd` does. Payout past the base leaves a deficit at the base rho that winding refills first. Autocal does not know the base length, so it keeps the default, unlimited. Error of the per-point correction against simulator truth (rms / mean / max, mm):

  | Base arc (mm) | worn | clean |
  | --- | --- | --- |
  | unlimited | 0.027 / +0.015 / 0.107 | 0.025 / +0.020 / 0.054 |
  | 300 | 0.031 / −0.025 / 0.059 | 0.008 / −0.003 / 0.021 |
  | 100 | 0.057 / −0.045 / 0.106 | 0.018 / −0.014 / 0.041 |
  | 30 | 0.065 / −0.051 / 0.120 | 0.022 / −0.017 / 0.046 |
  | 0 | 0.067 / −0.053 / 0.128 | 0.024 / −0.018 / 0.048 |

  No single finite base beats unlimited on both runs, so the default stays.
- **Pairs.** A revisit pairs with the latest earlier forward point of its sweep with the same sensor anchor and drive setpoint. The pair counts only if every torque-controlled line moved past 0.5 mm into both points and reversed between them. The Δ fit drops slopes that are not finite and returns None, with a warning, when the gaps carry no Δ information or the topology is not in `SHEAVE_TOPOLOGY_VERIFIED` (HP5r only). It also runs under `--no-fit-home-offsets` and reports `d_delta_d_log_ea_n`.
- **`--score-only`** in `run_experiment.py` reads the scene keys and anchors from the run's `truth.json` and `scene.usda`. It no longer regenerates a different scene. Rescoring a copy of `b1mp-acc-clean` reproduces top Z −0.744 mm and leaves every file unchanged.

## Δ at true anchors and EA

`delta_pairs.py` on the archived `s5wh-*-seed1` datasets, converted to sessions with `v1_to_sessions.py`:

| Run | Pairs | Δ (N) | Gap rms (mm) |
| --- | --- | --- | --- |
| worn, strict (all torque lines reverse) | 90 | 0.3306 ± 0.0033 | 0.020 |
| worn, sensor line only | 108 | 0.3349 | 0.027 |
| clean, strict | — | 0.0008 | — |

Truth is 0.3077 N. Strict matching drops 30 of 120 pairs: 12 forward points at a leg start, which have no approach, and 18 whose extra-sensor line moved less than 0.5 mm. That removes about a sixth of the bias, but 0.023 N (7%) remains unexplained. Δ moves +0.34 N per unit log EA, so a 5% EA error is worth 0.017 N.

## Live acceptance runs

Same commands as the S5 report, on this branch. The "S5" rows are `s5wh-{worn,clean}-seed1`.

| Run | Code | Top Z (mm) | Worst anchor (mm) | Per anchor A B C D I (mm) | Fitted Δ (N) | S error | Range rms (mm) | Sweeps | Sim s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| worn | S5 | +0.506 | 0.728 | 0.34 0.74 0.64 0.09 0.51 | 0.3954 (+28.5%) | +13.5% | 0.046 | 6 | 4013 |
| worn | **this branch** | **+0.496** | **0.698** | 0.53 0.70 0.64 0.05 0.50 | **0.3751 (+21.9%)** | +13.5% | 0.046 | 6 | 4012 |
| clean | S5 | +0.486 | 0.486 | 0.36 0.29 0.24 0.17 0.49 | 0.0020 | −2.4% | 0.0025 | 5 | 3569 |
| clean | **this branch** | **+0.486** | **0.486** | 0.36 0.29 0.24 0.17 0.49 | **0.0007** | −2.4% | 0.0025 | 5 | 3570 |

- Both runs pass: \|top Z\| ≤ 1.15 mm.
- The worn Δ falls from 0.395 to 0.375 N. At the true anchors, `delta_pairs.py` gives 0.330 N at the true EA and 0.375 N at the run's fitted EA, which is 13.5% stiff. So the rest of the excess is the compliance probe's EA error (+0.045 N) on top of the 7% bias above. `d_delta_d_log_ea_n` is +0.34 N on this dataset. On the clean run it is +0.002 N, and Δ at the true anchors is 0.0008 N.
- `sweeps.json` is 1.95 MB (worn) and 1.96 MB (clean), down from 5.3 MB. The traces keep 3,957 of 19,858 reads (0.39 MB) and 4,193 of 17,221 reads (0.41 MB).
- Each run wrote a single collector session, so the live runs did not exercise the multi-session join.
- Runs are in `output/experiments/rvfix-{worn,clean}-seed1`. `sweeps.json` sha256 is `b783dc9597092bff…` (worn) and `00cb87e6be2ca807…` (clean).

## Remaining risks

- Δ is 7% high at true anchors and EA, for an unknown reason. D is a saturated estimate and inherits EA error. Live, the probe's +13.5% EA error brings it to +22%.
- Autocal assumes an unlimited base. A short real base would bias the correction by up to −0.05 mm.
- The 1 mm session-join tolerance has only been tested on synthetic data. Both live runs used a single session.
- Strict pairs discard a quarter of the revisits.
- Legacy datasets use tensions estimated once, not per trial (0.04 mm in top Z on `b1mp-acc-clean`).

## Reproduce

Scripts are in [scripts/](scripts/). Run them from the repo root with `PYTHONPATH=.`. The `b1mp-acc-*` runs and captures are from the [B1 diagnosis](../session-2026-12-02-b1-topz-diagnosis/REPORT.md). `trace-*.json` comes from `trace_from_events.py` in the [S5 report](../session-2026-12-02-s5-winding-history/REPORT.md).

- Legacy refit: `refit_legacy.py RUN 0.878821960694259 0.0`, with `PYTHONPATH` set to the checkout under test.
- Base arc: `base_arc_truth.py RUN trace-{bearing,clean}.json captures/{worn,clean}.jsonl.gz`.
- Compaction: `compact_check.py s5wh-worn-seed1/sweeps.json`.
- Δ: `v1_to_sessions.py RUN - out.json`, then `delta_pairs.py out.json RUN/truth.json`.
- Acceptance: `run_experiment.py output/experiments/rvfix-{worn,clean}-seed1 --base-machine hangprinter_5_pulley_reduced --seed 1 --stiffness-scale 0.9 --autocal-arg=--matched-pairs`, plus `--bearing-friction 0.002` for worn.
