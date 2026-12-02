# Autocal replays each drum's winding history (S5)

2026-12-02 | HP5r and HP4 simulation | S5, S6, A2, A10

> Superseded in part by the [S5 review fixes](../session-2026-12-02-s5-review-fixes/REPORT.md): the trace format is now per collector session, and datasets without a trace use the restored per-pass model, not the points-only fallback described here.

**Outcome: acceptance passes.** Autocal now keeps the simulator's LIFO coil stack per axis, replayed from a trace the collector logs of every encoder read. On the worn-bearing HP5r run, live top Z goes from −4.574 mm to **+0.506 mm**, with the worst anchor at 0.728 mm. On the clean control, top Z goes from −0.744 mm to **+0.486 mm**. The CI benchmarks improve on both machines: HP4 from 1.30 to 0.70 mm and HP5r from 1.22 to 0.23 mm. The main new problem is the sheave friction Δ fitted on the worn run, which is now 28% high instead of 2%.

## Model

- **Stack.** `SpoolStack` in `autocal/flex.py` mirrors `SpoolEnd` in `engine.rs`. Each axis keeps a list of coils `[arc, rho]`.
  - Winding pushes a coil stored at rho(T_s) = max(1 − K·T_s/R², 0.5) / (1 + T_s/EA), with T_s = F/(U·N), the spool-side tension in effect when the line is wound.
  - Payout pops the newest coils first, whatever the current tension. Below the coils it pays out the prewound base at `rho_init`.
  - The per-point correction is material − encoder length. It enters `stretch_corrected_lengths` as `spool_correction_mm`, on measured lines only.
- **Prewound base (S6).** The base is stored at rho(`M666 T`/(U·N)). `M666 T` is the configured counterpart of the simulator's `cablePath:initialStorageTension`, which is per strand and defaults to 0 N.
  - HP3, HP4, HP5 and HP5r set no T, so both levels store the base at rho = 1.
  - COPacabana (U = N = 1) sets the same per-axis values in its config and scene.
  - So no default changes, and the two levels agree on every shipped machine.
- **Trace.** `spool_trace.mjs` records every `M569.3` read that moved an axis, with the `M569.4` forces in effect. A null force marks position mode. `collect_sweep_data.mjs` keeps one trace per session, and datasets carry it as `spool_trace`. `_merge_sweep_datasets` keeps the union by time, including rejected acquisitions, which still wound and unwound the drums.
  - Each interval uses the force in effect at its end read, because the collector commands forces before it moves.
  - Points are read at the middle of their noise window on the same simulation clock.
- **Position-axis tension.** Position-mode axes have no commanded force, so `trace_spool_tensions` in `pose_fit.py` estimates it.
  - On rows where the unknown axes number at most the dimension count, it takes the rigid pose from the configured `M669` anchors. It then solves point equilibrium against the commanded torque-mode forces and the effector weight, clipped at 0 N.
  - On other rows each axis carries its last estimate, or 0 N before any, since all lines start slack.
- **Fallback.** Datasets without a trace use their own points as the history. The old path is deleted: `_compute_pass_spool_overrides`, `extract_spool_history`, `slice_spool_history`, `spool_rest_correction_mm` and the `history_lengths_mm` plumbing.

## Live acceptance runs

Both runs use `run_experiment.py --base-machine hangprinter_5_pulley_reduced --seed 1 --stiffness-scale 0.9 --autocal-arg=--matched-pairs`. The worn run adds `--bearing-friction 0.002`. True EA is 18,000 N and true Δ is 0.3077 N. The "before" rows are `b1mp-acc-bearing` and `b1mp-acc-clean`, collected with the old per-pass model ([matched-pair report](../session-2026-12-02-b1-matched-pairs/REPORT.md)).

| Run | Model | Top Z (mm) | Worst anchor (mm) | Per anchor A B C D I (mm) | Fitted Δ (N) | S error | Range rms (mm) | Sweeps | Sim s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| worn | before | −4.574 | 4.574 | 1.55 1.62 2.89 0.17 4.57 | 0.3147 (+2.3%) | +11.7% | 0.048 | 6 | 3652 |
| worn | **after** | **+0.506** | **0.728** | 0.34 0.74 0.64 0.09 0.51 | 0.3954 (+28.5%) | +13.5% | 0.046 | 6 | 4013 |
| clean | before | −0.744 | 0.744 | 0.48 0.24 0.62 0.58 0.74 | 0.0017 | −2.4% | 0.0066 | 5 | 3568 |
| clean | **after** | **+0.486** | **0.486** | 0.36 0.29 0.24 0.17 0.49 | 0.0020 | −2.4% | 0.0025 | 5 | 3569 |

The script's offline refit at true EA gives:

| Run | Before: top Z / worst (mm) | After: top Z / worst (mm) |
| --- | --- | --- |
| worn | −4.735 / 4.735 | +0.261 / 0.655 |
| clean | −0.289 / 1.148 | +0.592 / 0.592 |

- (a) **Passes.** \|top Z\| is 0.506 mm, within 1.15 mm. The worst anchor, 0.728 mm, sits between the clean run's before (0.744) and after (0.486) values.
- (b) **Passes.** \|top Z\| on the clean run goes from 0.744 to 0.486 mm, and the worst anchor from 0.744 to 0.486 mm. The range rms falls from 0.0066 to 0.0025 mm.
- The traces hold 17,791 rows (worn) and 15,655 rows (clean). That is about 2 MB of JSON, roughly 40% of each 5 MB dataset.
- Runs are in `output/experiments/s5wh-{worn,clean}-seed1`. `sweeps.json` sha256 is `ef74eb11b8aaee03…` (worn) and `f4b19fc62163581a…` (clean).

## CI benchmarks

Each benchmark ran as CI runs it: `scripts/autocal_benchmark_ci.py check MACHINE` (run=true), then `pytest -s -m heavy autocal/tests/test_autocal_benchmark.py::test_benchmark_MACHINE`. The base commit 3bc199ce and the change c1abb843 ran side by side on this machine. The last published history rows are at 262171df, which is 62 commits older, with a different fingerprint. Rows are in [benchmarks/](benchmarks/).

| Machine | 262171df (history) | 3bc199ce (base) | c1abb843 (this change) |
| --- | --- | --- | --- |
| HP4 accuracy | 1.05 mm, fp `958cb863e4` | 1.30 mm, fp `01d19a1fb6`, 7 sweeps, 3564 s, stable-estimate | **0.70 mm**, fp `9bbe027b12`, 6 sweeps, 3223 s, stable-estimate |
| HP4 precision | — | 0.746 mm | 0.730 mm |
| HP5r accuracy | 1.24 mm, fp `4c9501367f` | 1.22 mm, fp `ea41c8da5c`, 6 sweeps, 3010 s, good-fit | **0.23 mm**, fp `afd4a0853c`, 6 sweeps, 3007 s, good-fit |
| HP5r precision | — | 0.567 mm | 0.694 mm |

Accuracy improves on both machines. HP5r's estimated anchor uncertainty grows by 0.13 mm, but it still stops on good-fit.

## Offline validation on the archived captures

The B1 diagnosis captures (`b1mp-acc-*`) record the simulator's true material for every point. `trace_from_events.py` rebuilds the collector trace from each run's `events.jsonl`. `truth_corr.py` gives the true correction, material − encoder.

Error of the per-point storage correction against simulator truth:

| Run | Points-only fallback (rms) | Trace (rms / max) | Trace bias |
| --- | --- | --- | --- |
| worn | 0.079 mm | 0.028 / 0.107 mm | +0.015 mm |
| clean | 0.051 mm | 0.025 mm | +0.020 mm |

The trace error is mostly a constant per-axis offset of 0.02–0.04 mm plus about −3e-5·l. After removing a linear fit, 0.002–0.007 mm rms is left; worn axis 0 is the exception at 0.032 mm.

Refit from the true anchors (`refit.py`, `fit_pose_least_squares`):

| Run | Settings | Points-only top Z (mm) | Trace top Z / worst (mm) |
| --- | --- | --- | --- |
| worn | true EA, Δ = 0.3077 | −3.460 | +0.940 / 1.210 |
| worn | live k 0.9949, Δ 0.3147 | −3.353 | +0.744 / 0.777 |
| clean | true EA, Δ = 0.3077 (the worn value; `refit.py` applies it to both runs) | −3.245 | −0.784 / 0.832 |
| clean | live k 1.0, Δ = 0 | −1.735 | +0.546 / 0.599 |

## Position-axis tension: accuracy and sensitivity

`replay_spool.mjs` replayed the archived worn run in the simulator and reproduced all 17,812 recorded encoder reads exactly. The spool-side tension of each axis is the mean over its strands of the spool joint's constraint force. `tension_truth.py` compares that with the estimate, divided by U·N. All values are spool-side, per strand.

| Axes | Rows | True mean | Estimate error, mean | rms | p95 \|error\| |
| --- | --- | --- | --- | --- | --- |
| A–D, position mode | 6,441–10,354 per axis | 3.9–4.1 N | +0.21 to +0.28 N | 0.88–0.98 N | 1.21–1.33 N |
| I (top), always position mode | 17,812 | 1.00 N | −0.07 N | 0.38 N | 0.79 N |
| A–D, torque mode (commanded) | 7,458–11,371 per axis | 1.8–2.7 N | −0.00 to +0.03 N | 0.24–0.37 N | 0.30–0.64 N |

In the torque-mode rows, the commanded force is unbiased. Its scatter is bearing friction and dynamics, which the commanded value cannot see.

Sensitivity of the worn-run correction error to the tension estimate (axis force F):

| Variant | Worn rms / mean (mm) | Clean rms (mm) |
| --- | --- | --- |
| Equilibrium + carry (implemented) | 0.0279 / +0.0149 | 0.0253 |
| Carry-forward only | 0.0330 / +0.0043 | 0.0185 |
| Position axes at 0 N | 0.0291 / −0.0032 | 0.0188 |
| +5 N on position axes | 0.0541 / +0.0351 | 0.0547 |
| −5 N on position axes | 0.0212 / +0.0040 | 0.0184 |
| +1 N on every axis | 0.0376 / +0.0244 | 0.0388 |

- The correction shifts by about 0.01 mm per newton of force error on every axis. One axis-newton is 1/(U·N) N per strand.
- The analytic slope, about 1.67e-5 mm per mm of wound line per axis-newton on the HP5r lower axes, gives the same order over the roughly 500 mm that the collection winds.
- The estimate's per-strand bias of about +0.25 N on the lower axes accounts for most of the +0.015 mm mean.
- Equilibrium is kept because it is the only variant tied to physics rather than tuned to this run. The simpler variants win on clean rms only by cancelling biases.

## Tests

- New T0 tests in `test_flex.py`:
  - winding at T1, then at T2;
  - payout of the newest coil first, at a changed tension;
  - a reversal past the coils into the prewound base;
  - a held axis, which keeps its coils while the tension changes;
  - a trace with missing reads, and no correction without spool physics.
- Also new:
  - `test_pose_fit.py`: the collector trace replaces the point history, and a masked fit leaves the kept rows identical.
  - `test_workspace.py`: merges keep the union of traces.
  - `spool_trace.test.mjs`: jest test for the collector trace.
- `pytest autocal/tests --ignore=autocal/tests/test_swivel_pulley.py`: 617 passed, 5 failed.
  - 2 are known failures in `test_autocal_no_collect`.
  - 1, `test_filter_pass_spool_fit::test_simulation_position_objective_score_is_near_zero_for_consistent_point`, also fails at 3bc199ce.
  - 2 in `test_legacy_zero_buildup` need the `auto-calibration-simulation-for-hangprinter` submodule, which is not initialized in this worktree.
- `jest autocal/control`: 27 suites, 203 tests passed.
- No simulator `SpoolEnd` test was added. A direct comparison needs a full native scene, and the bit-exact replay above already compares the two models per point on real collection traffic.

## Risks

- **Δ is now 28.5% high on the worn run** (0.395 against 0.308 N), against 2.3% before. Before this change, Δ partly absorbed the storage error. It now appears to absorb the remaining storage bias and the S error (+13.5%). Top Z no longer depends on it, but the exported D would over-compensate in firmware.
- **The fallback is worse than the old model for legacy datasets** (no `spool_trace`). On the clean capture at the live k and Δ = 0, top Z is −1.74 mm with the fallback, against −0.74 mm live with the old per-pass override. Only datasets collected before this change are affected.
- **Hardware history has gaps.** Each autocal process starts a new trace, and the union by time joins them. The model assumes the history begins at encoder zero after homing, on a drum prewound at `M666 T`. Any motion outside the collector before collection is not logged: a print, a manual jog, or a re-home without re-zeroing. On hardware, merges need one clock across processes, and the collector uses `Date.now()` when there is no simulation clock.
- **Sampling.** Motion between encoder reads is invisible, and each interval uses the force at its end read. Fast moves with tension transients would wind at the wrong rho.
- **Position-axis estimate.** It uses the configured anchors, which may be several millimetres off before calibration. It also ignores bearing loss, which causes the +0.25 N per-strand bias.
- **Dataset size.** About 2 MB of extra JSON per HP5r dataset.

## What firmware or Flex would need to keep the same history

- A per-axis coil stack of (arc, rho) entries. Each step that winds line would push or merge an entry at rho of the spool-side tension in effect. That is the flex-planned force F/(U·N), the same tension the V and K terms use now.
- Payout would pop the newest entries. The V and K payout term would come from the stack instead of the current tension (`HangprinterKinematics.cpp` strained-storage term, Flex `FlexDistances`, and the forward transform).
- A prewound base at rho(`M666 T`), reset on homing, plus a rule for power cycles: either persist the stack or require a re-home from a known winding state.
- Bounded memory: merge entries whose rho differs by less than a tolerance (autocal merges only equal rho), or cap the stack and fold the oldest entries into the base.
- The same reconstruction in autocal's export path, so firmware starts from the history autocal assumed, or an approved [A10](../../../PHYSICS_implementation_map.md#a10) exception with a numeric bound on the printing error.

## Reproduce

Scripts are in [scripts/](scripts/). Run Python with `PYTHONPATH=<repo>` from the repo root.

- Rebuild a trace from an archived run: `trace_from_events.py RUN/sweeps.headless/events.jsonl trace.json`.
- Refit with and without the trace: `refit.py RUN trace.json K DELTA`.
- Replay true spool state: `node replay_spool.mjs ROOT RUN out.jsonl`.
- Compare tensions with truth: `tension_truth.py RUN/sweeps.json trace.json out.jsonl`.
