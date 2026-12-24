# Is perfect-servo Autocal worse than ODrive beyond run-to-run noise? (PR #284)

**Verdict: yes. The worsening is real and reproducible, not run-to-run noise.** The headless Autocal benchmark path has no seed or noise input. It is deterministic: five repeats of each machine and setting gave bit-identical measurements and the same final M669. Run-to-run SD is therefore 0 mm, so every difference below exceeds the noise. On the pass/fail outcome alone, HP3 is significant (Fisher exact p = 0.008). On accuracy, HP5 and slideprinter are as significant as five-versus-five ranks allow (Mann–Whitney p = 0.004). With zero variance, these p-values add little. The repeats are copies of one outcome, not independent draws.

This answers the noise question only. It does not show that perfect servos are worse across machines in general. That would need varied plant inputs. One such input (an imperfect HP3, seed 2) points the same way, with n = 1.

## Setup

- Revision `d4d1b0e088e76f4eadbdb68c2e15cbaaf38a3582` (PR #284 head, detached), run on Google Colab (`colab-cpu-8c`, 4 workers, high-mem) through `scripts/hp_sim5_run.py batch --backend colab`. No local fallback was needed. `doctor` passed first.
- Each run is `autocal/autocal.py --headless-sim` with the benchmark's settings from `autocal/tools/benchmark_history.py`: `--patience 8`, `HP_SIM5_AUTOCAL_MAX_PHYSICS_STEPS=4500000`, `--recording-mode none`, single-threaded BLAS/XLA, and the native solver. The slideprinter uses its catalogued `autocal_scene` (`public/usd_scenes/calibration/slideprinter.usda`), the same fixture the benchmark uses.
- Servo setting: `HP_SIM5_SERVO_SPEEDUP=perfect` or `HP_SIM5_SERVO_SPEEDUP=1`. `scripts/autocal_headless.mjs` reads this at this revision and defaults to `1` (the scene's ODrive).
- Scoring (`analyze.py`) calls the benchmark's own `benchmark_metrics` for `accuracy_mm`, with the same truth and scene arguments as `test_autocal_benchmark.py`. It also calls the benchmark's own checks for pass/fail: `verify_applied_calibration`, and for HP5 `verify_extra_sensor_dataset`. The test's check that service PIDs have exited was skipped, because those processes ran on the Colab VM.
- Noise knob search: the benchmark path for `hangprinter_3`, `hangprinter_5` and `slideprinter` exposes no seed, sensor noise or start-state input. Catalog scenes are fixed. The only `Math.random` in the collector creates a command ID. The only seed is `autocal/tools/imperfect_machine.py --seed`, which perturbs the plant (anchor positions and stiffness). That changes the machine and its truth, so it measures machine-to-machine variation, not noise. It was therefore used only for the single varied input.
- Design: 3 machines × 2 settings × 5 identical repeats (30 runs), plus 1 varied input. That input is HP3 imperfect seed 2 × 2 settings, with scene `inputs/hp3-imperfect-seed2/input-scene.usda` (sha256 `21bb563b…ec41f`), passed as `HP_SIM5_AUTOCAL_SCENE`.

## Results

| machine | setting | pass | accuracy_mm mean | SD (5 repeats) | distinct measurement sets / final M669 | stop reason |
|---|---|---|---|---|---|---|
| hangprinter_3 | perfect | 0/5 | — (no fit applied) | — | 1 / 1 | joint-budget-exhausted |
| hangprinter_3 | ODrive (s = 1) | 5/5 | 0.69 | 0 | 1 / 1 | joint-validation |
| hangprinter_5 | perfect | 5/5 | 1.80 | 0 | 1 / 1 | joint-validation |
| hangprinter_5 | ODrive | 5/5 | 0.34 | 0 | 1 / 1 | joint-validation |
| slideprinter | perfect | 5/5 | 0.98 | 0 | 1 / 1 | joint-validation |
| slideprinter | ODrive | 5/5 | 0.30 | 0 | 1 / 1 | joint-validation |

| machine | pass test (Fisher exact, two-sided) | accuracy difference perfect − ODrive | run-to-run SD | effect size | Mann–Whitney (two-sided) | Welch t |
|---|---|---|---|---|---|---|
| hangprinter_3 | 0/5 vs 5/5, p = 0.0079 | n/a (perfect never applies a fit) | 0 | — | — | — |
| hangprinter_5 | 5/5 vs 5/5, p = 1 | +1.46 mm (5.3×) | 0 | ∞ (SD = 0) | p = 0.0040 | undefined (zero variance) |
| slideprinter | 5/5 vs 5/5, p = 1 | +0.68 mm (3.3×) | 0 | ∞ (SD = 0) | p = 0.0040 | undefined (zero variance) |

Varied input (n = 1 per setting), HP3 imperfect seed 2: perfect **failed** (joint-budget-exhausted, after 1557.7 simulated s), while ODrive **passed at 0.96 mm**.

### Determinism evidence

- Within each cell, the five `sweeps.json` files differ only in wall-clock `timestamp` and spool-trace session IDs. `measurement_sha256` in `runs.csv` hashes everything else, and it is identical within every cell. Simulated time is identical too, for example 1107.482 s for every HP3 ODrive repeat and 1860.642 s for every HP3 perfect repeat.
- The ODrive accuracies (0.69, 0.34, 0.30 mm) equal the single-run values reported earlier on PR #284, which ran on a different host. The result is therefore also reproducible across hosts.
- Accuracy is quantised to 0.01 mm because M669 is written to two decimals.

## Caveats

- Zero run-to-run variance makes formal significance trivial. The Fisher and Mann–Whitney p-values are the smallest that 5-versus-5 designs allow, and they treat deterministic copies as independent draws. The substantive statement is that the outcome does not vary between repeats.
- Whether perfect servos worsen Autocal in general is a different question about variation across plants. It is not answered here beyond the one varied HP3 input. No causes were investigated.
- Only `hangprinter_3`, `hangprinter_5` and `slideprinter` were run. This does not cover `hangprinter_3_hyst_stickslip`, `hangprinter_4` or the HP5r variants.
- Reproduction note: `run_autocal` in `benchmark_history.py` passes only a whitelist of environment variables, so `pytest -m heavy autocal/tests/test_autocal_benchmark.py` at this revision always runs with the default servo (ODrive). This study therefore ran the same command and settings through `hp_sim5_run.py`.
- The first Colab attempt failed in 58 s, before any simulation, because the worktree's RRF submodules were not checked out (`attempt1-failed-rrf-build.json`). After `git submodule update`, the batch was rerun under new IDs (`srvsig2-*`). The checkout was dirty only through untracked files: this session directory and the copied imperfect scene.

## Files

- `manifest.json`: the 32 experiment specs (IDs, env, settings, revision).
- `batch-results.json`, `batch.log`: the runner's output.
- `runs.csv`, `runs.json`: per-run ID, revision, setting, repeat, seed (none, or imperfect seed), pass/fail, reason, accuracy, precision, stop reason, simulated s, final M669, measurement hash, RRF and physics hashes.
- `stats.json`: per-cell statistics and tests. `analyze.py` regenerates `runs.*` and `stats.json` from `output/experiments/srvsig2-*`.
- `evidence/runs.tar.xz` (sha256 `96188455…e540`): each run's `result.json`, spec, experiment manifest, `sweeps.json`, `full_auto_log.jsonl`, headless manifest and rough-bootstrap checks.
- `inputs/hp3-imperfect-seed2/`: the varied-input scene and its `imperfection.json` (truth).

Reproduce: `.venv/bin/python scripts/hp_sim5_run.py batch research/output/session-2026-12-24-autocal-servo-significance/manifest.json --backend colab --high-mem --workers 4 --output batch-results.json --summary`. This needs the RRF submodules and the untracked scene copied to `public/usd_scenes/research-tmp/hp3-imperfect-seed2.usda`. Then run `analyze.py`.
