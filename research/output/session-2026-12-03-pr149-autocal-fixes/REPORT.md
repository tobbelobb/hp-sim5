# PR #149 autocal fixes (2026-12-03)

Branch `physics/pr149-autocal-fixes`, from PR #149's head `dc0fb2cc`. Each item is one commit.

| Item | Commit | Change |
| --- | --- | --- |
| P1-a | `672d547d` | A matched pair counts only if every torque-controlled line moved past the deadband into both points. |
| P1-b | `063aa971` | With K or V active, a dataset without `spool_trace` is an error. `run_full_auto` and the CLI refuse to append to one before collecting. The legacy per-pass model is deleted. |
| P2-a | `795eadb6` | `SpoolStack` loses its unreachable finite base, and its merge tolerance now matches `SpoolEnd`'s (1e-6). New parity test against the native simulator. |
| P2-c | `45bca999` | The collector saves the trace again after `--return-to-origin`. Jest and an end-to-end restart test cover it. |
| creep | `aaa2595f` | VarPro `creep` is removed. `hyst` keeps its own gate. |
| P2-b | `29874e56` | The anchor covariance marginalises Δ. |

## SpoolStack against SpoolEnd

`autocal/tests/spool_end_trajectory.mjs` drives one HP3 spool through five phases in the native simulator. Each phase winds or pays out under a different pull, and the run ends past where it started. Every physics step records the drum's geometric arc, its stored material and the spool-side segment tension. `test_spool_parity.py` replays these rows through `spool_trace_corrections`. Each step winds at the tension the previous step ended with. The replay matches the simulator's material-minus-encoder correction to 1e-9 mm. The run uses K at 1e-5 m/N with T = 0, and K at 2e-5 m/N with T = 20 N. Tensions range from 0 to 42 N, and corrections reach 1.6 mm and 3.0 mm.

**Read sampling** (`scripts/read_sampling.py`). Real traces are encoder reads, not physics steps. When the same trajectory is replayed from every n-th step, the error grows:

| Reads every | K 1e-5, T 0 (max corr 1.58 mm) | K 2e-5, T 20 N (max corr 2.95 mm) |
| --- | --- | --- |
| 1 step | 9e-13 mm | 2e-12 mm |
| 5 steps | 0.36 mm | 0.68 mm |
| 15 steps | 0.65 mm | 1.22 mm |
| 30 steps | 1.37 mm | 2.56 mm |

This trajectory is deliberately harsh: tension swings by tens of newtons within a few reads. Collection holds the commanded force while lines move. On the archived worn HP5r run, the per-point correction is off by 0.028 mm rms (session-2026-12-02-s5-winding-history).

**Remaining differences from `SpoolEnd`.** These are deliberate:
- The base is unlimited; the simulator's is finite.
- The stack is unbounded; the simulator caps it at 256 coils.
- Tensions are commanded or estimated, not simulated.
- The trace is sampled at encoder reads, not at every physics step.

## Anchor sensitivity of the winding replay

`scripts/anchor_sensitivity.py`, run on `rvfix-worn-seed1` with k = 0.9786 and Δ = 0.3751 N. Position-mode tensions come from equilibrium at the configured (M669) anchors. The script moves all five anchors and refits from the true anchors at fixed k and Δ. The "winding only" column changes only the replayed corrections. The configured anchors give a largest |correction| of 0.279 mm, top Z +0.451 and worst anchor 0.764 mm.

| Move | Correction change rms / max (mm) | Top Z (mm) | ΔZ | ΔZ winding only | Worst (mm) |
| --- | --- | --- | --- | --- | --- |
| radial −20 mm | 0.0008 / 0.0041 | +0.399 | −0.052 | −0.0521 | 0.755 |
| radial −5 mm | 0.0002 / 0.0010 | +0.438 | −0.013 | −0.0128 | 0.762 |
| radial +5 mm | 0.0002 / 0.0010 | +0.464 | +0.013 | +0.0126 | 0.766 |
| radial +20 mm | 0.0008 / 0.0039 | +0.501 | +0.050 | +0.0498 | 0.772 |
| random −20 mm | 0.0009 / 0.0043 | +0.429 | −0.022 | −0.0219 | 0.739 |
| random −5 mm | 0.0002 / 0.0011 | +0.445 | −0.005 | −0.0054 | 0.757 |
| random +5 mm | 0.0002 / 0.0011 | +0.456 | +0.005 | +0.0054 | 0.770 |
| random +20 mm | 0.0009 / 0.0043 | +0.472 | +0.021 | +0.0214 | 0.789 |

The winding replay accounts for all of the top-Z change. A 20 mm configuration error moves top Z by at most 0.05 mm, well inside the 1.15 mm target.

## Δ uncertainty

The anchors are fitted at the matched-pair estimate of Δ. The anchor covariance now adds the variance of that estimate, using the two-stage formula I_eff = I − b bᵀ/(1/σ_Δ² + bᵀ I⁻¹ b), where b = Jᵀ ∂r/∂Δ / σ². A Monte Carlo check of the two-stage fit (`test_fixed_estimate_uncertainty_matches_the_two_stage_fits_spread`) reproduces this covariance within 3%.

## Acceptance (HP5r, seed 1, `--matched-pairs`)

Runs from `research/output/session-2026-12-01-timeseries-compliance-sysid/run_experiment.py`, `--stiffness-scale 0.9`. The worn run adds `--bearing-friction 0.002`. All runs use the native engine built from PR #149's head (`dcb3dc8f`). The archived `rvfix-*` runs used `ed618ea9`, which predates PR #149's changes to worn-wheel friction in the engine. "Strict pairs" counts `matched_pairs` on the final dataset.

| Run | Code | Top Z (mm) | Worst anchor (mm) | Δ (N, truth 0.308) | EA error | Sweeps / points | Strict pairs |
| --- | --- | --- | --- | --- | --- | --- | --- |
| clean | this branch | +0.486 | 0.486 | 0.0007 | −2.4% | 5 / 200 | 82 |
| worn | this branch | **−4.314** | **4.314** | 0.410 | +33.2% | 7 / 280 | 80 |
| worn | PR #149 head `dc0fb2cc` | **−4.314** | **4.314** | 0.410 | +33.0% | 7 / 280 | – |
| worn, archived `rvfix-worn-seed1` | PR #149 head, older engine | +0.496 | 0.698 | 0.375 | +13.5% | 6 / 240 | 90 of 120 (strict rule, true anchors) |

- The clean run reproduces the archived clean run to the third decimal.
- Both worn runs on the new engine fail the |top Z| ≤ 1.15 mm target. They collect the same sweeps, and their top Z agrees to 1e-6 mm. These commits therefore do not cause the regression; the engine change between `ed618ea9` and `dcb3dc8f` does. The worn data diverge from the archived run in the first tuning step (d_max 3512.880° vs 3512.960°).
- The failure is mostly the compliance probe's EA, at +33% against +13.5% before. Refitting the same worn data at the true EA gives top Z −1.22 mm and worst anchor 1.59 mm (−1.22 mm on the PR #149 head). That still misses the target, so the new engine's worn wheels also bias the geometry.
- The probe reports `apparent_transient_frac` 0.000 on the new engine, against 0.404 on the old one. Diagnosing this is the next step, and it belongs to the engine/probe side, outside this branch's scope.

## Remaining limitations

- **The worn HP5r acceptance fails on PR #149's engine build**, with this branch and without it (above).

- The CIs are still conditional on the fitted EA (`spring_k_multiplier`), and EA moves Δ by about 0.34 N per unit log EA.
- Pose planning ranks candidates on information conditional on Δ.
- Read sampling and estimated position-mode tensions limit the winding replay. Both are bounded above for the archived runs but are not modelled.
- Firmware and Flex/Fwd have no winding-history or sheave-friction model ([A2](../../../PHYSICS_implementation_map.md#a2), [A10](../../../PHYSICS_implementation_map.md#a10)). Nothing in this branch changes that.
