# B1 sheave friction from matched pairs (A2 at the autocal level)

Date: 2026-12-02. Branch `physics/a2-b1-matched-pairs`, based on ee8ab3a6.

**Outcome:** matched pairs identify the sheave friction Δ within 3%. They do not close A2: top Z on a
worn-bearing HP5r stays at about −4.6 mm, even with the true Δ and EA. The code stays opt-in
(`--matched-pairs`, default off), and the default path is bit-identical.

## Method

`--matched-pairs` revisits every sweep point from half a step beyond it, which reverses every
moving line. The revisit records the angles it came from (`approach_angles_deg`), and
`line_motion_directions` takes the revisit's direction from them. A pair differs only in the sign of
the sheave loss on its torque-controlled lines, so unrecorded force biases that do not reverse
cancel in the gap.

`fit_sheave_friction_from_pairs` holds the geometry at the offset fit. It fits one shared Δ to the
residual gaps by Gauss-Newton, with MAD rejection, bounded to [0, 2] N. `fit_stage` then refits with
Δ, and `PosePhysicalModel` carries it through VarPro, covariance, jackknife and observed-data
planning. The summary exports D = Δ·Σn_k per axis as `sheave_friction`.

## Runs

All runs use `run_experiment.py --base-machine hangprinter_5_pulley_reduced --seed 1 --stiffness-scale 0.9`.
Bearing runs add `--bearing-friction 0.002`, which gives Δ = 0.3077 N with layering off. Runs are in
`output/experiments/b1mp-*`.

| Run | Pairs | Sweeps | Points | Sim s | Live top Z | Worst anchor | Fitted Δ (N) | S err |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| base-clean | no | 5 | 100 | 2515 | −0.764 | 0.764 | — | −2.4% |
| base-bearing | no | 6 | 120 | 2492 | −2.954 | 2.954 | — | +3.2% |
| acc-clean | yes, Δ used | 5 | 200 | 3568 | −0.744 | 0.744 | 0.0017 | −2.4% |
| acc-bearing | yes, Δ used | 6 | 240 | 3652 | −4.574 | 4.574 | 0.3147 (+2.3%) | +11.7% |
| pilot-clean | yes, Δ = 0 | 5 | 200 | 3568 | −0.734 | 0.734 | — | −2.4% |
| pilot-bearing | yes, Δ = 0 | 9 | 360 | 4585 | −4.684 | 4.684 | — | +19.8% |

The pilots ran with pair collection but before the fit used Δ.

Acceptance:
- (a) Fails. Δ is within ±25%, but |top Z| = 4.57 mm, not ≤ 1.15 mm.
- (b) Passes. On the clean run Δ ≈ 0, with no regression: −0.744 mm against −0.764 mm.
- (c) Passes. The tests are `autocal/tests/test_sheave_friction.py` and the JS matched-pair test.
- (d) Passes. A no-collect replay of b1mp-base-bearing gave identical log records, except the new
  `sheave_friction: null` summary key.

## Analysis

`pilot_pairs.py DATASET TRUTH --k-mult 0.9` runs an offline check at true EA. On the acc-bearing
dataset:
- Pair Δ = 0.283 ± 0.004 N from 120 pairs, and the same value at the true geometry.
- Residual RMS falls from 0.099 mm (Δ = 0) to 0.048 mm.
- Top Z: −4.74 mm at Δ = 0, −4.80 mm at the pair Δ and −4.73 mm at the true Δ.

The model explains the pair gaps but not the anchors.

Which sweeps are fitted matters more than Δ. These fits use true EA and start at the true anchors:

| Sweeps | Top Z at Δ = 0 | Top Z at true Δ |
| --- | --- | --- |
| first 4 | −1.06 | −1.80 |
| first 5 | −4.56 | −4.67 |
| all 6 | −4.74 | −4.73 |
| all except sweep 4 | −0.94 | −2.00 |

pilot-bearing, from the same seed, also drifts to −3 to −5 mm as sweeps are added. One earlier
replay on its 4-sweep partial dataset gave +1.09 mm, which was misleading.

The residuals at the true geometry and true Δ, split into forward points and revisits, show what is left:
- The two sides agree within each sweep, so the reversing part is modelled.
- Each sweep keeps a common offset of 0.02–0.09 mm. The clean run's offsets are about 0.01 mm.
- At Δ = 0, forward points sit near zero and revisits sit high. The symmetric ±Δ model splits that gap.
- Forward points alone at Δ = 0 fit with RMS 0.034 mm, about the clean level, yet give top Z −5.85 mm.

On the static points the friction therefore looks like geometry. Scaling the assumed direction of
the sensor or extra-sensor lines by −1, 0, 1 or 2 never brings top Z inside −2.9 mm, and the best
RMS comes with no friction on those lines. Sheave friction acting on torque-line forces cannot
explain the bias.

The remaining candidate is not tested here: effector moments. The effector-side wheels apply
unequal strand tensions at different attachment points, which tilts the effector. A point-effector
pose fit cannot represent that. It needs instrumenting the simulator's effector orientation in
these runs.

## Removed

The joint fit `fit_pose_least_squares(..., fit_sheave_friction=True)` is gone. It had no CLI flag,
and on live data it trades Δ against unrecorded force biases. `replay_b1.py` in
`session-2026-12-02-b1-sheave-friction` used it and now needs the commit before 1a77e687.

## Risks

- No firmware reads D. The export appears only in the summary, and the transform side is in
  `planning/b1-sheave-friction-spec.md`.
- Candidate sweeps plan with Δ = 0.
- With pairs and Δ on the worn machine, the S estimate moved from +3.2% to +11.7%. Δ and the probed
  stiffness are not independent there.
- Pairs double the points and cost about 45% more simulated time.

## Scripts

Run from the repo root with `.venv/bin/python`:
- `pilot_pairs.py DATASET TRUTH [--k-mult K]`
- `sweep_subsets.py DATASET TRUTH`
- `forward_revisit_split.py DATASET TRUTH [K]`
- `residual_offsets.py DATASET TRUTH DELTA`
- `direction_roles.py DATASET TRUTH forward|revisit|all`

DATASET is `output/experiments/b1mp-*/sweeps.json`, and TRUTH is the `truth.json` beside it.
