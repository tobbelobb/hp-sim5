# B1 sheave friction in autocal's pose fit: offline replay (2026-12-02)

Asymmetry A2 (PHYSICS_implementation_map.md): the simulator has Coulomb bearing friction on its
wheels (B1), and autocal does not model it. With bearing friction only, autocal's top anchor ends
up at Z −5.84 mm live and −6.03 mm with oracle EA. The clean reference reaches 1.15 mm.
Spec: planning/b1-sheave-friction-spec.md.

**Verdict: NO-GO.** The specified model does not meet acceptance (a). With the true Δ it leaves the top anchor at
−5.05 mm, against a target of |top Z| ≤ 1.15 mm. Fitting Δ returns 0. The bias does sit in the forces on the
torque-mode lines, but the simulator's realized wheel loss varies from leg to leg. A last-motion,
saturated-band model cannot reproduce that variation from the recorded data.

## Model added (opt-in, default off)

All changes are in `autocal/pose_fit.py` and `autocal/flex.py`. `fit_pose_least_squares(..., sheave_friction_n=Δ, fit_sheave_friction=bool)`
defaults to Δ=0, which is bit-identical to the old path. Only the non-VarPro pose fit uses it. There is no CLI flag.

- **Strand tensions.** Each rope carries T0 on the spool side. Strand k has passed n_k wheels, so it
  carries T0 − s·Δ·n_k. The rope's force on the effector is U·T0 − s·Δ·Σn_k. For a whole axis,
  F_effector = F_cmd − s·Δ·N·Σn_k.
- **Commanded vs effector force.** Recorded forces are commanded motor forces (spool side), and so are
  `sensor_force_n`, the extra-line `force_n` and the passive force. Equilibrium uses the effector side,
  `_known_forces`, which subtracts the excess. Line stretch is unchanged by B1:
  Σ_k T_k·d = U·d·mean(T) = d·F_effector/N. Only the guy segment and spool storage see the spool
  side, through `guy_excess_n` in `FlexModel.corrected_distance_matrix`. The correction is applied once.
- **Topology, from the HP5r `scene.usda` and the cable paths.**
  - Lower path: spool → AnchorXL_top pinhole (frame, μ=0) → effector pinhole → WheelXL_top →
    WheelXL_bottom (both on the effector, `bearing:frictionTorque`) → pinhole → frame attachment.
    The strand wheel counts are [0, 2]. With N=2, that is 4 wheel-passes per axis, so 1.23 N saturated.
  - Top path: spool → I*_left_top (frame) → left_bottom (effector) → right_top (frame) →
    right_bottom (effector) → attach. The strand counts are [1, 2, 3, 4]. With N=4, that is 40 passes, so 12.3 N.
  - The simulator's cap is Δ = τ_b/r = 0.002/0.0065 = 0.3077 N, with no line layering (M666 Q0).
  - In `engine.rs`, `friction()` lets each wheel hold a tension difference of up to τ_b/r against the
    lower span. A wheel that has stopped sticks anywhere within ±that band. Wheel material μ=0.5,
    so the capstan limit does not bind.
- **Direction s** (`line_motion_directions`). s = −sign(Δ encoder length) of the last step longer than
  0.5 mm within a sweep leg, where a leg is consecutive points with the same `source_sensor_anchor`.
  Leg starts follow unrecorded repositioning, so s = 0 there. The top axis is held, so it is always 0.
  - In the bearing-only data, every sensor line and extra line is reeling in (+1) after the first point.

## Replay (harness validated first)

`replay_b1.py` uses the analyze_batch.py pipeline: fit_pose_least_squares, home offsets, seed at the
live final anchors, no VarPro. Δ=0 with oracle EA reproduces the recorded oracle refit:
rms 0.0373 mm, rms anchor error 3.085 mm and top Z −6.034 mm, against 0.0373, 3.09 and −6.03 recorded.

Results are in mm. Δ is in N per wheel. All rows use the leg-start rule s=0 (`replay_*_zero.json`).

| run | case | Δ | rms | worst | top Z |
|---|---|---|---|---|---|
| bearing-only | live EA, Δ=0 | 0 | 0.0374 | 6.043 | −6.043 |
| bearing-only | oracle EA, Δ=0 | 0 | 0.0373 | 6.034 | −6.034 |
| bearing-only | oracle EA, **Δ=0.3077 (truth)** | 0.3077 | 0.0509 | 5.053 | **−5.053** |
| bearing-only | oracle EA, Δ fitted | **0.000** | 0.0373 | 6.034 | −6.034 |
| bearing-only | live EA, Δ fitted | 0.000 | 0.0374 | 6.044 | −6.044 |
| clean-ea09 | oracle EA, Δ=0 | 0 | 0.0371 | 1.045 | −1.045 |
| clean-ea09 | oracle EA, Δ fitted | **0.000** | 0.0371 | 1.045 | −1.045 |
| clean-ea09 | live EA, Δ fitted | 0.000 | 0.0373 | 1.083 | −1.083 |
| full-subsweep | oracle EA, Δ=0 | 0 | 0.0795 | 1.836 | +1.836 |
| full-subsweep | oracle EA, Δ=0.3077 | 0.3077 | 0.0988 | 3.533 | +3.533 |
| full-subsweep | oracle EA, Δ fitted | 0.000 | 0.0795 | 1.836 | +1.836 |

- Acceptance (a) fails. Clean stays at Δ=0, as it should.
- On the full ablation, the true Δ doubles the top error, because the other effects interact with it.
- With leg starts given the next point's direction (`--leg-start leg`, `replay_*_leg.json`), the results do not change the verdict:
  - bearing-only, truth Δ: top Z −4.69 mm, rms 0.0397.
  - bearing-only, fitted Δ: 0, so top Z −6.03 mm.
  - clean, fitted Δ: 0.040, so top Z −0.85 mm.

## Why it does not work (evidence: `diagnostics.txt`, `diag_*.py`)

All of these use the true anchors and true EA, with two home offsets fitted.

1. **The bias is in the torque-mode line forces, not in EA or geometry.** I fitted free per-leg force offsets on the
   sensor and extra lines at the true anchors (28 values). These drop bearing-only rms from 0.0378 to 0.0146.
   Feeding those forces back into the full pose fit moves the top anchor from Z −6.03 to −0.05 mm (worst 0.34).
   A constant per line class (sensor −1.5 N, extra −2.4 N) only gets to −3.06 mm (`diag_oracle_forces.py`).
   The clean run with the same treatment: −1.05 → −0.05 mm.
2. **The realized wheel loss is not the saturated ±Δ·count.** Both lines reel in on every leg, but the
   per-leg force offsets after subtracting the clean run's offsets vary widely. Over sweeps 0–4, where both
   runs have the same roles:
   - Sensor line: mean −0.76 N, range −1.5 to +0.5 N, 1σ 0.6 N.
   - Constant 7.8 N extra line: mean −1.03 N, range −2.1 to +0.2 N, 1σ 0.7 N.
   - The prediction is −1.23 N for every leg.
   - In later sweeps the raw offsets on the extra line grow to −3.4 N.
   So the average size is about right, but the scatter between legs, which a single Δ cannot express, carries about half of
   the −6 mm.
3. **A single Δ is barely identifiable once the anchors are free.** At the true anchors, the rms falls from 0.0378
   to a minimum near Δ≈0.2 (0.0358). At truth Δ it is 0.0364. Freeing the anchors absorbs the effect
   (0.0373 at Δ=0), so the joint fit drives Δ to the bound at 0.
4. **The rule at leg starts matters as much as Δ.** The leg-start rule was only tested at the true anchors.
   - s=0: best rms 0.0358 at Δ=0.20.
   - Leg direction (non-causal): 0.0304 at Δ=0.57, which is 1.8× the physical cap.
   - Net direction of the repositioning: 0.0375 at Δ=0.04.
   So the recorded data cannot tell which state the wheels stopped in, and in particular not after repositioning and
   the compliance probes that follow the last point of each leg.

There is a plausible mechanism, but it is not verified. The simulator freezes each wheel at the tension difference it had when the
motion stopped. That includes the inertial term `I·α/r²`, which is nonzero while the motor decelerates into a
point, and it uses the lower span's tension from the last step. So the realized band depends on how each move
decelerated, not only on its direction. Testing this needs per-wheel tension time series from the simulator,
which these runs did not record.

## What would be needed next

1. Record per-point wheel tension differences (or rope tensions at the effector) in the simulator. This would test the
   band model directly, without going through the pose fit.
2. Alternatively, collect data that observes the loss: commanded-force reversals within a leg (a small
   back-and-forth before each point), which would put wheels into a known saturated state and make s observable.
3. Per-leg force nuisance parameters (14 legs × 2 lines) fix the bias when the anchors are known. This is not a
   viable estimator with free anchors unless something else constrains it.

## Files

- `replay_b1.py`: the replay harness. Run it from the repo root at commit `3764b561`; the joint Δ fit it calls was removed in `1a77e687`, superseded by matched pairs. It takes experiment directories holding sweeps.json, truth.json and sweeps.headless/manifest.json.
- `replay_{bearing-only,clean-ea09,full-subsweep}_{zero,leg}.json`: the results behind the table.
- `diag_truth.py`, `diag_legs.py`, `diag_start.py` and `diag_oracle_forces.py`, with their output in `diagnostics.txt`.
- Data: Drive `hp-sim5-artifacts/experiments/hp5r-ts-20261201-abl-{bearing-only,clean-ea09,full-subsweep}`, read only.
