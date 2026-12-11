# Matched pulley loads and held-force replay on HP5r

The native rig reproduced signed per-wheel transfer at matched loads in both directions. The archived worn HP5r sweeps show the same directional effect on moving lines, but position-held top ropes often have both signs of force drop on one route. In a refit of that worn run, supplying individual simulator strand loads to the existing span correction brought the top-Z error to +0.104 mm. The matching clean replay gave +0.553 mm.

## Controlled comparison

The native rig has three half-wrapped wheels, a 50.5 mm running radius, an axial rigidity of 100,000 N and a 1 ms step. The two outer wheels have high grip. The middle grip ratio is 1.08. Each approach starts from a uniform load and drives one end toward a 2 or 15 N proximal target. The far end stays fixed. The displacement follows from material conservation and the analytic force transfer at the sliding edge. Backoff brings the first wheel into the interior of its band at the prescribed load. No segment force is set in the solver.

| Bearing torque | Proximal target | Approach | Held drop at wheel 1 | Held drop at wheel 2 | Held drop at wheel 3 |
| --- | ---: | --- | ---: | ---: | ---: |
| 0 | both loads | either | 0 N | 0 N | 0 N |
| 0.01 N·m | 2 N | Take-up | +0.09901 N | +0.14081 N | +0.19802 N |
| 0.01 N·m | 2 N | Payout | −0.09874 N | −0.16792 N | −0.19778 N |
| 0.01 N·m | 15 N | Take-up | +0.09901 N | +0.19802 N | +0.19802 N |
| 0.01 N·m | 15 N | Payout | −0.09888 N | −0.19789 N | −0.19789 N |

Every segment agrees with the independent force and material calculation within 0.0005 N. The middle wheel is grip-limited at 2 N and bearing-limited at 15 N. During the backoff, the three farther spans retain their material within 10⁻¹⁰ m. Restoring the interior held state and applying a second small load change gives exactly the same strand loads and checkpoint state as uninterrupted stepping. Identical proximal force and a stationary endpoint therefore admit different downstream loads. The driven endpoint's absolute position can differ between branches because the rig keeps total material fixed. [Native test](../../../src/wasm/cable_solver/tests/sheave_friction.rs) · [Native output](evidence/native.txt)

## Archived force transfer

The two seed-1 runs each have 200 points across five sweeps. The worn scene sets 0.002 N·m on the wheels, uses a 6.5 mm running radius and disables layering. Runs came from a dirty research checkout. Their data hashes match the earlier [live evidence record](../program-2026-12-05-close-b1-sheave-force-transmission-and-worn-wheel-calibration-ga-746da770/session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/evidence/live-continued.json).

The replay first uses the production encoder reversal filter, which requires more than 0.5 mm of travel in each approach on torque-controlled lines. It then compares each bearing against the same bearing after reversal, with identical scene, clock, motor, path and segment identities. For the main comparison it requires the tension on the drum side of that specific bearing to match within 0.10 N. The score is the absolute error of half the signed difference across the two reads. This compares zero loss against the fully sliding prediction of 0.30769 N. The snapshots do not give wheel slip or local grip, so this is a comparison to the saturated bearing model with a stated match tolerance.

| Local load tolerance | Worn bearing pairs | Zero-loss error, mean | Saturated model error, mean |
| --- | ---: | ---: | ---: |
| 0.05 N | 80 | 0.2840 N | 0.0238 N |
| 0.10 N | 177 | 0.2840 N | 0.0238 N |
| 0.20 N | 286 | 0.2846 N | 0.0232 N |

The main filter retains 177 of 616 candidate bearing pairs on the lower torque-controlled routes. The saturated model's individual-read error reaches 0.145 N, so a good mean reversal score does not justify assigning full loss to each reading. All 656 clean bearing pairs within 0.10 N give zero drop, as do the ideal guides in both runs. The 77 worn encoder reversals supply 616 reads of top-rope paths whose drums were in position mode. Of those path reads, 585 contain at least one drop above +0.01 N and one below −0.01 N. The clean result is 0 of 656. A common direction at the top drum cannot represent those mixed drops. A path read is a counted observation. Paths on the same drum and both sides of each reversal share the machine state, so these counts do not represent independent runs. [Worn results](evidence/worn.json) · [Clean results](evidence/clean.json)

## Anchor refit

Both refits start from nominal anchors and use the same 18,000 N rigidity, home-offset prior, length inputs and material replay. They use the actual worn or clean bearing setting supplied from the scene. The command baseline uses the existing direction correction and static equilibrium. The instrumented fit reads full ordered routes, then uses the sum of distal-leg magnitudes for aligned free-span strain and the reeving-scaled proximal load for guy strain. This is the existing aligned-span approximation. It does not infer a world-space resultant from the sum. The two strains consume their own loads after the shared payout calculation. The archival spool trace lacks typed force streams, so both versions wind from the same command proxy. The point force sample is the last encoder read in its window. The encoder statistic can have a longer time support.

| Archived run | Top Z, command → recorded | Worst anchor, command → recorded | All-point RMS, command → recorded | Common retained RMS, command → recorded |
| --- | ---: | ---: | ---: | ---: |
| Worn | −1.743 → +0.104 mm | 1.743 → 0.423 mm | 0.0411 → 0.0089 mm | 0.0411 → 0.0089 mm |
| Clean | +0.610 → +0.553 mm | 0.610 → 0.553 mm | 0.0309 → 0.0033 mm | 0.0309 → 0.0033 mm |

For each point, square and sum the residuals of its measured ranges. Average those sums over the selected points and take the square root. This is the RMS of per-point residual norms, in mm. The common retained set contains points retained by both fits. All four fits converged and rejected zero points, so each comparison uses the same 200 points for both RMS scores. The result files record the optimizer status and termination message along with rejection counts and identities (zero-based dataset row and point index within the named sweep). [Worn results](evidence/worn.json) · [Clean results](evidence/clean.json)

Truth anchors enter scoring only. The refits isolate the effect of replacing the command and equilibrium span estimates together. The clean run also benefits, consistent with correcting force estimation error even with zero bearing drop. These are fixed-parameter, in-sample refits of archived simulation. The result meets the numeric 1.15 mm target in that diagnostic. Automatic held-state inference, a new held-out calibration and synchronized force sensing on hardware remain open. The whole-machine refit can test a deployable method once it has independent distal-leg inputs. [Replay](replay.py) · [Historical point correction](https://github.com/tobbelobb/hp-sim5/blob/ce2e08d4864a79bf6b5d55176ed489446d0a1c4d/autocal/pose_fit.py#L893) · [Station regression](../../../autocal/tests/test_contact_observation.py)

## Reproduction

The original study used source based on `36dd731c` with the changes in this report. The pinned replay uses `ce2e08d4` from PR #189, which contains that runner and its instrumented fitter. Native output used Cargo 1.99.1. The refits used Python 3.14.4 with one OpenBLAS thread. Restore both archived runs under `output/experiments/` and verify their SHA-256 digests against the result files. [Provenance](provenance.json) · [Runner registry](../../pinned_runners.json)

```bash
CARGO_BUILD_JOBS=2 cargo test --manifest-path src/wasm/cable_solver/Cargo.toml \
  --test sheave_friction -- --nocapture
mkdir -p output/b1-matched-contact-replay
for condition in worn clean; do
  torque=0
  if [ "$condition" = worn ]; then torque=0.002; fi
  run="$PWD/output/experiments/b1-cap-${condition}-seed1-20261205-continued"
  OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/run_pinned_runner.py dec10-b1-matched-contact -- \
    "$run/sweeps.json" "$run/truth.json" --ea 18000 --torque "$torque" \
    --output "$PWD/output/b1-matched-contact-replay/$condition.json"
done
```

In the pinned rerun, both input hashes and the force-transfer results matched the archived evidence exactly. Anchor and residual scores agreed within 0.00018 mm.
