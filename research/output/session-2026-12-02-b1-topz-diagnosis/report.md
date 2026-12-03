# Why HP5r bearing friction biases top-anchor Z after a matched-pair fit

2026-12-02 | HP5r simulation | A2 / B1

**The dominant error is the conversion from encoder angle to exposed cable material.** Autocal approximates drum winding history from sparse measurements, particularly on held axes. On the full worn dataset at true Δ and EA, substituting the measured material change moves top Z from **−4.73 mm to +1.40 mm**. Substituting only real bearing transmission gives **−4.77 mm**. Compensating the measured orientation as well as the material change brings the original point-fit pipeline within the 1.15 mm target at **+0.57 mm**. The bearing state and the simulator's one-substep force errors mainly affect residual scatter.

## Evidence and comparisons

The main comparison uses the preserved `b1mp-acc-bearing` and `b1mp-acc-clean` runs. Both use seed 1, the same perturbed anchors, EA = 18,000 N and the same HP5r scene. The worn scene adds 0.002 N·m at each wheel. Layer buildup was disabled, the drum radius was 30 mm, and the wheel radius was 6.5 mm. Strained storage and radial flattening remained active at `M666 V1 K0.015`. Both runs used the original native solver, one 2 ms substep and 20 solver iterations. The live fits reported top Z of −4.574 mm worn and −0.744 mm clean. The worn fit estimated Δ = 0.3147 N per wheel against an input of 0.30769 N. [Matched-pair run report](../session-2026-12-02-b1-matched-pairs/REPORT.md).

I replayed the recorded command arrivals and settings at their original physics steps through the production headless world. The native add-on matched the archived binary hash `d2af12b5e223df37f4d47fb9ba7e8533ca210ac6e44f1b60efe9c1c584472f83`. This preserves bootstrap, repositioning, load changes, drive motion and revisit history. At the start, midpoint and end of each encoder sample window I recorded the effector orientation and position, each spool angle and target torque, and the native constraint force, deformed length and rest length for each joint. I used the midpoint for the main refits and checked timing against the encoder trace. A second controlled experiment used the current engine at four substeps and moved the drive axis 15 mm in either direction before returning to the same three position-axis encoder targets and sampling after a 6 s dwell.

The earlier `hp5r-ts-20261201-abl-bearing-only` and `hp5r-ts-20261201-abl-clean-ea09` datasets are in the configured Drive store. Their offline oracle-EA top Z errors were −6.03 and −1.05 mm respectively. Those runs predate the matched-pair collector and use another native source revision. Per-leg force offsets inferred at the true anchors absorbed much of their error. Those offsets can also absorb a geometric range error produced elsewhere in the length pipeline. [Earlier offline replay](../session-2026-12-02-b1-sheave-friction/REPORT.md).

## How the range error was assigned

For each axis at each point, I averaged the lengths of its ropes and divided by mechanical advantage. Free-route geometric length `G` includes the straight segments and the passive wraps. Material length `R` uses each joint's rest length and the material in those wraps. Both exclude the material on the motor drum. In the calibration frame, the encoder conversion predicts the point-to-anchor distance as home distance plus nominal encoder travel, storage correction and free-route extension. The measured simulator quantities give these separate replacements.

- **Winding.** Replace nominal encoder travel plus Flex's K/V correction with the change in exposed material, `R − R₀`. I also recomputed the existing Flex spool model with the real spool-side tensions to distinguish force input from the winding history approximation.
- **Forces.** Replace the model's nominal torque-axis observations first with the measured spool-side loads and then with the measured sum of crossing-strand tensions. Recompute the same point-force equilibrium at each step. The difference between the resulting equilibrium tensions and the observed crossing-strand tensions tests the point-force approximation separately.
- **Extension.** For a given total crossing-strand force, compare the sum of `Tₖ Lₖ / EA` with that obtained by distributing force equally over the same lengths. Evaluate the guy at the spool-side load. Account separately for the short reeving segments, any difference between the reconstructed strain and the reported force law at a physics step, and the small linearization in splitting the Flex correction.
- **Rotation.** Recalculate the route with the reconstructed wheel tangencies and the effector held at the observed translation. Replace the observed orientation with the home orientation. Separate this length change from the remaining parallel-route approximation.

The range corrections close against the true anchors and simulated translations before elimination of the per-point pose. Each refit uses the existing robust point-fit objective, the existing missing-range mask, the two home offsets and the original offset priors. An oracle changes only the named range term at every point. The individual changes in top Z share a common baseline and are sensitive to robust weights, so their sum is approximate. The all-term fit is a closure check with full simulator information.

## Attribution on the full matched-pair dataset

The exact autocal residual at the true anchors, after fitting the two home offsets and eliminating each point's position, is 0.0658 mm RMS per point. Freeing the anchors lowers it to 0.0495 mm and biases top Z by −4.732 mm. The top Z column below is the error after each independent refit, in the calibration convention frame. Range RMS is over observed axis ranges before eliminating the position. A positive change moves the estimate upward.

| Replacement | Range RMS (mm) | Top Z (mm) | Change from baseline (mm) | Fit RMS per point (mm) |
| --- | ---: | ---: | ---: | ---: |
| Existing model at true Δ and EA | — | −4.732 | — | 0.04950 |
| Winding estimator fed true current spool loads | 0.00949 | −4.928 | −0.195 | 0.04645 |
| Remaining winding-history discrepancy | 0.05615 | +1.584 | +6.316 | 0.05266 |
| Full exposed material change | 0.05421 | +1.400 | +6.133 | 0.04699 |
| Spool loads actually realized by torque motors | 0.01365 | −4.937 | −0.205 | 0.03905 |
| Bearing transmission on torque axes | 0.01593 | −4.774 | −0.041 | 0.03952 |
| Exact crossing-span forces after the same point-force equilibrium | 0.00047 | −4.718 | +0.015 | 0.04950 |
| Length weighting of unequal crossing-strand tensions | 0.0000054 | −4.733 | −0.0003 | 0.04950 |
| Guy stretch | 0.00282 | −4.766 | −0.034 | 0.04619 |
| Short routes and mean crossing-span geometry | 0.00898 | −4.771 | −0.039 | 0.04931 |
| Remaining strain versus reported force-law discrepancy | 0.02260 | −5.050 | −0.318 | 0.04892 |
| Effector orientation | 0.01274 | −5.513 | −0.781 | 0.04961 |
| Fixed-orientation route geometry | 0.00048 | −4.746 | −0.013 | 0.04950 |
| Encoder sample midpoint versus recorded sample mean | 0.00081 | −4.725 | +0.008 | 0.04953 |
| Exposed material and orientation | — | +0.574 | +5.306 | 0.04637 |
| Exposed material and all elasticity terms | — | +0.815 | +5.547 | 0.00237 |
| All terms | — | +0.003 | +4.735 | 0.00009 |

The committed torque commands agree with the recorded force tags after multiplication by `U/r_drum`. Using actual spool load and actual bearing transmission together cuts the fitted RMS to 0.0256 mm but leaves top Z at −4.92 mm. An axis-level sum of strand forces is enough for the translational equilibrium here. The exact vector geometry changes the fit by 0.015 mm once the torque-axis inputs agree. The baseline nonlinear residual uses the same force solve as the nominal VarPro model. VarPro's stiffness and force nuisance columns cannot repair a bias already present in the encoder-to-material conversion at true EA. The baseline refit holds EA fixed to isolate that question. [Pose fit](../../../autocal/pose_fit.py#L369), [Flex](../../../autocal/flex.py#L388), [VarPro](../../../autocal/stretch_varpro.py#L135).

An individual crossing strand's extension differed from the equal-share prediction by −0.125 to +0.138 mm. For an axis, those terms nearly cancel because the spans all cross almost the same anchor-effector distance. Holding total crossing force fixed gives only 0.0000054 mm RMS from differential length weighting. The change in **how much material is on the drum** is much larger. This is separate from changing the strain partition among the free spans at fixed total material.

The held forward points tell the same story. With Δ = 0 they fit at 0.0338 mm RMS with a top-Z error of −5.85 mm. Replacing winding gives +0.27 mm at 0.0326 mm RMS. A low consistency residual therefore coexists with several millimetres of anchor bias.

## Why the fifth sweep matters

Sweeps 3 and 5 both hold C and I and exchange the B/D drive and sensor roles. The setpoints differ. C is about −416.4 mm from encoder zero in sweep 3 and −676.7 mm in sweep 5. Sweep 4 also holds C and I, with C only −52.1 mm from zero and a different top length. The fifth sweep therefore tests the model at a new combination of position and previously wound material.

| Sweep | Mean observed C storage correction, forward / revisit (mm) | Mean modeled C correction, forward / revisit (mm) |
| --- | ---: | ---: |
| 3 | +0.163 / +0.162 | +0.136 / +0.168 |
| 4 | +0.118 / +0.117 | +0.013 / +0.017 |
| 5 | +0.225 / +0.224 | +0.314 / +0.379 |

The correction is the exposed rest-length change minus the nominal encoder range. C barely turns within each of those sweeps. On sweep 5, the model increases this correction by 0.066 mm between the two approach sides, when the observed correction changes by −0.001 mm. Substituting true C spool-side force into the existing K/V estimator gives +0.313 and +0.395 mm. The higher true revisit force cannot change material already on the held spool. The estimator has no winding history for the held axes. It treats the whole net take-up from encoder zero as if it had wound at the measurement's force.

Adding sweep 5 moves the true-EA, true-Δ fit from −1.80 to −4.67 mm. Replacing winding in every retained sweep moves those fits to +0.58 and +1.23 mm. Replacing winding only in sweep 5 moves the five-sweep fit to −2.70 mm, while replacing its bearing loss alone moves the fit to −5.18 mm. The changed history and the leverage of the new setpoints both matter. The matched-pair Δ estimate principally measures approach-to-approach differences. It leaves winding errors shared by the two approaches in the data.

## Bearing states and simulator behavior

The wheels do hold different force states at identical position-axis setpoints. On the current solver with four substeps, controlled approaches from opposite sides can change a wheel drop by 0.616 N and the top-axis spool-to-effector force difference by up to 8.89 N after a 6 s dwell. The maximum measured drop in this test stays within 1% of the 0.30769 N static bound. The force differences survive the lower time step and make the last encoder direction a poor proxy for static transmission, especially on held axes. The captures record the actual tension difference at every wheel. I infer its static branch from that difference and the motion across the sample window. The internal stick/slip enum was unavailable in the archived interface. The two sides also settle at different translations because the torque-controlled axes are free to move.

The archived one-substep solver shows a numerical problem as well. Across 7,680 midpoint wheel measurements, 17.3% exceed the nominal static band by more than 5%. In the last sweep the median apparent top-axis loss is 13.24 N, above the 12.31 N sum of the static bands for all four top ropes. The simulator includes wheel inertial reactions, so an individual transient excess over the static cap is possible. The frequency and persistence at settled sampling windows, and the step-size comparison, show that the archived outputs cannot be treated as ideal quasistatic friction. With the current solver in the controlled approach test, 1.8% of one-substep wheel readings exceed the band by 5%, compared with zero at four substeps. The present `friction()` and `transport()` also use reported rather than strain-derived tensions for the worn-wheel band, a difference from the archived native revision. [Implementation map](../../../PHYSICS_implementation_map.md#bearings-and-line-guides).

The four-substep clean-to-worn comparison used 16 held observations with the three position-axis ranges matched within 0.0015 mm. The worn effector translated by 0.186 mm median and 0.369 mm maximum. The orientation difference was 0.0021° median and 0.0040° maximum, moving any individual effector attachment by at most 0.025 mm at fixed translation. In the archived worn run, the absolute tilt relative to home reached 0.0348°, compared with 0.0155° in the archived clean run at its own setpoints. The length refit below measures the effect of this rotation directly.

## Low-cost diagnostic on the existing data

Turning off the modeled storage terms in an offline fit is a quick cross-check. The recorded data still contain physical K/V. Each result uses the dataset's true EA. The matched-pair worn run uses true Δ, and non-pair datasets use the ordinary Δ = 0 branch.

| Dataset | Existing model top Z (mm) | Ignore V only (mm) | Ignore K and V (mm) |
| --- | ---: | ---: | ---: |
| Matched pairs, worn | −4.73 | −0.65 | +0.62 |
| Matched pairs, clean | −0.29 | +0.72 | +1.03 |
| Baseline, worn | −3.61 | −0.75 | +0.11 |
| Baseline, clean | −0.33 | +0.68 | +0.99 |
| Earlier bearing-only ablation | −6.03 | −1.92 | −0.67 |
| Earlier clean EA09 ablation | −1.04 | +0.89 | +1.47 |

This isolates the sensitivity to the storage approximation. Skipping V alone meets the Z limit for the four matched-pair-era datasets. Neither skip generalizes across the two earlier ablations. The replacement with measured material tests the physical correction.

## Minimal change supported by the replay

Give autocal an exposed, unstretched material range for each axis and sample. The upstream conversion should maintain the drum's accumulated K/V history across position moves, torque moves, reversals and held periods. The state should preserve the force when material was wound. Newly wound material uses spool-side tension, while payout consumes previously wound material. The existing per-leg workaround for drive and sensor spools leaves the other axes using instantaneous tension and has only a partial motion history. A first implementation can use a controlled winding reference and log encoder motion and spool-side tension for all axes during calibration, or measure material travel independently. Both would need a hardware validation or a fresh headless collection.

The minimal validated fit variant uses the material range for the forward points and saves the revisits for estimating Δ. I replaced the nominal encoder ranges with measured material, skipped the redundant K/V conversion and retained true EA and Δ. On all six worn sweeps this moved top Z from −5.20 to **+0.41 mm**, with worst anchor error 0.87 mm. If the geometry fit retains both sides of each pair, measured material alone gives +1.40 mm. Combining it with the small orientation correction gives **+0.57 mm worn and +0.42 mm clean**. The all-elasticity oracle also meets the target with both sides, at +0.81 mm, but uses substantially more simulator information.

This is primarily a calibration input change. The geometry fit can consume material ranges with the existing Flex free-span model. Flex or firmware would need equivalent winding-state tracking if it is also expected to predict material during moves. Exporting a direction-dependent bearing coefficient to firmware alone leaves the demonstrated bias channel in place. The experiment establishes the effect of knowing material travel. It leaves the accuracy of estimating that travel from hardware spool-side load and encoder history open.

The replay also rules out a loss of rope material in `transport()` as the direct explanation. Summing all joint rest lengths and stored material in each rope gives a maximum drift below 0.0004 µm from initialization across both archived runs. Replacing the entire realized bearing transmission, including the numerical force error, changes the full-fit top Z by −0.04 mm. This comparison holds the realized motion and winding history fixed. It leaves open how much a new collector run would change its motion, sweep selection and winding history under the current four-substep solver. Both experiments used the simulator.

## Reproduction

The local run `b1-topz-diagnosis-20261202` in `output/experiments/` preserves the replay scripts, midpoint and window-boundary captures, per-point range terms, both archived scene inputs and native-solver metadata. The archive includes the matching native binary and compressed event traces. The old worktree's `b1mp-base-clean` and `b1mp-base-bearing` served as additional offline controls. The original clean and worn matched-pair sweeps have SHA-256 `26eab0158c4e1e29ba5a16cc9be4404bbbbddfcc74290b71618566a84285b74c` and `bb5012cfcf7a0c543e34673e993c6a9248d2cd98df6c180ad45bd94545026e75`. The Drive ablation runs are listed under `gdrive://hp-sim5-artifacts/experiments/` and were reused from the local cache.

- Inspect `experiment_manifest.json` in the local run for file checksums and `analysis/worn-all.txt` for the individual refits.
- The archived clean and worn replays reproduced 16,984 and 17,672 nonempty encoder responses exactly up to the last sample window, respectively. Their observation windows contain 200 clean and 240 worn points.
- With a gzip capture unpacked to a temporary file, run the analysis from the repository root with `PYTHONPATH="$PWD" OPENBLAS_NUM_THREADS=1 .venv/bin/python "$RUN/scripts/analyze.py" "$RUN/inputs/worn" "$CAPTURE"`. The scripts use the collected geometry metadata from `scripts/scene.json`.
