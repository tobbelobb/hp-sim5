# Repeated position holds during calibration

Does a second `M569.4 T0` keep the previous target or reset it to the encoder? The pinned [RRF implementation](../../../RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp#L2278) reads the encoder and sends its position on **every** call. Autocal can issue this command on a fixed line while changing the force on another line.

The [previous experiment](../session-2026-12-28-perfect-tracking-calibration/followup.md) reconstructed this reading only when leaving torque mode. A repeated hold after an injected 0.010 rad displacement missed that displacement, equivalent to 0.30 mm of drum travel at a 30 mm radius. The [live playback test](../../../tests/js/rrf/rrfLiveMotion.test.js) now checks the new target and four subsequent steps. Direct CAN commands retain their explicit targets.

## Results on the original planner

We removed the experimental change to sweep ranking before replaying all seven fixtures on Colab. Both tracking modes accepted the same five machines. All five perfect-tracking prints passed the existing checks. Independently rescoring the downloaded traces covered 84,535 extrusion events. The finite-servo runs ended at calibration.

| Fixture | Finite uncertainty (mm) | Perfect uncertainty (mm) | Perfect print path p95 (mm) |
| --- | ---: | ---: | ---: |
| HP3 | 0.9281 | 0.6188 | 0.420 |
| HP4 | 0.8013 | 0.7777 | 0.266 |
| HP5 | 0.5550 | 0.5499 | 0.084 |
| Reduced-pulley HP5 | 0.5381 | 0.5839 | 0.197 |
| HP3 stress | 1.0490 | 1.0397 | Rejected |
| Reduced-pulley HP5 stress | 1.6350 | 1.5905 | Rejected |
| Slideprinter | 0.6488 | 0.6765 | 0.060 |

Uncertainty is the largest estimated standard deviation of an anchor coordinate. Both stress rigs exhausted eight attempts. Each produced five fits, with estimated uncertainty decreasing at every fit. Only the 1 mm uncertainty check still failed at the end. No rejected fit was applied.

For HP3 stress, the largest coordinate error against the simulated layout in the common anchor frame was 0.612 mm with a finite servo and 1.945 mm with perfect tracking. For reduced-pulley HP5 stress it was 0.844 mm and 1.405 mm respectively. Accepting a fit just because its uncertainty narrowly misses the limit would have been risky for HP3. The validation decision depends on measurement evidence. It has no access to the true layout.

With perfect tracking, the standard Hangprinters reproduced the earlier encoder samples and sample times. Slideprinter changed at 13 of 56 points and still passed. Perfect motor tracking does not guarantee identical calibration histories. These results concern simulation only.

All 8 original and 32 later HP4 draws validated again with perfect tracking. For all 40, raw encoder readings, sample times and applied M669 anchor settings matched the prior runs. The full print checkpoints differed. These were calibration replays of the same scenes and seeds. We did not draw new machines or reprint those two cohorts.

## Separate sweep-ranking experiment

The candidate ranks each sweep using its middle half after a coupling probe fails. We ran the candidate on all six cases that recorded such a failure among the 54 calibrations above. In each of the six, the recorded samples changed but the verdict stayed the same. The reduced-pulley HP5 stress case never recorded a failed coupling probe under either servo model, so this rule cannot address that rejection.

| Fixture | Tracking | Original (mm) | Middle half (mm) |
| --- | --- | ---: | ---: |
| HP3 | Finite | 0.9281 | 0.7706 |
| HP3 stress | Finite | 1.0490 | 1.1000 |
| HP3 stress | Perfect | 1.0397 | 1.1578 |
| HP4 original draw 1 | Perfect | 0.8710 | 0.7106 |
| HP4 original draw 3 | Perfect | 0.8286 | 0.7596 |
| HP4 later draw 26 | Perfect | 0.7005 | 0.7034 |

The earlier finite-servo pass on HP3 stress at 0.9991 mm used the transition-only encoder logic. With the corrected holds, the heuristic increased uncertainty on that fixture under both tracking models. Standard HP3 already passed. This comparison gives no reason to adopt the heuristic to recover the stress fixtures. A useful next test would compare measured and predicted coupled travel per sweep before changing how candidate paths are ranked.

## Reproduction

Use revision `e0f75c54`, pinned RRF `7211c760`, the native solver, a 2 ms tick and one effective physics substep. The [case records](summary-metrics.json) include the previous HP4 draws and [provenance](provenance.json) identifies the source and artifact hashes. The earlier order and friction controls were not repeated.

For the finite-servo fixtures, use the corresponding heavy tests in [the benchmark suite](../../../autocal/tests/test_autocal_benchmark.py). Their success assertions require calibration to be accepted, so the two stress rejections fail those assertions. For the perfect-tracking fixtures, use [the first-print benchmark](../../../autocal/FIRST_PRINT.md) with its standard 150 mm job. Restore the [saved evidence](../../README.md#keep-the-evidence) for the batch driver, original case inputs and compressed results. Each archive contains one cohort with its manifests and sweep data. The audit compares raw angles, sample times and final anchor settings against the corresponding earlier case or the original planner. The separate planner experiment uses the same source with only the sweep-ranking change restored.

Independent measurements of usable travel on real winches would help establish whether the same coupling failures occur on hardware.
