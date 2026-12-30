# What happens when the lower winches have more drag?

The [first HP5 investigation](../session-2026-12-29-hp5-homing/report.md) found that payout drag could stop the nozzle above the bed. The correction at `bc137d6` also introduced a failure mode. If the approach mainly works against the lower winches, the shared drag estimate can greatly overstate the force needed to pay out the top line. The accumulated descent command takes time to unwind. During that interval the controller kept adding force even at several times the intended 50 mm/s.

## Measure contact directly

We reconstructed the review scenario with the moving rigid-line model in the homing tests. These are independent examples. The review did not supply the exact coefficients. Each winch opposes line motion with its reflected mass times line speed in m/s times the indicated coefficient. The four lower winches share one coefficient. The controller reads the encoders every 20 ms. The model records the first downward speed at the bed after lift, before arresting motion, at 1 ms resolution.

| Lower / upper drag (1/s) | Before PR (mm/s) | Reviewed (mm/s) | Revised (mm/s) |
| --- | ---: | ---: | ---: |
| 180 / 10 | 69.2 | 205.2 | 65.4 |
| 120 / 0 | 49.5 | 239.7 | 42.7 |
| 80 / 200 | 37.1 | 42.5 | 41.3 |

The moving regression requires successful homing, touch and measured impact between 0 and 75 mm/s in these three cases. Both lower-heavy cases failed with the reviewed header.

## Separate approach and descent

The force margin is the difference between minimum line tension and the existing in-flight floor. On this fixture it is 4 N. On entry to landing, fade the accumulated approach push and final trajectory acceleration according to the magnitude of the push. Retain all of it up to half the margin and none from the full margin onward. Subsequent position feedback remains active.

Independently, ramp vertical assistance over the same range of **projected drag**. Require accumulated descent effort above the margin. On every tick, limit the extra force using encoder-derived vertical velocity. The cap falls linearly from 8 N at rest to 4 N at 50 mm/s and zero at 100 mm/s on this fixture, even at full accumulated effort. This limits one source of force. It cannot guarantee impact speed.

With the same −12 N approach push and maximum descent effort, changing estimated drag from 87.8 to 87.9 per second changed the downward command from 14.4375 to 14.4424 N. The Y command stayed at zero. The portable tests check individual line forces across the former threshold, partial compensation, overspeed and obstruction detection.

## Check for new regressions on Colab

Each grid crossed 14 lower and 14 upper coefficients. The second used different, interleaved values after choosing the controller. All three builds reported success in every run. The table counts first contacts above twice target and measures the largest paired increase over the pre-PR controller. These grids explore sensitivity on one synthetic geometry. Counts do not estimate the frequency on real machines.

| Grid | Above 100 mm/s before PR | Reviewed | Revised | Largest increase reviewed | Largest increase revised |
| --- | ---: | ---: | ---: | ---: | ---: |
| Development | 30 | 39 | 31 | +190.2 mm/s | +12.9 mm/s |
| Held out | 27 | 32 | 27 | +208.9 mm/s | +12.8 mm/s |

One new crossing remains at 120 / 40, from 91.8 to 104.7 mm/s. The second grid added no crossing at 100 mm/s, though one case crossed 150 mm/s. Of the 58 revised impacts above 100 mm/s, 28 happened **before** landing control began. The worst was 734.2 mm/s at 250 / 0 on all three builds. Investigate approach speed and phase entry separately before treating this as hardware evidence.

## Replay the original perfect-tracking checkpoints

We replayed ten print jobs and ten diagnostic homing runs on Colab. We verified input hashes, configuration readback and matching G-code, then independently rescored the downloaded traces. Calibration was held fixed. No simulator truth entered the controller. These four rows are histories of one reduced-pulley HP5 stress machine. Here speed is an estimate from the last two 2 ms positions before positive bed load. The rigid-line test above measures speed directly.

| Points per direction | Speed reviewed → revised (mm/s) | Peak contact reviewed → revised (N) | Revised path p95 (mm) |
| --- | ---: | ---: | ---: |
| 10 | 43.5 → 68.9 | 19.75 → 20.75 | 1.205 |
| 12 | 45.2 → 70.5 | 19.92 → 27.11 | 1.585 |
| 14 | 69.0 → 52.6 | 20.19 → 20.43 | 1.212 |
| 16 | 47.8 → 73.6 | 19.35 → 20.87 | 1.359 |

All four reached the bed and completed the print. Three approached contact faster and the largest force increase was 7.19 N. Each still failed only the 1 mm path limit. Subtracting the measured XY offset at home for diagnosis gave 0.136–0.178 mm p95. The benchmark uses absolute coordinates. The other six jobs passed with byte-identical traces, including ordinary HP5r. One of those unchanged HP3 stress runs already approached at about 123 mm/s.

The exact-anchor and exact-configuration controls reached the bed. With saved settings disabled, the 12-point history still reported home without contact at Z = 44.54 mm. A stronger cutoff that removed all assistance by 60 mm/s (trial `r`) also left the uncalibrated 16-point history 6.44 mm high. A more generous cap (trial `cap`) gave a 49.72 N peak on calibrated HP5r14. Trial `a` raised ordinary HP5r from 17.25 to 26.09 N. We discarded those variants.

[Metrics](summary-metrics.json) include the per-trace comparisons. [Reproduction steps](provenance.json) use the [archived inputs, traces, grid programs and diagnostic builds](raw-evidence.json). Live hardware and Klipper motion remain unverified.
