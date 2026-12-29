# Why did the reduced-pulley HP5 stop in midair?

The [sweep density study](../session-2026-12-29-stress-sweep-density/report.md) found four accepted calibrations on one simulated HP5 with hysteresis and stick-slip. All four failed G28. Changing the firmware's **descent force calculation** restored bed contact and let all four finish the first print. All four still failed the absolute path tolerance.

## Isolating the failure

The ten-point checkpoint stopped 17.06 mm above the bed with no contact. The firmware estimated 18.26 mm, above its 10.18 mm threshold for an obstruction. The last two vertical speeds were below 1 mm/s even as the nozzle moved sideways at 109 and 41 mm/s. The firmware was right to reject that stop. Waiting five quiet samples instead of two, or requiring all three velocity components to settle, still left the nozzle in midair.

Changing one thing at a time in Colab gave these results at the same checkpoint. Heights are simulator measurements at the end of G28. The diagnostic runs used a short job ending after G28.

| Original controller | Physical height (mm) | Bed contact |
| --- | ---: | --- |
| Saved calibration | 17.06 | No |
| Exact anchors | 15.45 | No |
| Disable motor dry friction | 12.93 | No |
| Disable line hysteresis | 17.05 | No |
| Disable pulley bearing friction | 0.00 | Yes |

At the stop, the upper winch delivered its commanded 0.075 N·m. With a 30 mm spool and fourfold reeving that corresponds to 10 N under ideal transmission. The sum of the distal strand tensions was about 20.7 N. This is a scalar sum, before resolving directions. Pulley drag opposed payout even with perfect servo tracking.

## What changed in firmware

During travel the [shared homing controller](../../../hp_kinematics/include/hangprinter_homing.h) estimates drag from motion and corrects each winch command using the planned payout speed. At the end of the approach that speed goes to zero. The landing controller still wants to descend at 50 mm/s. On this machine the top winch hit its minimum while the approach was still pushing sideways.

Applying drag to each line after allocating forces recovered three of four starts. The twelve-point case still stalled. Instead, project the estimated drag onto the vertical axis before allocating forces. The estimate in newtons is the learned drag coefficient times 0.05 m/s times the sum over lines of reflected rotor mass times squared vertical direction cosine. One projection converts vertical speed to line speed and the other converts line force back to vertical force.

The controller compares that estimate once at the transition with the existing margin between minimum force and the 60% in-flight floor. When the loss exceeds the margin, it clears the accumulated approach push, drops the completed trajectory's acceleration and ramps the extra downward effort with the descent. The extra effort is capped at one minimum force. Allocation can use the lower lines when the upper line reaches its floor. The force ceiling, contact and obstruction tests, timeout and calibration limits stay unchanged.

An earlier version applied the correction on every landing. It raised peak bed force on ordinary reduced-pulley HP5 from 17.25 to 65.31 N despite a passing print. We discarded it. Checking only the strongest line also missed the combined loss in one initial-settings control. The final implementation uses all lines. The [portable regression](../../../hp_kinematics/tests/portable.c) exercises both sides of the threshold, checks the force bounds and requires a stationary obstruction 18 mm above the bed to fail.

## First prints on Colab

Each row reuses the saved override, machine state and 150 mm print job, with a bed survey and perfect tracking. The four rows are different calibration histories of one fixture. They cannot establish a fleet success rate.

| Points per direction | Original stop Z (mm) | New stop Z (mm) | Peak contact (N) | XY offset at home (mm) | Path p95 (mm) | Path p95 relative to home (mm) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 10 | 17.06 | 0.00 | 19.75 | 1.240 | 1.220 | 0.129 |
| 12 | 17.53 | 0.00 | 19.92 | 1.625 | 1.612 | 0.133 |
| 14 | 16.21 | 0.00 | 20.19 | 1.234 | 1.238 | 0.127 |
| 16 | 16.73 | 0.00 | 19.35 | 1.406 | 1.373 | 0.136 |

The only failed check was path p95 above 1 mm. The first-layer p95 stayed under 0.027 mm and maximum dimension error under 0.060 mm. The final column is a diagnostic calculated offline by subtracting the physical XY position at home from every sample and deposit. The benchmark scored the original coordinates. No simulator measurement entered the controller or Autocal.

Six previously passing control jobs still passed. Their entire trace files matched the original SHA-256 digests, including contact forces, trajectories and deposits. These were ordinary HP3, HP4, HP5 and reduced-pulley HP5, plus the ten- and twelve-point HP3 stress calibrations.

We also reran both stress calibrations from scratch on Colab with ten settled points per direction and the same firmware for calibration and printing. HP3 saved a validated fit on attempt five (0.760 mm estimated uncertainty) and passed its print. HP5r saved on attempt seven (0.977 mm) and failed only path p95 at 1.220 mm. Both new print traces matched the corresponding checkpoint replays byte for byte. The offline audit checked the applied settings, firmware readback, physical contact and print scores. The sampling default and eight-attempt budget are unchanged.

## What remains

At ten points the nozzle ended homing at Y = −1.207 mm. Exact anchors left Y = −1.209 mm. Restoring the reference rope stiffness and spool contraction as well left Y = −1.060 mm and raised peak contact to 34.64 N. With the saved calibration and bearing friction disabled, Y = −0.188 mm. These controls use simulator information for diagnosis only. Contact forces in these simulations do not establish safe hardware limits.

The next experiment should compare opposite approach directions and the encoder origin estimates before and after releasing tension. Test any correction against absolute placement on independent machines.

With the saved override deliberately disabled, the original firmware reported success without bed contact at all four starts. The new firmware reached the bed at three. **The twelve-point start still reported home 44.53 mm above the bed** with a byte-identical trace. The instrumented controller estimated Z = 22.02 mm, within its unusually wide 36.17 mm allowance. Its learned drag coefficient was 67.7 per second, compared with 157.1 on the calibrated ten-point start. This is a separate risk when geometry is inaccurate. A firmware success message alone cannot establish contact.

These are simulations with the RRF host build. The same shared header is exported to Klipper. Neither hardware nor live Klipper homing was tested. See the [measurements](summary-metrics.json), [builds and commands](provenance.json) and [raw evidence receipt](raw-evidence.json).
