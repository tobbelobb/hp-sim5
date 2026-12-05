# B1 implementation and validation · issue #159

## Current evidence

The fixed-state contract takes ordered signed contact drops and current traction ratios. The simulator owns dynamic contact state. The development transforms and read-only firmware payout queries accept an external state for equally loaded aligned ropes. The directed top-Z target is 1.15 mm on both clean and worn HP5r.

The native sensor-D trial at two poses separated by 153 mm found that preload and continuation transmit different force increments. The historical hysteresis-only and combined controls worsened with continuation-only fitting. Preserve the baseline estimator and compare the opt-in candidate. [Probe evidence](session-2026-12-05-determine-and-validate-corrected-engine-compliance-and-anchor-bi-384f9205/report.md) · [Baseline implementation audit](session-2026-12-05-trace-firmware-and-standalone-transforms-determine-physically-sa-da271d74/report.md)

## Outstanding decisions

Check clean/worn whole-machine fits against independent anchor truth. Separate probe EA from the anchor residual at true EA and drop. The held top rope shows mixed contact signs and unequal parallel-rope tensions. Identification of their history, physical validation and maintainer acceptance remain open.

## Whole-machine comparison and review

The continued-loading worn seed now reaches −2.334 mm top Z and the clean seed +0.486 mm. At true EA/drop the worn top error is −1.382 mm, with +0.465 mm under all-strand oracle substitution. See the [refit and provenance](session-2026-12-05-determine-an-observable-correction-for-the-held-span-and-anchor-fbf8e7fa/report.md). Review restored historical per-level force clipping to the default path. A separate clean seed-1 parent/head comparison selects the settled estimator, with common packaged native and RRF binaries and source-verified calibration code at c433ef56 and 9252c6bf.
