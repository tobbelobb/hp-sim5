# Hangprinter simulator UI and rendering review

Source revision: 3bfd9fefc2f54234528ec7b5be1f51a45a43a6da.

The requested review is [ui-review-1/review.md](../ui-review-1/review.md), containing ranked correctness findings, screenshot observations, performance risks, reproduction measurements, input revision and diff hash.

The review found responsive toolbar overflow, conditional opaque-floor occlusion, and a PMREM render-target disposal leak. It recommends improving printed-material rendering, cable coverage, and camera framing without adding hardware or scenery. All 17 hp-sim-3d JavaScript test suites passed (102 tests); browser checks used a temporary static harness with simulator bootstrap disabled. No long simulations were run and no simulator source was changed by the reviewer.

The supplied diff was frozen under `/tmp` after concurrent source edits were detected. The review distinguishes the supplied version from the subsequent gear-hover fix. Suggested next steps are fixes and short rendering checks, not completed implementations; no FPS improvement is claimed.

Review evidence: [supplied diff](../ui-review-1/ui.diff), [mobile screenshot](../ui-review-1/v05-mobile-settings.png), and [review record](../ui-review-1/review.md). The input source revision is the frozen base recorded in the review.
