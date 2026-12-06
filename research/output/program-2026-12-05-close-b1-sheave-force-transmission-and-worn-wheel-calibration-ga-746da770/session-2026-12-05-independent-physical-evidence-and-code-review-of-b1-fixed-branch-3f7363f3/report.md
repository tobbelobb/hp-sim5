# Independent review observations

Manager record of the reviewer's findings on 2026-12-05. The reviewer independently summed the raw sensor-D rows and obtained 1.101 and 1.147 N for the first commanded 3.404 N step and 2.794–3.068 N for subsequent steps. Only the two controlled poses and this sensor were checked. [Sensor-D trial results](../session-2026-12-05-determine-and-validate-corrected-engine-compliance-and-anchor-bi-384f9205/evidence/results.json)

The reviewer found that an optional numerical CFG field consumed a B1 tag when the mode was absent. The parser now tests for the suffix before extracting numerical fields. The parent test runs the quadratic executable with all three historical prefix lengths and a malformed route.

At the archived worn baseline the four top ropes had proximal tensions of 1.367, 1.414, 1.049 and 0.674 N. The corresponding sums of carrying tensions were 4.801, 4.335, 3.015 and 2.261 N. A common per-axis branch is insufficient for individual rope states. The equal-rope API and its synthetic vectors cover a narrower regime.

Review scope ended before the full-machine replay. Maintainer acceptance is pending.
