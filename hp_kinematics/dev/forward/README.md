# Forward development harness

Run `hp_kinematics/dev/forward/test.sh` from the hp-sim5 root. The C++20
drivers link the [Flex harness](../flex/) and include the shared workspace
and geometry headers. Independent tests cover encoder scaling, swivel
pulleys, frozen contact and winding snapshots, line counts and workspace
selection.

The quadratic solver evaluates a pose against all encoder ranges. It uses
a squared-range seed, considers both mirror seeds for nearly flat layouts
and admits only the gravity-side solution for a horizontal anchor plane.
It compares admissible candidates with the full flex-aware residual.
Collinear anchors and vertical planes without a unique gravity side are
rejected. All seeds, trial points and final answers must obey the configured
workspace.

The Pott and Nice programs remain available for numerical comparisons.
Run `test.sh --compare` to include the historical JSONL comparison. Those
fixtures use an older flex model. Use the independent reference tests for
matched-model accuracy. See the [earlier study](https://gitlab.com/tobben/hangprinter-forward-transform/-/blob/1063e3f29a54141ee68f6753dfa9d6aa357ab662/Comparison_report_of_the_three_algorithms.md)
for the historical method and limitations.
