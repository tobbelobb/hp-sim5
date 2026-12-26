# Forward development harness

Run `hp_kinematics/dev/forward/test.sh` from the hp-sim5 root. The C++20
drivers link the [Flex harness](../flex/) and use the same
[portable solver](../../include/forward_solver.h) as RRF and Klipper.
Independent tests cover encoder scaling, swivel
pulleys, frozen contact and winding snapshots, line counts and workspace
selection.

The quadratic solver evaluates a pose against all encoder ranges. It uses
a squared-range seed, considers both mirror seeds for nearly flat layouts
and admits only the gravity-side solution for a horizontal anchor plane.
It compares admissible candidates with the full flex-aware residual.
Collinear anchors and vertical planes without a unique gravity side are
rejected. The solver checks the workspace when selecting a seed and when
accepting the final pose. It reflects intermediate iterates onto the lower
branch for a planar layout.

The residual is the predicted payout minus the observed payout for each
motor. The geometry derivative follows the free span. The swivel Hessian
includes the turn of the fork. The Jacobian adds central differences of
the whole-machine correction at ±0.001 mm using frozen winding and contact
state. The quadratic step omits second derivatives of that correction.
Only the residual is needed to score seeds and report final cost.

The standard settings allow three quadratic steps and 30 total iterations.
Set the quadratic count to zero for damped least squares alone. The tests
report positions within 0.02 mm of a point anchor separately. Near that
singularity, the rapidly changing force allocation can prevent convergence.

The Pott and Nice programs remain available for numerical comparisons.
Run `test.sh --compare` to include the historical JSONL comparison. Those
fixtures use an older flex model. Use the independent reference tests for
matched-model accuracy. See the [earlier study](https://gitlab.com/tobben/hangprinter-forward-transform/-/blob/1063e3f29a54141ee68f6753dfa9d6aa357ab662/Comparison_report_of_the_three_algorithms.md)
for the historical method and limitations.
