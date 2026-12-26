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

## Range perturbations and Klipper

The comparison draws Gaussian errors and specifies fixed biases in mm of
effector range. It converts each change to motor degrees at the radius
reached by that sample. The conversion includes gearing, reeving, buildup
and the number of lines wound together. The original 1:1, 75 mm conversion
produced about 0.098 to 0.196 mm near the origin of the geared HP5 fixture
for an offset labelled 5 mm. Keep that limitation with historical results.

From the project root, run one dataset with the production Klipper helper:

```sh
make -C hp_kinematics comparisons
.venv/bin/python hp_kinematics/dev/forward/run_tests.py --klipper --dataset clean_baseline_HP5.jsonl
```

The optional `--klipper` argument requires the Klipper submodule and its
host dependencies. Omit `--dataset` to run the full suite including noise
and bias. The C++ programs receive the same degree samples as Klipper.
Its C helper uses one line per drum and keeps its cost cutoff of 10.
Consequently, a converged least-squares fit can still fail that controller's
acceptance check. Klipper timings include the Python-to-C call.

Use `solver_quadratic --payouts` with the normal comparison input to inspect
the ranges delivered to the solver before the pose search. The
[decoder tests](test_range_errors.py) do this for all four geometries.
[Klipper and Autocal checks](../../../tests/python/test_comparison_ranges.py)
exercise the same range errors through their separate interfaces.
