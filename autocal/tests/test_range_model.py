"""Small analytic checks at the boundaries between observations, statics and range estimation."""
import numpy as np
import pytest

from autocal.flex import FlexModel
from autocal.range_model import LoadedRanges, StaticEquilibrium, load_response, span_forces


def test_static_response_is_the_derivative_of_the_constrained_pose_balance():
    # Two opposed horizontal lines and one vertical support. Command the left
    # line at the first pose and the right at the second, including known zero.
    directions = np.broadcast_to([[-1., 0.], [1., 0.], [0., 1.]], (2, 3, 2))
    known = np.array([[8., np.nan, np.nan], [np.nan, 0., np.nan]])
    balance = StaticEquilibrium.from_forces(known, 12., 2)
    np.testing.assert_allclose(balance.solve(directions), [[8., 8., 12.], [0., 0., 12.]], atol=1e-10)
    response = balance.response(directions)
    for row, axis in enumerate([0, 1]):
        np.testing.assert_allclose(response[row, :, 2 + axis], [1., 1., 0.], atol=1e-10)
        np.testing.assert_allclose(response[row, :, 1], [0., 0., 1.], atol=1e-10)


def test_slack_span_retains_its_drive_load_and_missing_range_retains_its_command():
    stretch = dict(sensors=[0], forces=[2.], known=np.array([[np.nan, 4., np.nan, np.nan]]),
                   passive=1., sheave_basis=np.array([[3., -2., 0., 1.]]), sheave_friction_n=1.)
    span, extra_on_guy = span_forces(stretch, np.array([[True, False, False, True]]))
    np.testing.assert_equal(span, [[0., 6., 1., np.nan]])
    np.testing.assert_equal(extra_on_guy, [[2., -2., 0., 1.]])


def test_command_and_sheave_model_convert_material_from_its_home_reference():
    # Direct, single-strand line, 100 mm guy, 1,000 N EA and a 1 mm/N support.
    # At home (500 mm, 10 N) the rig already carries 16 mm of extension.
    model = FlexModel(1000., [1.], [100.], structural_compliance_mm_per_n=[1.], home_tension_n=[10.])
    stretch = dict(model=model, spool_correction_mm=np.array([[3.]]),
                   sensors=np.array([0]), known=np.array([[np.nan]]), forces=np.array([30.]),
                   weight=20., passive=0., sheave_basis=np.array([[5.]]), sheave_friction_n=2.)
    # At 600 mm, 20 N on the span, 30 N on the guy: 12 + 3 + 20 = 35 mm.
    # The encoder reports home-referenced material before the +3 mm winding correction.
    ranges = LoadedRanges.prepare(np.array([[600. - 35. + 16. - 3.]]), np.array([[True]]),
                                  stretch, np.array([500.]), dimensions=2)
    assert ranges.distances(np.array([[[0., 1.]]])).item() == pytest.approx(600.)


def test_rope_and_support_sensitivities_follow_reeving_on_each_axis():
    anchors = np.array([[0., 100.], [200., 0.], [-300., 0.]])
    positions = np.zeros((1, 2))
    model = FlexModel(1000., [1., 2., 3.], [10., 20., 30.], lines_per_axis=[1., 2., 1.],
                      structural_compliance_mm_per_n=[.1, .2, .3], spring_k_multiplier=[1., 2., 3.])
    stretch = dict(model=model, sensors=[1], forces=[5.], known=np.full((1, 3), np.nan), weight=7., passive=0.)
    response = load_response(anchors, positions, np.ones((1, 3), dtype=bool), stretch)
    expected = [[110./1000., 420./8000., 930./9000.]]
    # The joint estimator has one stiffness column. A direct load sensitivity
    # instead uses the effective stiffness of the specific span.
    per_axis, _ = model.span_compliance_components(response.distances_mm)
    np.testing.assert_allclose(per_axis, np.divide(expected, [1., 2., 3.]))
    np.testing.assert_allclose(response.rope_mm_per_n, expected)
    np.testing.assert_allclose(response.total_mm_per_n, np.add(expected, [.1, .2, .3]))
    np.testing.assert_allclose(response.nominal_n, [[7., 5., 5.]], atol=1e-10)


def test_fixed_pose_information_matches_range_perturbations_after_fitting_out_pose():
    from autocal.range_information import point_informations
    from autocal.theoretical_ellipse import anchor_opt_vec_to_matrix, anchors_matrix_to_opt_vec

    anchors = np.array([[0., -1900., -200.], [1900., 0., -100.], [0., 1900., -300.],
                        [-1900., 0., -200.], [0., 0., 1800.]])
    positions = np.array([[100., -50., 200.], [-80., 30., 95.]])
    machine = "hangprinter_5"
    vec = anchors_matrix_to_opt_vec(anchors, machine)
    lengths = np.zeros((2, 5))
    lengths[1, 1] = np.nan
    info = point_informations(anchors, lengths, positions, machine_type=machine, sigma_mm=.2)
    # Perturb every reduced anchor coordinate and both range intercepts together.
    step = np.linspace(-.4, .6, vec.size + 2)
    def ranges(amount):
        moved = anchor_opt_vec_to_matrix(vec + amount * step[:-2], machine, 5, 3)
        offsets = np.r_[np.zeros(3), amount * step[-2:]]
        return np.linalg.norm(moved - positions[:, None], axis=2) - np.linalg.norm(moved, axis=1) - offsets

    slopes = (ranges(.001) - ranges(-.001)) / .002
    for i, position in enumerate(positions):
        mask = np.isfinite(lengths[i])
        to_anchor = anchors[mask] - position
        directions = to_anchor / np.linalg.norm(to_anchor, axis=1)[:, None]
        shift = np.linalg.lstsq(directions, slopes[i, mask], rcond=None)[0]
        residual = slopes[i, mask] - directions @ shift
        assert step @ info[i] @ step == pytest.approx(residual @ residual / .2**2, abs=1e-8)


@pytest.mark.parametrize("dimensions, axes", [(2, 3), (3, 4), (3, 5)])
def test_static_solve_matches_augmented_system(dimensions, axes):
    rng = np.random.default_rng(42)
    directions = rng.normal(size=(12, axes, dimensions))
    directions /= np.linalg.norm(directions, axis=2, keepdims=True)
    known = rng.uniform(0., 25., (12, axes))
    known[:, :dimensions] = np.nan
    known[0, -1] = 0.
    weights = np.linspace(3., 12., len(known))
    selectors = np.eye(axes) * np.isfinite(known)[:, :, None]
    matrix = np.concatenate([directions.transpose(0, 2, 1), selectors], axis=1)
    transposed = matrix.transpose(0, 2, 1)
    gravity = np.zeros((len(known), dimensions))
    gravity[:, -1] = weights
    load = np.concatenate([gravity, np.nan_to_num(known)], axis=1)
    for ridge in (1e-12, 1e-9):
        normal = transposed @ matrix + ridge * np.eye(axes)
        balance = StaticEquilibrium.from_forces(known, weights, dimensions, ridge=ridge)
        np.testing.assert_allclose(balance.solve(directions),
                                   np.linalg.solve(normal, transposed @ load[:, :, None])[:, :, 0],
                                   rtol=1e-11, atol=1e-11)
        np.testing.assert_allclose(balance.response(directions), np.linalg.solve(normal, transposed),
                                   rtol=1e-11, atol=1e-11)
