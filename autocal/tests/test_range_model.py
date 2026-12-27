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


@pytest.mark.parametrize("use_swivel", [False, True])
def test_fixed_pose_information_matches_range_perturbations_after_fitting_out_pose(use_swivel):
    from autocal.range_information import point_informations
    from autocal.swivel_pulley import home_line_lengths, line_geometry
    from autocal.theoretical_ellipse import anchor_opt_vec_to_matrix, anchors_matrix_to_opt_vec

    anchors = np.array([[0., -1900., -200.], [1900., 0., -100.], [0., 1900., -300.],
                        [-1900., 0., -200.], [0., 0., 1800.]])
    positions = np.array([[100., -50., 200.], [-80., 30., 95.]])
    machine = "hangprinter_5"
    vec = anchors_matrix_to_opt_vec(anchors, machine)
    lengths = np.zeros((2, 5))
    lengths[1, 1] = np.nan
    swivel = None
    if use_swivel:
        swivel = dict(axes=np.tile([0., 0., 1.], (5, 1)), radii_mm=np.array([20.] * 4 + [0.]))
    info = point_informations(anchors, lengths, positions, machine_type=machine, sigma_mm=.2, swivel=swivel)
    # Perturb every reduced anchor coordinate and both range intercepts together.
    step = np.linspace(-.4, .6, vec.size + 2)
    def ranges(amount):
        moved = anchor_opt_vec_to_matrix(vec + amount * step[:-2], machine, 5, 3)
        offsets = np.r_[np.zeros(3), amount * step[-2:]]
        return line_geometry(moved, positions, swivel)[0] - home_line_lengths(moved, swivel) - offsets

    slopes = (ranges(.001) - ranges(-.001)) / .002
    for i, position in enumerate(positions):
        mask = np.isfinite(lengths[i])
        directions = line_geometry(anchors, position[None, :], swivel)[1][0, mask]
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


@pytest.mark.parametrize("force", [30., 2.])
def test_forward_encoder_and_load_derivatives_include_guy_and_home_once(force):
    # A vertical cable and two opposing cables. Only the left winch sees a
    # 10 N loss. At 2 N the horizontal spans are slack but its guy is taut.
    from autocal.range_model import fit_point_positions

    anchors = np.array([[-500., 0.], [500., 0.], [0., 500.]])
    positions = np.zeros((1, 2))
    offsets = np.array([.25, -.1, .7])
    spool = np.array([[3., -2., 1.]])
    model = FlexModel(1000., [1.] * 3, [100.] * 3, structural_compliance_mm_per_n=[1.] * 3,
                      home_tension_n=[10.] * 3)
    measured = np.ones((1, 3), dtype=bool)

    def evaluate(command, scale=1.):
        stretch = dict(model=model.with_rope_stiffness(1000. / scale), spool_correction_mm=spool,
                       sensors=[0], known=np.full((1, 3), np.nan), forces=np.array([command]),
                       weight=10., passive=0., sheave_basis=np.array([[5., 0., 0.]]), sheave_friction_n=2.)
        return load_response(anchors, positions, measured, stretch), stretch

    result, stretch = evaluate(force)
    span = max(force - 10., 0.)
    rope = np.array([[.5 * span + .1 * force, .6 * span, 6.]]) - 6.
    expected = -rope - np.array([[span - 10., span - 10., 0.]]) - offsets - spool
    np.testing.assert_allclose(result.predict_encoder(offsets), expected, atol=1e-9)
    recovered, _ = fit_point_positions(anchors, expected, offsets, stretch=stretch)
    np.testing.assert_allclose(recovered, positions, atol=1e-9)
    eps = 1.e-4
    def prediction(f, k):
        return evaluate(f, k)[0].predict_encoder(offsets)
    slope = (prediction(force + eps, 1.) - prediction(force - eps, 1.)) / (2 * eps)
    np.testing.assert_allclose(-slope, result.extension_per_command[:, :, 0], atol=1e-8)
    slope = (prediction(force, 1. + eps) - prediction(force, 1. - eps)) / (2 * eps)
    np.testing.assert_allclose(-slope, result.rope_extension_mm, atol=1e-8)


@pytest.mark.parametrize("machine,lower,u,n", [
    ("hangprinter_3", 3, 1, 1), ("hangprinter_5", 4, 1, 2), ("hangprinter_5_pulley_reduced", 4, 2, 2),
])
def test_probe_and_sweep_share_loaded_home_after_prewound_travel(machine, lower, u, n):
    from autocal.pose_planning import point_joint_stretch_information
    from autocal.probes.material import ProbeMaterial, _probe_rows
    from autocal.probes.mechanics import probe_geometry
    from autocal.range_model import fit_point_positions

    angles = 2 * np.pi * np.arange(lower) / lower
    anchors = np.vstack([np.column_stack([1900 * np.sin(angles), -1900 * np.cos(angles),
                                          np.full(lower, -280.)]), [0., 0., 1900.]])
    count = lower + 1
    loads = [12.] * lower + [1. + lower * 12. * 280. / np.linalg.norm(anchors[0])]
    held = list(range(count - 3, count))
    constants = {"1": 12.} if lower == 4 else {}
    offsets = -np.linspace(3., 12., count)
    for ea, prewind in [(1000., 100.), (20000., 100.), (1000., 0.)]:
        line = dict(S=ea, W=1. / 9.81, T=loads, V=1, Z=prewind, U=u, N=n, Y=400., structural_compliance=.1)
        model = FlexModel.from_m666(line, num_axes=count)
        # Rebase by an independent range intercept. Pay out prewound material
        # on every drum to cancel it. The pose must still be mechanical home.
        raw = -offsets * (1. + prewind / (u * n * ea))
        levels = [dict(force_n=12., mu_deg=raw.tolist(), spool_trace_session="s", spool_trace_reads=i)
                  for i in (1, 2)]
        probe = dict(levels=levels, sensor_anchor=0, held_anchors=held, constant_forces_n=constants)
        trace = dict(session_id="s", mm_per_degree=[1.] * count, encoder_rezeroed=False,
                     read_count=2, read=[0, 1], time_ms=[0., 100.], angles_deg=[[x, x] for x in raw],
                     forces_n=[[v, v] for v in loads])
        dataset = dict(machine_type=machine, num_anchors=count, dimensions=3, spool_trace=[trace],
                       config=dict(mm_per_degree=[1.] * count, m666_before_data_collection=line),
                       sweeps=[dict(metadata=dict(compliance_probes=[probe]))])
        row, = _probe_rows(dataset)
        geometry = probe_geometry(dataset, anchors, offsets, row, ProbeMaterial(dataset), model,
                                  swivel=None, reference_ea_n=ea)
        assert geometry.loaded
        np.testing.assert_allclose(geometry.positions, 0., atol=1e-8)
        known = np.full((2, count), np.nan)
        if constants:
            known[:, 1] = 12.
        stretch = dict(model=model, weight=1., forces=row.forces_n, known=known, sensors=[0, 0], passive=0.,
                       spool_correction_mm=geometry.coordinates.material_mm - row.lengths_mm)
        positions, _ = fit_point_positions(anchors, row.lengths_mm, offsets, stretch=stretch)
        np.testing.assert_allclose(positions, geometry.positions, atol=1e-9)
        info = point_joint_stretch_information(anchors, row.lengths_mm, positions, machine_type=machine,
                                               sigma_mm=1., stretch_basis=stretch)
        assert info[-2, -2] < 1e-16
        assert info[-1, -1] > 1e-4
    if constants:
        del probe["constant_forces_n"]
        with pytest.raises(ValueError, match="constant-force"):
            probe_geometry(dataset, anchors, offsets, row, ProbeMaterial(dataset), model, swivel=None, reference_ea_n=ea)


def test_probe_uses_spare_range_acceptance_from_its_own_sweep_leg_but_keeps_force():
    from autocal.pose_observations import dataset_line_lengths
    from autocal.probes.material import ProbeMaterial, _probe_rows
    from autocal.probes.mechanics import probe_geometry
    from autocal.range_model import fit_point_positions

    anchors = np.array([[0., -1900., -280.], [1900., 0., -280.], [0., 1900., -280.],
                        [-1900., 0., -280.], [0., 0., 1900.]])
    tensions = [12.] * 4 + [1. + 4 * 12. * 280. / np.linalg.norm(anchors[0])]
    line = dict(S=1000., W=1. / 9.81, T=tensions)
    model = FlexModel.from_m666(line, num_axes=5)
    levels = [dict(force_n=12., mu_deg=[0., 20., 0., 0., 0.]) for _ in range(2)]
    probe = dict(levels=levels, sensor_anchor=0, held_anchors=[2, 3, 4], constant_forces_n={"1": 12.})
    spare = dict(anchor=1, force_n=12., length_mm=20., accepted=False)
    point = dict(l_drive=0., l_sensor=0., extra_sensor_ranges=[spare])
    reverse = dict(point, source_sensor_anchor=2, extra_sensor_ranges=[dict(spare, accepted=True)])
    sweep = dict(sensor_anchor=0, drive_anchor=2, fixed_anchors=[3, 4], fixed_lengths=[0., 0.],
                 data_points=[point, reverse], metadata=dict(compliance_probes=[probe]))
    dataset = dict(machine_type="hangprinter_5", num_anchors=5, dimensions=3, sweeps=[sweep],
                   config=dict(mm_per_degree=[1.] * 5, m666_before_data_collection=line))
    row, = _probe_rows(dataset)
    stretch = dict(model=model, weight=1., sensors=[0], forces=[12.], passive=0.,
                   known=np.array([[np.nan, 12., np.nan, np.nan, np.nan]]))
    for accepted in (False, True):
        spare["accepted"] = accepted
        lengths = dataset_line_lengths(dataset)["lengths_mm"][:1]
        baseline, _ = fit_point_positions(anchors, lengths, np.zeros(5), stretch=stretch)
        geometry = probe_geometry(dataset, anchors, np.zeros(5), row, ProbeMaterial(dataset), model,
                                  swivel=None, reference_ea_n=1000.)
        np.testing.assert_allclose(geometry.positions, np.repeat(baseline, 2, axis=0), atol=1e-8)
        np.testing.assert_equal(geometry.coordinates.material_mm[:, 1], 20.)
        if accepted:
            assert np.linalg.norm(baseline) > 5.
        else:
            np.testing.assert_allclose(baseline, 0., atol=1e-8)


@pytest.mark.parametrize("error_mm", [0., 1.])
def test_closure_covariance_tracks_loaded_residual_derivative(error_mm):
    from autocal.closure_fit import MIN_RANGE_SCALE_MM, closure_system
    from autocal.closure_history import ClosureHistory
    from autocal.pose_planning import point_joint_stretch_information

    # Regular tetrahedron. All spans carry the commanded load, so a change
    # in force preserves the fitted pose and causes equal closure errors.
    r = np.sqrt(2.) * 1000.
    anchors = np.array([[0., -r, -500.], [r * np.sqrt(3.) / 2., r / 2., -500.],
                        [-r * np.sqrt(3.) / 2., r / 2., -500.], [0., 0., 1500.]])
    lengths = np.full((1, 4), -32. + error_mm)

    def inputs(force, scale=1.):
        model = FlexModel(1000. / scale, [1.] * 4, [100.] * 4)
        return dict(model=model, weight=0., sensors=[0], forces=[force], passive=0., swivel=None,
                    known=np.full((1, 4), np.nan))

    def evaluate(force, scale=1.):
        return closure_system(anchors, np.zeros(4), lengths, inputs(force, scale), "hangprinter_3", 1., ClosureHistory())

    eps = 1.e-4
    _, jacobian, covariance = evaluate(20.)
    slope = (evaluate(20. + eps)[0] - evaluate(20. - eps)[0]) / (2 * eps)
    np.testing.assert_allclose(covariance[0] - MIN_RANGE_SCALE_MM**2 * np.eye(4),
                               np.outer(slope, slope), atol=1.e-8)
    rope = (evaluate(20., 1. + eps)[0] - evaluate(20., 1. - eps)[0]) / (2 * eps)
    np.testing.assert_allclose(jacobian[:, :, -1], rope, atol=1.e-8)
    if error_mm == 0.:
        info = point_joint_stretch_information(anchors, lengths, np.zeros((1, 3)), machine_type="hangprinter_3",
                                               sigma_mm=1., stretch_basis=inputs(20.))
        slopes = np.vstack([rope, 20. * slope])
        np.testing.assert_allclose(info[-2:, -2:], slopes @ slopes.T)
