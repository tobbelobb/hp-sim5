import numpy as np
import pytest

from autocal.pose_fit import (
    consistency_residuals,
    dataset_line_lengths,
    dataset_stretch,
    fit_pose_least_squares,
    fit_sheave_friction_from_pairs,
    line_motion_directions,
    matched_pairs,
    sheave_friction_per_line,
    sheave_loss_counts,
    with_sheave_friction,
)
from autocal.active_learning import SweepConfig
from autocal.pose_planning import _candidate_stretch_basis
from autocal.stretch_varpro import dataset_stretch_basis, static_tension_superposition

ANCHORS = np.array([[0., -1900., -280.], [1900., 0., -280.], [0., 1900., -280.], [-1900., 0., -280.], [0., 0., 1900.]])
MA, ROPES, GUY = np.array([2, 2, 2, 2, 4]), np.array([2, 2, 2, 2, 4]), np.array([429.1] * 4 + [352.3])
# HP5r reeving: wheels each strand of one rope has passed, counted from the spool.
WHEELS = [(0, 2)] * 4 + [(1, 2, 3, 4)]
EA, SENSOR_N, PASSIVE_N = 20000., 4., .05


def _line_length(distance, axis, effector_n, delta, s):
    """Firmware length change of one axis from an explicit sum over its strands.

    Every rope carries T0 at the spool. Strand k has passed n_k wheels, each holding delta
    against the motion, so it carries T0 - s*delta*n_k. The guy segment carries T0.
    """
    loss = s * delta * sum(WHEELS[axis])
    t0 = (effector_n / ROPES[axis] + loss) / MA[axis]
    strands = sum(t0 - s * delta * n for n in WHEELS[axis])
    stretch = (strands * distance + max(t0, 0.) * GUY[axis]) / EA / MA[axis]
    return distance - stretch - np.linalg.norm(ANCHORS[axis])


def _dataset(delta, *, pairs=False, sensor_bias_n=(0., 0., 0., 0.), noise_mm=0.):
    """Legs of 10 points on HP5r reeving whose lengths carry sheave friction `delta` (N per wheel).

    `pairs` revisits every point after the first from beyond, reversing every moving line.
    `sensor_bias_n` adds an unrecorded force to each leg's sensor line, the same in both directions.
    """
    rng = np.random.default_rng(0)
    dataset = dict(machine_type='hangprinter_5_pulley_reduced', num_anchors=5, dimensions=3, config={
        'mm_per_degree': [1.] * 5,
        'm666_before_data_collection': {'S': EA, 'W': .081, 'U': MA.tolist(), 'N': ROPES.tolist(), 'Y': GUY.tolist()},
        'force_tuning': {'force_low_n': PASSIVE_N}}, sweeps=[])
    low, drive, sensor, passive, active = 0, 1, 3, 2, [0, 4, 1, 3]
    for (y, step), bias in zip(((-150., 40.), (-150., -40.), (-250., 40.), (-250., -40.)), sensor_bias_n):
        positions = [np.array([-200. * np.sign(step) + step * k, y, 300. + step * k]) for k in range(10)]
        distances = [np.linalg.norm(ANCHORS - p, axis=1) for p in positions]
        moves = [np.zeros(5)] + [-np.sign(b - a) for a, b in zip(distances, distances[1:])]
        visits = [(p, d, s, False) for p, d, s in zip(positions, distances, moves)]
        if pairs:
            visits = visits[:1] + [visit for p, d, s, _ in visits[1:] for visit in ((p, d, s, False), (p, d, -s, True))]
        points = []
        for position, distance, s, revisit in visits:
            s = s.copy()
            s[passive] = 0.  # The passive line's encoder is not recorded.
            directions = ((ANCHORS - position) / distance[:, None]).T
            effector = np.zeros(5)
            effector[passive] = PASSIVE_N
            effector[sensor] = SENSOR_N + bias - s[sensor] * delta * 2 * sum(WHEELS[sensor])
            unknown = [low, 4, drive]
            rhs = np.array([0., 0., .081 * 9.81]) - directions[:, [passive, sensor]] @ effector[[passive, sensor]]
            effector[unknown] = np.linalg.solve(directions[:, unknown], rhs)
            assert np.all(effector > 0)
            lengths = np.array([_line_length(distance[a], a, effector[a], delta, s[a]) for a in range(5)])
            lengths += rng.normal(0., noise_mm, 5)
            lengths[passive] = 0.
            points.append(dict(l_drive=lengths[drive], l_sensor=lengths[sensor], sensor_force_n=SENSOR_N,
                               source_sensor_anchor=sensor, raw_angles_deg=lengths.tolist(),
                               drive_setpoint_mm=float(distance[drive]),
                               fixed_error_angles_mu_deg=[lengths[0], None, None, None, lengths[4]]))
            if revisit:  # Approached from 5 mm beyond, against the reversed direction.
                points[-1]['approach_angles_deg'] = (lengths + 5. * s).tolist()
        dataset['sweeps'].append(dict(fixed_anchors=[low, 4], fixed_lengths=[0., 0.], drive_anchor=drive,
                                      sensor_anchor=sensor, metadata={'sensor_force_profile': True}, data_points=points))
    return dataset


def test_loss_counts_follow_the_scene_reeving():
    dataset = _dataset(0.)
    assert sheave_loss_counts(dataset).tolist() == [4., 4., 4., 4., 40.]
    dataset['machine_type'] = 'hangprinter_5'  # Canonical block and tackle: strand k passed k wheels.
    assert sheave_loss_counts(dataset).tolist() == [6., 6., 6., 6., 40.]


def test_line_direction_is_the_last_resolved_motion_within_a_leg():
    lengths = [[0., 0.], [-5., 3.], [-5.2, 3.], [-9., 2.], [-9., 2.]]
    dataset = dict(num_anchors=2, config={'mm_per_degree': [1., 1.]}, sweeps=[
        dict(sensor_anchor=0, data_points=[dict(raw_angles_deg=row, source_sensor_anchor=leg)
                                           for row, leg in zip(lengths, (0, 0, 0, 0, 1))])])
    # Unresolved at a leg start, reeling in (+1) on shortening, paying out (-1) on lengthening;
    # sub-deadband steps keep the last direction, and a new leg starts unresolved again.
    assert line_motion_directions(dataset).tolist() == [[0, 0], [1, -1], [1, -1], [1, 1], [0, 0]]
    # An approach on the next leg resolves only the lines that actually moved.
    dataset["sweeps"][0]["data_points"][-1]["approach_angles_deg"] = [-12., 2.]
    assert line_motion_directions(dataset)[-1].tolist() == [-1, 0]


def test_strand_tensions_with_sheave_friction_explain_the_lengths():
    delta = .3
    dataset = _dataset(delta)
    lengths = dataset_line_lengths(dataset)['lengths_mm']
    stretch = dataset_stretch(dataset)
    assert np.abs(line_motion_directions(dataset)[1:, [0, 1, 3, 4]]).min(axis=1).tolist().count(0.) == 3
    frictionless = consistency_residuals(ANCHORS, lengths, np.zeros(5), stretch=stretch)
    modelled = consistency_residuals(ANCHORS, lengths, np.zeros(5), stretch=with_sheave_friction(stretch, delta))
    assert np.max(np.abs(frictionless)) > .02
    assert np.max(np.abs(modelled)) < 1e-6


def test_fit_with_known_sheave_friction_recovers_the_anchors():
    dataset = _dataset(.3)
    seed = ANCHORS + [[3., -2., 1.], [-2., 2., 1.], [1., 3., -1.], [2., -1., 1.], [1., 1., -3.]]
    plain = fit_pose_least_squares(dataset, seed, fit_home_offsets=False, home_offset_prior_sigma_mm=5.)
    fitted = fit_pose_least_squares(dataset, seed, fit_home_offsets=False, home_offset_prior_sigma_mm=5.,
                                    sheave_friction_n=.3)
    assert plain['physical_model'].sheave_friction_n == 0. and fitted['physical_model'].sheave_friction_n == .3
    # The passive line carries no length, so its anchor stays unconstrained.
    measured = [0, 1, 3, 4]
    assert np.max(np.linalg.norm(fitted['anchors'][measured] - ANCHORS[measured], axis=1)) < .05


def _pair_dataset(lengths, approach, setpoints, legs=None):
    num_anchors = len(lengths[0])
    return dict(num_anchors=num_anchors, config={'mm_per_degree': [1.] * num_anchors}, sweeps=[dict(
        sensor_anchor=0, drive_anchor=1, fixed_anchors=[], data_points=[
        dict(raw_angles_deg=row, drive_setpoint_mm=setpoint, source_sensor_anchor=leg,
             **({} if a is None else {'approach_angles_deg': a}))
        for row, a, setpoint, leg in zip(lengths, approach, setpoints, legs or [0] * len(lengths))])])


def test_matched_pair_revisit_moves_from_its_approach():
    dataset = _pair_dataset([[0., 0.], [-5., 3.], [-5., 3.], [-9., 6.]], [None, None, [-8., 6.], None], [0, 5, 5, 9])
    # The revisit came back from beyond, so both lines reverse; the next forward step reverses again.
    assert line_motion_directions(dataset).tolist() == [[0, 0], [1, -1], [-1, 1], [1, -1]]
    assert matched_pairs(dataset).tolist() == [[1, 2]]


def test_pairs_match_by_leg_and_setpoint_and_need_a_reversal_on_the_sensor_line():
    lengths = [[0., 0.], [-5., 3.], [-9., 6.], [-9., 6.], [-5., 3.], [-5., 3.], [-5., 3.], [-7., 5.], [-7., 5.]]
    approach = [None, None, None, [-12., 8.], [-2., 1.], [-8., 6.], [-8., 6.], None, [-7.01, 5.]]
    setpoints = [0, 5, 9, 9, 5, 5, 5, 7, 7]
    # Row 4 revisits row 1 out of order but approaches from the same side: no reversal, dropped.
    # Row 5 has no forward point left at its setpoint, row 6 is in another leg, and row 8's
    # approach is below the motion deadband, so its reversal is not measured.
    dataset = _pair_dataset(lengths, approach, setpoints, [0, 0, 0, 0, 0, 0, 1, 0, 0])
    assert matched_pairs(dataset).tolist() == [[2, 3]]
    dataset['sweeps'][0]['data_points'][4]['approach_angles_deg'] = [-8., 6.]
    assert matched_pairs(dataset).tolist() == [[2, 3], [1, 4]]


def test_pairs_need_a_reversal_on_spare_torque_lines():
    # Line 2 is neither driven nor fixed, so it runs in torque mode without a recorded range.
    lengths = [[0., 0., 0.], [-5., 3., 2.], [-5., 3., 2.]]
    dataset = _pair_dataset(lengths, [None, None, [-8., 6., 2.]], [0, 5, 5])
    assert matched_pairs(dataset).tolist() == []
    dataset['sweeps'][0]['data_points'][2]['approach_angles_deg'] = [-8., 6., 4.]
    assert matched_pairs(dataset).tolist() == [[1, 2]]
    # A spare line that never moves keeps its direction in both points, as the fit assumes.
    still = _pair_dataset([[0., 0., 0.], [-5., 3., 0.], [-5., 3., 0.]], [None, None, [-8., 6., 0.]], [0, 5, 5])
    assert matched_pairs(still).tolist() == [[1, 2]]


def test_pairs_need_resolved_motion_not_a_kept_direction():
    # Row 2 pays both lines back past the deadband, so the revisit (row 3) keeps a direction
    # opposite to row 1's, but its own approach moved only 0.2 mm: the pair is unresolved.
    lengths = [[0., 0.], [-5., 3.], [-2., 1.], [-5., 3.]]
    dataset = _pair_dataset(lengths, [None, None, None, [-5.2, 3.2]], [0, 5, 2, 5])
    assert line_motion_directions(dataset).tolist()[1:] == [[1, -1], [-1, 1], [-1, 1]]
    assert matched_pairs(dataset).tolist() == []
    dataset['sweeps'][0]['data_points'][3]['approach_angles_deg'] = [-5.6, 3.6]
    assert matched_pairs(dataset).tolist() == [[1, 3]]


def test_pair_gaps_identify_sheave_friction_despite_leg_force_bias():
    bias = (.4, -.3, .2, -.5)
    seed = ANCHORS + [[1., -.5, .5], [-.5, .5, .5], [.5, 1., -.5], [.5, -.5, .5], [.5, .5, -1.]]
    worn = fit_sheave_friction_from_pairs(_dataset(.3, pairs=True, sensor_bias_n=bias), seed, np.zeros(5))
    clean = fit_sheave_friction_from_pairs(_dataset(0., pairs=True, sensor_bias_n=bias), seed, np.zeros(5))
    assert worn['num_pairs'] == 36 and worn['sheave_friction_n'] == pytest.approx(.3, abs=.01)
    assert clean['sheave_friction_n'] < .01
    assert np.isfinite(worn['d_delta_d_log_ea_n'])
    assert fit_sheave_friction_from_pairs(_dataset(.3), seed, np.zeros(5)) is None


def test_pair_fit_needs_a_verified_topology_and_a_sensitivity(monkeypatch):
    from autocal import pose_observations

    dataset = _dataset(.3, pairs=True)
    with pytest.warns(UserWarning, match='do not depend on sheave friction'):
        monkeypatch.setattr(pose_observations, 'sheave_loss_counts', lambda data: np.zeros(5))
        assert fit_sheave_friction_from_pairs(dataset, ANCHORS, np.zeros(5)) is None
    dataset['machine_type'] = 'hangprinter_5'
    with pytest.warns(UserWarning, match='not verified'):
        assert fit_sheave_friction_from_pairs(dataset, ANCHORS, np.zeros(5)) is None


def test_sheave_friction_exports_the_loss_of_one_line_per_axis():
    # HP5r: lower ropes pass wheels (0, 2), the top rope (1, 2, 3, 4).
    assert sheave_friction_per_line(_dataset(0.), .3) == pytest.approx([.6] * 4 + [3.])


def test_varpro_carries_sheave_friction(monkeypatch):
    dataset = _dataset(.3, pairs=True, noise_mm=.03)
    lengths = dataset_line_lengths(dataset)['lengths_mm']
    measured = np.isfinite(lengths)
    positions = np.zeros((len(lengths), 3))
    plain = static_tension_superposition(ANCHORS, positions, measured, dataset_stretch_basis(dataset))[4]
    worn = static_tension_superposition(ANCHORS, positions, measured, dataset_stretch_basis(dataset, sheave_friction_n=.3))[4]
    from autocal.range_model import span_forces
    assert np.array_equal(worn, span_forces(dataset_stretch(dataset, sheave_friction_n=.3), measured)[0], equal_nan=True)
    assert np.nanmax(np.abs(worn - plain)) == pytest.approx(.3 * 4, rel=1e-9)
    # Planning candidates have unknown line directions and plan without friction.
    candidate = _candidate_stretch_basis(dataset_stretch_basis(dataset, sheave_friction_n=.3),
                                         SweepConfig((0, 4), (0., 0.), 1, 3), 7, 5)
    static_tension_superposition(ANCHORS, np.zeros((7, 3)), np.ones((7, 5), bool), candidate)
    # With the true friction, VarPro's stretch nuisance finds the configured stiffness.
    # Line C is never measured, so both fits leave anchor C on its far bound. Which side of
    # the 1 mm far-bound gate it ends on depends on the BLAS kernel, so the gate is off here.
    import autocal.stretch_varpro as stretch_varpro
    monkeypatch.setattr(stretch_varpro, '_at_far_bound', lambda anchors, dataset: False)
    fit = fit_pose_least_squares(dataset, ANCHORS, fit_home_offsets=False, home_offset_prior_sigma_mm=5.,
                                 fit_stretch_varpro=True, varpro_allow_ripple=False, sheave_friction_n=.3)
    assert fit['physical_model'].sheave_friction_n == .3 and fit['physical_model'].fit_stretch_varpro
    assert abs(fit['varpro']['k_hat'] - 1.) < 2. * fit['varpro']['k_joint_std']
