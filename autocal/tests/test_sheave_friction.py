import numpy as np
import pytest

from autocal.pose_fit import (
    consistency_residuals,
    dataset_line_lengths,
    dataset_stretch,
    fit_pose_least_squares,
    line_motion_directions,
    sheave_loss_counts,
    with_sheave_friction,
)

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


def _dataset(delta):
    """Legs of 10 points on HP5r reeving whose lengths carry sheave friction `delta` (N per wheel)."""
    dataset = dict(machine_type='hangprinter_5_pulley_reduced', num_anchors=5, dimensions=3, config={
        'mm_per_degree': [1.] * 5,
        'm666_before_data_collection': {'S': EA, 'W': .081, 'U': MA.tolist(), 'N': ROPES.tolist(), 'Y': GUY.tolist()},
        'force_tuning': {'force_low_n': PASSIVE_N}}, sweeps=[])
    low, drive, sensor, passive, active = 0, 1, 3, 2, [0, 4, 1, 3]
    for y, step in ((-150., 40.), (-150., -40.), (-250., 40.), (-250., -40.)):
        positions = [np.array([-200. * np.sign(step) + step * k, y, 300. + step * k]) for k in range(10)]
        distances = [np.linalg.norm(ANCHORS - p, axis=1) for p in positions]
        moves = [np.zeros(5)] + [-np.sign(b - a) for a, b in zip(distances, distances[1:])]
        points = []
        for position, distance, s in zip(positions, distances, moves):
            s[passive] = 0.  # The passive line's encoder is not recorded.
            directions = ((ANCHORS - position) / distance[:, None]).T
            effector = np.zeros(5)
            effector[passive] = PASSIVE_N
            effector[sensor] = SENSOR_N - s[sensor] * delta * 2 * sum(WHEELS[sensor])
            unknown = [low, 4, drive]
            rhs = np.array([0., 0., .081 * 9.81]) - directions[:, [passive, sensor]] @ effector[[passive, sensor]]
            effector[unknown] = np.linalg.solve(directions[:, unknown], rhs)
            assert np.all(effector > 0)
            lengths = np.array([_line_length(distance[a], a, effector[a], delta, s[a]) for a in range(5)])
            lengths[passive] = 0.
            points.append(dict(l_drive=lengths[drive], l_sensor=lengths[sensor], sensor_force_n=SENSOR_N,
                               source_sensor_anchor=sensor, raw_angles_deg=lengths.tolist(),
                               fixed_error_angles_mu_deg=[lengths[0], None, None, None, lengths[4]]))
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


def test_default_fit_ignores_sheave_friction_and_opt_in_fit_recovers_it():
    dataset = _dataset(.3)
    seed = ANCHORS + [[3., -2., 1.], [-2., 2., 1.], [1., 3., -1.], [2., -1., 1.], [1., 1., -3.]]
    plain = fit_pose_least_squares(dataset, seed, fit_home_offsets=False, home_offset_prior_sigma_mm=5.)
    fitted = fit_pose_least_squares(dataset, seed, fit_home_offsets=False, home_offset_prior_sigma_mm=5.,
                                    fit_sheave_friction=True)
    assert plain['sheave_friction_n'] == 0. and plain['physical_model'].fit_sheave_friction is False
    assert fitted['sheave_friction_n'] == pytest.approx(.3, abs=.01)
    assert fitted['physical_model'].sheave_friction_n == fitted['sheave_friction_n']
    # The passive line carries no length, so its anchor stays unconstrained.
    measured = [0, 1, 3, 4]
    assert np.max(np.linalg.norm(fitted['anchors'][measured] - ANCHORS[measured], axis=1)) < .05
