import numpy as np
import pytest

from autocal.pose_fit import (
    HOME_OFFSET_PRIOR_SIGMA_MM,
    dataset_line_lengths,
    fit_pose_least_squares,
    shift_dataset_home_offsets,
)

ANCHORS = np.array([[0.0, -1900.0, -280.0], [1645.4, 950.0, -280.0], [-1645.4, 950.0, -280.0], [0.0, 0.0, 1900.0]])
SEED = ANCHORS + np.array([[0.0, 40.0, 15.0], [-30.0, 20.0, 15.0], [25.0, -20.0, 15.0], [10.0, -10.0, 40.0]])


def _dataset(home_offsets=(0.0, 0.0, 0.0, 0.0)):
    """Sweeps at several heights; every length change is exact geometry minus a per-line home offset."""
    home = np.linalg.norm(ANCHORS, axis=1)
    sweeps = []
    for height in (0.0, 400.0, 800.0):
        for low in range(3):
            drive, sensor = [anchor for anchor in range(3) if anchor != low]
            start = np.array([0.0, 0.0, height]) + 250.0 * ANCHORS[low] / home[low] * np.array([1.0, 1.0, 0.0])
            direction = np.cross(ANCHORS[low] - start, ANCHORS[3] - start)
            direction /= np.linalg.norm(direction)
            points = []
            for step in np.linspace(-500.0, 500.0, 9):
                position = start + step * direction
                lengths = np.linalg.norm(ANCHORS - position, axis=1) - home - np.asarray(home_offsets)
                points.append({"l_drive": lengths[drive], "l_sensor": lengths[sensor],
                               "fixed": [lengths[low], lengths[3]]})
            # Each point lies on its own pair of fixed lengths, so every point is its own one-point sweep.
            for point in points:
                sweeps.append({"fixed_anchors": [low, 3], "fixed_lengths": point.pop("fixed"),
                               "drive_anchor": drive, "sensor_anchor": sensor, "data_points": [point]})
    return {"machine_type": "hangprinter_4", "num_anchors": 4, "dimensions": 3, "config": {}, "sweeps": sweeps}


def _fit(dataset, fit_home_offsets):
    return fit_pose_least_squares(dataset, SEED, fit_home_offsets=fit_home_offsets,
                                  home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM)


def test_rigid_data_recovers_the_anchors_from_a_distant_seed():
    result = _fit(_dataset(), fit_home_offsets=False)
    assert np.max(np.abs(result["anchors"] - ANCHORS)) < 1e-3
    assert result["rms_mm"] < 1e-6
    assert result["num_points"] == 81


def test_home_offset_biases_the_rigid_fit_and_is_recovered_when_fitted():
    dataset = _dataset(home_offsets=(0.0, 0.0, 0.0, 1.5))
    assert np.max(np.abs(_fit(dataset, fit_home_offsets=False)["anchors"] - ANCHORS)) > 1.0
    result = _fit(dataset, fit_home_offsets=True)
    assert np.max(np.abs(result["anchors"] - ANCHORS)) < 0.05
    assert result["home_offsets_mm"] == pytest.approx([0.0, 0.0, 0.0, 1.5], abs=0.01)


def test_one_bad_point_does_not_move_the_anchors():
    dataset = _dataset()
    dataset["sweeps"][40]["data_points"][0]["l_sensor"] += 5.0
    result = _fit(dataset, fit_home_offsets=False)
    assert np.max(np.abs(result["anchors"] - ANCHORS)) < 0.1
    assert int(np.argmax(result["point_residuals_mm"])) == 40


def test_shifted_dataset_contains_the_offsets_on_every_line_role():
    dataset = _dataset()
    shifted = shift_dataset_home_offsets(dataset, [1.0, 2.0, 3.0, 4.0])
    difference = dataset_line_lengths(shifted)["lengths_mm"] - dataset_line_lengths(dataset)["lengths_mm"]
    assert difference == pytest.approx(np.tile([1.0, 2.0, 3.0, 4.0], (81, 1)))
    assert dataset_line_lengths(dataset)["lengths_mm"][0, 3] == dataset["sweeps"][0]["fixed_lengths"][1]


def test_fixed_line_lengths_include_the_measured_holding_error():
    dataset = _dataset()
    dataset["config"]["mm_per_degree"] = [0.5, 0.5, 0.5, 0.5]
    sweep = dataset["sweeps"][0]
    sweep["data_points"][0]["fixed_error_angles_mu_deg"] = [0.2, None, None, -0.4]
    lengths = dataset_line_lengths(dataset)["lengths_mm"][0]
    assert lengths[0] == pytest.approx(sweep["fixed_lengths"][0] + 0.1)
    assert lengths[3] == pytest.approx(sweep["fixed_lengths"][1] - 0.2)


def test_per_pose_stretch_uses_actual_reversed_sensor_and_reeving():
    from autocal.pose_fit import consistency_residuals, dataset_stretch
    anchors = np.array([[0.,-1900.,-280.], [1900.,0.,-280.], [0.,1900.,-280.],
                        [-1900.,0.,-280.], [0.,0.,1900.]])
    ma, strands, guy = np.array([2,2,2,2,4]), np.array([2,2,2,2,4]), np.array([429.1]*4+[352.3])
    dataset = dict(num_anchors=5, dimensions=3, config={
        'm666_before_data_collection': {'S':20000., 'W':.081, 'U':ma.tolist(), 'N':strands.tolist(), 'Y':guy.tolist()},
        'force_tuning': {'force_low_n':.05}}, sweeps=[])
    for sensor in (1, 3):
        for position in ([0.,-100.,0.], [50.,-100.,100.], [-50.,-100.,200.]):
            vector = anchors - position
            distance = np.linalg.norm(vector, axis=1)
            directions = (vector / distance[:,None]).T
            active = [0,1,3,4]
            matrix = np.vstack([directions[:,active], np.array(active)==sensor])
            tensions = np.zeros(5)
            tensions[2] = .05
            tensions[active] = np.linalg.solve(matrix, np.r_[[0.,0.,.081*9.81]-.05*directions[:,2], 4.])
            assert np.all(tensions > 0)
            # Independent firmware equation, including guy wires and MA squared.
            material = distance - tensions*(ma*distance+guy)/(20000*ma**2*strands)
            delta = material - np.linalg.norm(anchors,axis=1)
            point = dict(l_drive=delta[1], l_sensor=delta[3], sensor_force_n=4., source_sensor_anchor=sensor)
            dataset['sweeps'].append(dict(fixed_anchors=[0,4], fixed_lengths=delta[[0,4]].tolist(),
                                           drive_anchor=1, sensor_anchor=3, metadata={'sensor_force_profile':True}, data_points=[point]))
    lengths = dataset_line_lengths(dataset)['lengths_mm']
    rigid = consistency_residuals(anchors, lengths, np.zeros(5))
    corrected = consistency_residuals(anchors, lengths, np.zeros(5), stretch=dataset_stretch(dataset))
    assert np.linalg.norm(rigid) > .01
    assert np.max(abs(corrected)) < 1e-8


def test_missing_or_projected_sensor_force_keeps_historical_rigid_fit():
    from autocal.pose_fit import dataset_stretch
    dataset = dict(num_anchors=5, dimensions=3, config={
        'm666_before_data_collection': {'S':20000., 'U':[2]*5, 'N':[2]*5}},
        sweeps=[dict(fixed_anchors=[0,4], fixed_lengths=[0.,0.], drive_anchor=1,
                     sensor_anchor=3, data_points=[dict(l_drive=0.,l_sensor=0.)])])
    assert dataset_stretch(dataset) is None
    for sweep in dataset['sweeps']:
        sweep['metadata'] = {'sensor_force_profile':True}
        sweep['data_points'][0]['sensor_force_n'] = 2.
    assert dataset_stretch(dataset) is not None
    dataset['sweeps'][0]['data_points'][0]['sensor_force_n'] = None
    assert dataset_stretch(dataset) is None
    point = dataset['sweeps'][0]['data_points'][0]
    point['sensor_force_n'] = 2.
    point['raw_angles_zero_tension_deg'] = [0.]*5
    assert dataset_stretch(dataset) is None


def test_nonredundant_ellipse_fit_keeps_its_rigid_offset_model():
    from autocal.pose_fit import dataset_stretch
    dataset = _dataset()
    dataset['config']['m666_before_data_collection'] = {'S':20000., 'U':[2]*4, 'N':[2]*4}
    for sweep in dataset['sweeps']:
        sweep['metadata'] = {'sensor_force_profile':True}
        sweep['data_points'][0]['sensor_force_n'] = 2.
    assert dataset_stretch(dataset) is None


def test_stretched_hp5_fit_recovers_geometry_from_a_distant_seed():
    anchors = np.array([[0.,-1900.,-280.], [1900.,0.,-280.], [0.,1900.,-280.],
                        [-1900.,0.,-280.], [0.,0.,1900.]])
    ma, strands, guy = np.array([2,2,2,2,4]), np.array([2,2,2,2,4]), np.array([429.1]*4+[352.3])
    dataset = dict(machine_type='hangprinter_5_pulley_reduced', num_anchors=5, dimensions=3, config={
        'm666_before_data_collection': {'S':20000., 'W':.081, 'U':ma.tolist(), 'N':strands.tolist(), 'Y':guy.tolist()},
        'force_tuning': {'force_low_n':.05}}, sweeps=[])
    rng = np.random.default_rng(541)
    for low in range(4):
        drive, sensor, passive = (low+1)%4, (low+3)%4, (low+2)%4
        active = [low,4,drive,sensor]
        for index in range(12):
            position = anchors[low]*[.1,.1,0.] + rng.uniform([-100.,-100.,0.],[100.,100.,500.])
            vector = anchors-position
            distance = np.linalg.norm(vector,axis=1)
            directions = (vector/distance[:,None]).T
            actual_sensor = sensor if index%2 else drive
            matrix = np.vstack([directions[:,active], np.array(active)==actual_sensor])
            tension = np.zeros(5); tension[passive]=.05
            tension[active] = np.linalg.solve(matrix,np.r_[[0.,0.,.081*9.81]-.05*directions[:,passive],4.])
            assert np.all(tension>0)
            delta = distance-tension*(ma*distance+guy)/(20000*ma**2*strands)-np.linalg.norm(anchors,axis=1)
            dataset['sweeps'].append(dict(fixed_anchors=[low,4], fixed_lengths=delta[[low,4]].tolist(),
                drive_anchor=drive,sensor_anchor=sensor,metadata={'sensor_force_profile':True},
                data_points=[dict(l_drive=delta[drive],l_sensor=delta[sensor],
                                  sensor_force_n=4.,source_sensor_anchor=actual_sensor)]))
    fit = fit_pose_least_squares(dataset, anchors*1.1+[0.,0.,20.], fit_home_offsets=False,
                                home_offset_prior_sigma_mm=5.)
    assert fit['success'] and fit['stretch_corrected']
    assert np.max(np.linalg.norm(fit['anchors']-anchors,axis=1)) < .001


@pytest.mark.parametrize('accepted', [True, False])
@pytest.mark.parametrize('profiled', [True, False])
def test_extra_range_force_survives_rejection_and_reversed_roles(accepted, profiled):
    from autocal.pose_fit import consistency_residuals, dataset_stretch
    anchors = np.array([[0.,-1900.,-280.], [1900.,0.,-280.], [0.,1900.,-280.],
                        [-1900.,0.,-280.], [0.,0.,1900.]])
    ma, strands, guy = np.array([2,2,2,2,4]), np.array([2,2,2,2,4]), np.array([429.1]*4+[352.3])
    dataset = dict(num_anchors=5, dimensions=3, config={
        'm666_before_data_collection': {'S':20000., 'W':.081, 'U':ma.tolist(), 'N':strands.tolist(), 'Y':guy.tolist()},
        'force_tuning': {'force_low_n':.05}}, sweeps=[])
    for sensor in (1, 3):
        for position in ([0.,-100.,0.], [50.,-100.,100.]):
            vector = anchors - position
            distance = np.linalg.norm(vector, axis=1)
            direction = (vector / distance[:,None]).T
            tensions = np.linalg.solve(np.vstack([direction, np.eye(5)[sensor], np.eye(5)[2]]),
                                       [0.,0.,.081*9.81,4.,3.])
            assert np.all(tensions > 0)
            delta = distance-tensions*(ma*distance+guy)/(20000*ma**2*strands)-np.linalg.norm(anchors,axis=1)
            # Mix accepted/rejected points so the measured row count varies.
            extra = dict(anchor=2, force_n=3., length_mm=delta[2], length_mu_mm=delta[2],
                         accepted=accepted and sensor == 1)
            point = dict(l_drive=delta[1], l_sensor=delta[3], sensor_force_n=4.,
                         source_sensor_anchor=sensor, extra_sensor_ranges=[extra])
            dataset['sweeps'].append(dict(fixed_anchors=[0,4], fixed_lengths=delta[[0,4]].tolist(),
                drive_anchor=1, sensor_anchor=3, metadata={'sensor_force_profile':profiled}, data_points=[point]))
    lengths = dataset_line_lengths(dataset)['lengths_mm']
    corrected = consistency_residuals(anchors, lengths, np.zeros(5), stretch=dataset_stretch(dataset))
    assert np.max(abs(corrected)) < 1e-8
    shifted = shift_dataset_home_offsets(dataset, [0,0,1.25,0,0])
    before = dataset['sweeps'][0]['data_points'][0]['extra_sensor_ranges'][0]
    after = shifted['sweeps'][0]['data_points'][0]['extra_sensor_ranges'][0]
    assert after['length_mm'] - before['length_mm'] == pytest.approx(1.25)
    assert after['length_mu_mm'] - before['length_mu_mm'] == pytest.approx(1.25)
    assert after['force_n'] == before['force_n']


@pytest.mark.parametrize("machine_type", ["hangprinter_3", "hangprinter_4"])
def test_equal_strain_home_reference_reaches_the_second_fit_once(machine_type):
    target = 2.0
    stiffness = 20000.0
    guy = np.array([500., 400., 300., 200.])
    advantage = np.array([2., 2., 2., 4.])
    offsets = target / stiffness * (np.linalg.norm(ANCHORS, axis=1) + guy / advantage)
    offsets[3] = 1.5  # The weight-bearing top line has an independent fitted offset.
    data = {**_dataset(offsets), "machine_type": machine_type}
    data["config"]["m666_before_data_collection"] = {
        "S": stiffness, "U": advantage.tolist(), "Y": guy.tolist(),
    }
    for sweep in data["sweeps"]:
        sweep["metadata"] = {"sensor_force_profile": True, "strand_tension_n": target}

    result = _fit(data, fit_home_offsets=True)
    assert result["home_offsets_mm"] == pytest.approx(offsets, abs=0.01)
    refit = _fit(shift_dataset_home_offsets(data, result["home_offsets_mm"]), fit_home_offsets=False)
    assert np.max(np.abs(refit["anchors"] - ANCHORS)) < 0.05


def test_rejected_point_preserves_physical_spool_winding_history_under_varying_tension():
    from autocal.flex import FlexModel, extract_spool_history, spool_rest_correction_mm
    from autocal.pose_fit import consistency_residuals, dataset_stretch, fit_point_positions

    anchors = ANCHORS
    m666 = {
        "S": 20000.0,
        "W": 0.081,
        "U": [1.0, 1.0, 1.0, 1.0],
        "N": [1.0, 1.0, 1.0, 1.0],
        "Y": [500.0, 500.0, 500.0, 400.0],
        "R": [30.0, 30.0, 30.0, 30.0],
        "K": 0.015,
        "V": 1,
    }
    home = np.linalg.norm(anchors, axis=1)
    # Four sweep points with strongly nonlinearly varying sensor tension (2 -> 18 -> 3 -> 14 N).
    # Rejecting point 1 from the geometric fit must NOT alter the LIFO spool winding integral
    # for subsequent points 2 and 3 because point 1 still physically occurred on the machine.
    sensor_forces = [2.0, 18.0, 3.0, 14.0]
    positions = [
        np.array([-200.0, 150.0, 100.0]),
        np.array([-100.0, 120.0, 150.0]),
        np.array([50.0, 90.0, 200.0]),
        np.array([200.0, 60.0, 250.0]),
    ]
    raw_lengths = np.array([np.linalg.norm(anchors - p, axis=1) - home for p in positions], dtype=float)
    points = []
    for k, (row, force) in enumerate(zip(raw_lengths, sensor_forces)):
        points.append({
            "l_drive": float(row[1]),
            "l_sensor": float(row[2]),
            "sensor_force_n": float(force),
        })
    dataset = {
        "machine_type": "hangprinter_3",
        "num_anchors": 4,
        "dimensions": 3,
        "config": {
            "m666_before_data_collection": m666,
            "force_tuning": {"force_low_n": 0.2, "pullout_force_n": 4.0},
        },
        "sweeps": [{
            "id": "sweep_001",
            "fixed_anchors": [0, 3],
            "fixed_lengths": [float(raw_lengths[0, 0]), float(raw_lengths[0, 3])],
            "drive_anchor": 1,
            "sensor_anchor": 2,
            "metadata": {
                "spool_reserves": [{"sensor_payout_mm": float(np.max(raw_lengths[:, 2]) + 300.0)}],
                "direction_forces": [{"pullout_force_n": 4.0}],
            },
            "data_points": points,
        }],
    }
    stretch = dataset_stretch(dataset)
    assert stretch is not None and stretch["model"].has_spool_physics
    lengths = dataset_line_lengths(dataset)["lengths_mm"]
    kept = np.array([True, False, True, True])
    masked = np.where(kept[:, None], lengths, np.nan)

    # First verify that naively skipping row 1 (without history_lengths_mm) DOES change rows 2..3
    # because sensor tension varies nonlinearly across row 1.
    _, abs_full = fit_point_positions(anchors, lengths, np.zeros(4), stretch=stretch)
    _, abs_naive = fit_point_positions(anchors, masked, np.zeros(4), stretch=stretch)
    assert not np.allclose(abs_naive[[2, 3], 2], abs_full[[2, 3], 2], atol=1e-6)

    # With physical history preserved via history_lengths_mm, kept rows 0, 2, 3 are bit-for-bit identical.
    _, abs_preserved = fit_point_positions(
        anchors, masked, np.zeros(4), stretch=stretch, history_lengths_mm=lengths
    )
    np.testing.assert_allclose(abs_preserved[[0, 2, 3], :], abs_full[[0, 2, 3], :], atol=1e-12)

    res_full = consistency_residuals(anchors, lengths, np.zeros(4), stretch=stretch)
    res_preserved = consistency_residuals(
        anchors, masked, np.zeros(4), stretch=stretch, history_lengths_mm=lengths
    )
    assert np.all(res_preserved[1] == 0.0)
    np.testing.assert_allclose(res_preserved[[0, 2, 3], :], res_full[[0, 2, 3], :], atol=1e-12)


def test_point_friction_sensitivity_and_sensor_force_offset_guard():
    """Friction sensitivity computes finite amplification, and sensor_force_offset_n stays 0 on clean data."""
    from autocal.pose_fit import dataset_stretch, point_friction_sensitivity

    anchors = np.array([
        [0.0, -1900.0, -280.0],
        [1645.4, 950.0, -280.0],
        [-1645.4, 950.0, -280.0],
        [0.0, 0.0, 1900.0],
    ], dtype=float)
    home = np.linalg.norm(anchors, axis=1)
    m666 = {
        "S": 20000.0, "U": [1, 1, 1, 1], "N": [1, 1, 1, 1],
        "Y": [200.0, 200.0, 200.0, 200.0], "W": 0.5,
        "K": 0.015, "V": 1, "R": [30.0, 30.0, 30.0, 30.0],
    }
    positions = [
        np.array([250.0, -120.0, 50.0]),
        np.array([-200.0, 180.0, 120.0]),
        np.array([100.0, 240.0, 420.0]),
        np.array([-160.0, -210.0, 380.0]),
    ]
    forces = [3.0, 5.0, 2.0, 6.0]
    raw = np.array([np.linalg.norm(anchors - p, axis=1) - home for p in positions], dtype=float)
    dataset = {
        "machine_type": "hangprinter_3",
        "num_anchors": 4,
        "dimensions": 3,
        "config": {
            "m666_before_data_collection": m666,
            "force_tuning": {"force_low_n": 0.2, "force_mid_n": 0.5, "force_max_n": 10.0},
        },
        "sweeps": [{
            "id": "sweep_001",
            "fixed_anchors": [0, 3],
            "fixed_lengths": [float(raw[0, 0]), float(raw[0, 3])],
            "drive_anchor": 1,
            "sensor_anchor": 2,
            "metadata": {"sensor_force_profile": True, "strand_tension_n": 3.0},
            "data_points": [
                {"l_drive": float(r[1]), "l_sensor": float(r[2]), "sensor_force_n": float(f)}
                for r, f in zip(raw, forces)
            ],
        }],
    }
    stretch = dataset_stretch(dataset)
    lengths = dataset_line_lengths(dataset)["lengths_mm"]
    sens = point_friction_sensitivity(anchors, lengths, np.zeros(4), stretch)
    assert sens["tension_amplification"].shape == (4,)
    assert np.all(np.isfinite(sens["tension_amplification"]))
    assert np.all(sens["tension_amplification"] >= 1.0)
    assert np.all(sens["stretch_sensitivity_mm_per_n"] > 0.0)

    # On clean data (no force bias), significance guard keeps sensor_force_offset_n == 0.0.
    res = fit_pose_least_squares(
        dataset, anchors,
        fit_home_offsets=False,
        home_offset_prior_sigma_mm=5.0,
        fit_sensor_force_offset=True,
    )
    assert res["sensor_force_offset_n"] == 0.0
    assert res["physical_model"].sensor_force_offset_active is False


def test_force_offset_physical_model_coherence_across_varpro_info_jackknife_and_planning(tmp_path):
    """Reported dF, VarPro, Fisher information/covariance, jackknife, and planning all share one physical model."""
    import json
    from autocal.anchor_uncertainty import plan_anchor_uncertainty
    from autocal.fit_stage import fit_ellipse_dataset
    from autocal.planning_pass import plan_ellipse_sweep
    from autocal.pose_fit import PosePhysicalModel, apply_sensor_force_offset, dataset_stretch, fit_point_positions
    from autocal.pose_planning import point_joint_stretch_information, pose_information
    from autocal.stretch_varpro import fit_pose_varpro

    anchors = np.array([
        [0.0, -1900.0, -280.0],
        [1645.4, 950.0, -280.0],
        [-1645.4, 950.0, -280.0],
        [0.0, 0.0, 1900.0],
    ], dtype=float)
    home = np.linalg.norm(anchors, axis=1)
    m666 = {
        "S": 6000.0, "U": [1, 1, 1, 1], "N": [1, 1, 1, 1],
        "Y": [200.0, 200.0, 200.0, 200.0], "W": 0.4,
        "K": 0.0, "V": 0, "R": [30.0, 30.0, 30.0, 30.0], "T": [1e-6, 0.0, 0.0, 0.0],
    }
    true_df = 2.0
    sweep_specs = [
        ([0, 3], 1, 2, [-250.0, 0.0]),
        ([1, 3], 2, 0, [-250.0, 0.0]),
        ([2, 3], 0, 1, [-250.0, 0.0]),
        ([0, 3], 1, 2, [-250.0, -100.0]),
        ([1, 3], 2, 0, [-250.0, -100.0]),
    ]
    from autocal.active_learning import SweepConfig
    from autocal.pose_planning import predict_sweep_positions
    real_sweeps = []
    for sw_i, (fixed, drive, sensor, fixed_l_motor) in enumerate(sweep_specs):
        cfg = SweepConfig(
            fixed_anchors=list(fixed),
            fixed_deltas_mm=list(fixed_l_motor),
            drive_anchor=drive,
            sensor_anchor=sensor,
        )
        pos_arr = predict_sweep_positions(anchors, cfg, 6, 0.05)
        f_cmds = np.linspace(1.2, 5.5, len(pos_arr))
        motor_pts = []
        for p, f_cmd in zip(pos_arr, f_cmds):
            p_cur = p.copy()
            for _ in range(8):
                dist = np.linalg.norm(anchors - p_cur, axis=1)
                dirs = (anchors - p_cur) / dist[:, None]
                unk = [i for i in range(4) if i != sensor]
                rhs = np.array([0.0, 0.0, m666["W"] * 9.81]) - (f_cmd + true_df) * dirs[sensor]
                t_all = np.zeros(4)
                t_all[sensor] = f_cmd + true_df
                t_all[unk] = np.maximum(np.linalg.solve(dirs[unk].T, rhs), 0.0)
                st = (t_all / m666["S"]) * (dist + 200.0)
                err_f = (dist[fixed] - home[fixed] - st[fixed]) - np.asarray(fixed_l_motor)
                j_f = -dirs[fixed]
                p_cur += np.linalg.lstsq(j_f, -err_f, rcond=None)[0]
            dist = np.linalg.norm(anchors - p_cur, axis=1)
            dirs = (anchors - p_cur) / dist[:, None]
            unk = [i for i in range(4) if i != sensor]
            rhs = np.array([0.0, 0.0, m666["W"] * 9.81]) - (f_cmd + true_df) * dirs[sensor]
            t_all = np.zeros(4)
            t_all[sensor] = f_cmd + true_df
            t_all[unk] = np.maximum(np.linalg.solve(dirs[unk].T, rhs), 0.0)
            st = (t_all / m666["S"]) * (dist + 200.0)
            dl_motor = dist - home - st
            motor_pts.append({
                "l_drive": float(dl_motor[drive]),
                "l_sensor": float(dl_motor[sensor]),
                "sensor_force_n": float(f_cmd),
            })
        real_sweeps.append({
            "id": f"sweep_{sw_i + 1:03d}",
            "fixed_anchors": list(fixed),
            "fixed_lengths": list(fixed_l_motor),
            "drive_anchor": drive,
            "sensor_anchor": sensor,
            "metadata": {"sensor_force_profile": True, "strand_tension_n": 3.0},
            "data_points": motor_pts,
        })

    ds_path = tmp_path / "biased_df.json"
    dataset = {
        "version": "1.0",
        "machine_type": "hangprinter_3",
        "num_anchors": 4,
        "dimensions": 3,
        "config": {
            "m666_before_data_collection": m666,
            "force_tuning": {"force_low_n": 0.2, "force_mid_n": 0.5, "force_max_n": 10.0},
        },
        "sweeps": real_sweeps,
    }
    ds_path.write_text(json.dumps(dataset))

    common = dict(
        solve_restarts=1, solve_iterations=50, solve_optimizer="lbfgsb",
        pointwise_residual_mode="sampson", pointwise_filtering=True,
        pointwise_global_mad=True, sweep_wise_filtering=True,
        sweep_metric="outlier_ratio", use_noise_mean=False, sigma_source="auto",
        robust_debug=False, residuals_csv=None, generate_report=False,
        find_radii="off", find_buildup_factor="off", base_radii=None, buildup_factor=None,
        r0_bounds=None, b_bounds=None, r0_prior_sigma_mm=None, b_prior_sigma=None,
        spool_outer_iters=1, theta0_mode="zero", line_width=0.0, sigma_floor_mm=None,
        fd_eps_mm=1.0, regularization=1e-6, collector_args=(),
        fit_home_offsets=False, fit_stretch_varpro=False, initial_guess=anchors,
    )
    fit_no_df = fit_ellipse_dataset(ds_path, fit_sensor_force_offset=False, **common)
    fit_with_df = fit_ellipse_dataset(ds_path, fit_sensor_force_offset=True, **common)

    model = fit_with_df["physical_model"]
    assert isinstance(model, PosePhysicalModel)
    assert model.fit_sensor_force_offset is True
    assert model.sensor_force_offset_active is True
    assert model.sensor_force_offset_n == pytest.approx(true_df, abs=0.25)
    assert fit_with_df["sensor_force_offset_n"] == pytest.approx(model.sensor_force_offset_n)
    assert fit_with_df["pose_fit"]["rms_mm"] < 0.25 * fit_no_df["pose_fit"]["rms_mm"]

    # 1. Information matrix, covariance & confidence intervals are geometry-only (mm) with dF
    # Schur-marginalized out; noise_metrics["params"] counts dF and force std is reported separately in N.
    assert fit_with_df["info"].shape == fit_no_df["info"].shape
    assert fit_with_df["covariance"].shape == fit_no_df["covariance"].shape
    assert len(fit_with_df["confidence_intervals"]["std_mm"]) == fit_no_df["info"].shape[0]
    assert fit_with_df["calibration"]["details"]["noise_metrics"]["params"] == fit_with_df["info"].shape[0] + 1
    assert fit_no_df["sensor_force_offset_std_n"] is None
    assert fit_with_df["sensor_force_offset_std_n"] is not None
    assert np.isfinite(fit_with_df["sensor_force_offset_std_n"]) and fit_with_df["sensor_force_offset_std_n"] > 0.0
    assert fit_with_df["sensor_force_offset_ci95_n"] == pytest.approx(
        1.96 * fit_with_df["sensor_force_offset_std_n"], rel=1e-9,
    )
    # Cross-check exact block-matrix marginalization identity against explicit joint inverse.
    from autocal.pose_planning import pose_information
    obs_len_check = dataset_line_lengths(dataset, use_noise_mean=False)["lengths_mm"]
    base_st_check = dataset_stretch(dataset, spring_k_multiplier=model.spring_k_multiplier)
    sigma_check = float(fit_with_df["pose_fit"]["robust_scale_mm"])
    info_full = pose_information(
        fit_with_df["anchors"], obs_len_check, machine_type="hangprinter_3",
        sigma_mm=sigma_check, stretch=base_st_check,
        sensor_force_offset_n=model.sensor_force_offset_n, include_sensor_force_offset=True,
    )
    keep_idx = list(range(info_full.shape[0] - 2)) + [info_full.shape[0] - 1]
    info_full = info_full[np.ix_(keep_idx, keep_idx)]
    info_full[-1, -1] += 1.0 / (model.sensor_force_offset_prior_sigma_n ** 2)
    info_full_reg = info_full.copy()
    info_full_reg[:-1, :-1] += 1e-6 * np.eye(info_full.shape[0] - 1)
    cov_joint_exact = np.linalg.inv(info_full_reg)
    np.testing.assert_allclose(fit_with_df["covariance"], cov_joint_exact[:-1, :-1], rtol=1e-5, atol=1e-8)
    cov_scale = float(fit_with_df["covariance_scale"])
    expected_df_std_n = float(np.sqrt(cov_joint_exact[-1, -1] * cov_scale))
    assert fit_with_df["sensor_force_offset_std_n"] == pytest.approx(expected_df_std_n, rel=1e-5)

    # 2. VarPro invoked explicitly with sensor_force_offset_n=0.0 never leaks a stale offset from baseline.
    vp_zero = fit_pose_varpro(
        dataset, {**fit_with_df["pose_fit"], "rms_mm": 0.05},
        use_noise_mean=False, allow_ripple=False, sensor_force_offset_n=0.0,
    )
    if vp_zero is not None:
        assert vp_zero["sensor_force_offset_n"] == 0.0

    # 3. Sweep jackknife consumes physical_model (refits subsets with fit_sensor_force_offset=True and same k_mult).
    import autocal.anchor_uncertainty as au
    seen_jk_kwargs = []
    orig_fit = au.fit_pose_least_squares
    def _spy_fit(*args, **kwargs):
        seen_jk_kwargs.append(dict(kwargs))
        return orig_fit(*args, **kwargs)
    au.fit_pose_least_squares = _spy_fit
    try:
        jk_details = au.plan_anchor_uncertainty_details(fit_with_df)
    finally:
        au.fit_pose_least_squares = orig_fit
    jk_mm = jk_details["uncertainty_mm"]
    assert jk_details["uncertainty_scope"] == "fixed_stiffness"
    assert len(seen_jk_kwargs) == len(sweep_specs)
    assert all(kw["fit_sensor_force_offset"] is True for kw in seen_jk_kwargs)
    assert all(kw["spring_k_multiplier"] == pytest.approx(model.spring_k_multiplier) for kw in seen_jk_kwargs)
    assert jk_mm is not None and np.isfinite(jk_mm)
    assert jk_mm < 1.0

    # 4. Active sweep planning uses force-offset-adjusted stretch and includes dF in Schur information.
    obs_len = dataset_line_lengths(dataset, use_noise_mean=False)["lengths_mm"]
    st_adj = apply_sensor_force_offset(dataset_stretch(dataset), model.sensor_force_offset_n)
    from autocal.stretch_varpro import dataset_stretch_basis
    basis_adj = dataset_stretch_basis(dataset, obs_len, use_noise_mean=False)
    basis_adj = {**basis_adj, "forces": np.maximum(basis_adj["forces"] + model.sensor_force_offset_n, 0.05)}
    pos_adj, _ = fit_point_positions(fit_with_df["anchors"], obs_len, np.zeros(4), stretch=st_adj)
    j_no_df = point_joint_stretch_information(
        fit_with_df["anchors"], obs_len, pos_adj, machine_type="hangprinter_3",
        sigma_mm=0.05, stretch_basis=basis_adj, include_sensor_force_offset=False,
    )
    j_with_df = point_joint_stretch_information(
        fit_with_df["anchors"], obs_len, pos_adj, machine_type="hangprinter_3",
        sigma_mm=0.05, stretch_basis=basis_adj, include_sensor_force_offset=True,
    )
    assert j_with_df.shape[0] == j_no_df.shape[0] + 1
    planned = plan_ellipse_sweep(fit_with_df, ds_path, candidate_deltas=[-200.0, 0.0], top_k=2)
    assert planned["physical_model"] == model


def test_fit_stage_preserves_skipped_home_offsets_and_uncertainty_scope(tmp_path):
    """fit_stage must not overwrite a skipped home-offset decision from requested CLI flags,
    and jackknife must distinguish conditional vs full fold-stiffness uncertainty."""
    import json
    from autocal.anchor_uncertainty import (
        fold_information_ratios,
        plan_anchor_uncertainty_details,
    )
    from autocal.dataset_roles import measurement_groups
    from autocal.fit_stage import fit_ellipse_dataset
    from autocal.pose_fit import PosePhysicalModel

    anchors = np.array([
        [0.0, -1900.0, -280.0],
        [1645.45, 950.0, -280.0],
        [-1645.45, 950.0, -280.0],
        [0.0, 0.0, 1900.0],
    ], dtype=float)
    home = np.linalg.norm(anchors, axis=1)
    # All 3 sweeps hold anchor D fixed at the exact same length -> D home offset is undetermined!
    sweeps = []
    for sw_i, (fixed, drive, sensor) in enumerate([
        ([0, 3], 1, 2),
        ([1, 3], 2, 0),
        ([2, 3], 0, 1),
    ]):
        pts = []
        angles = np.linspace(-0.4, 0.4, 8)
        for ang in angles:
            # Stay on the exact sphere around anchor D at radius home[3]
            pos = np.array([250.0 * np.sin(ang + 0.5 * sw_i), 250.0 * np.cos(ang + 0.5 * sw_i), 0.0])
            pos[2] = anchors[3, 2] - np.sqrt(max(home[3] ** 2 - pos[0] ** 2 - pos[1] ** 2, 1.0))
            dl = np.linalg.norm(pos[None, :] - anchors, axis=1) - home
            pts.append({
                "l_drive": float(dl[drive]),
                "l_sensor": float(dl[sensor]),
            })
        sweeps.append({
            "id": f"sweep_{sw_i + 1:03d}",
            "fixed_anchors": fixed,
            "fixed_lengths": [0.0, 0.0],
            "drive_anchor": drive,
            "sensor_anchor": sensor,
            "data_points": pts,
        })

    ds_path = tmp_path / "undetermined_home.json"
    dataset = {
        "version": "1.0",
        "machine_type": "hangprinter_3",
        "num_anchors": 4,
        "dimensions": 3,
        "sweeps": sweeps,
    }
    ds_path.write_text(json.dumps(dataset))

    fit = fit_ellipse_dataset(
        ds_path,
        solve_restarts=1, solve_iterations=40, solve_optimizer="lbfgsb",
        pointwise_residual_mode="sampson", pointwise_filtering=True,
        pointwise_global_mad=True, sweep_wise_filtering=True,
        sweep_metric="outlier_ratio", use_noise_mean=False, sigma_source="auto",
        robust_debug=False, residuals_csv=None, generate_report=False,
        find_radii="off", find_buildup_factor="off", base_radii=None, buildup_factor=None,
        r0_bounds=None, b_bounds=None, r0_prior_sigma_mm=None, b_prior_sigma=None,
        spool_outer_iters=1, theta0_mode="zero", line_width=0.0, sigma_floor_mm=None,
        fd_eps_mm=1.0, regularization=1e-6, collector_args=(),
        fit_home_offsets=True, fit_stretch_varpro=False, initial_guess=anchors,
    )
    # Home offsets were unobservable and skipped -> physical_model & info must reflect False!
    assert fit["physical_model"].fit_home_offsets is False
    assert fit["home_offsets_fitted"] is False
    from autocal.theoretical_ellipse import anchors_matrix_to_opt_vec
    expected_geom_params = anchors_matrix_to_opt_vec(anchors, "hangprinter_3").size
    assert fit["info"].shape[0] == expected_geom_params

    # fold_information_ratios with physical_model matches anchor shape and is finite.
    groups = measurement_groups(dataset)
    ratios = fold_information_ratios(dataset, fit["anchors"], groups, use_noise_mean=False, physical_model=fit["physical_model"])
    assert ratios.shape == (len(groups), 4, 3)
    assert np.all(np.isfinite(ratios))

    # Distinguishing conditional vs fold-stiffness-given-full-geometry vs missing-probe-fold scope.
    cond_model = PosePhysicalModel(
        spring_k_multiplier=0.8,
        fit_home_offsets=False,
        use_noise_mean=False,
        stiffness_estimated=True,
        compliance_estimator="settled",
    )
    plan_cond = {**fit, "physical_model": cond_model}
    det_cond = plan_anchor_uncertainty_details(plan_cond, reestimate_stiffness=False)
    assert det_cond["uncertainty_scope"] == "conditional_on_full_stiffness"
    assert det_cond["stiffness_conditioned_on_full_geometry"] is True
    assert det_cond["fold_stiffness_reestimated"] == 0

    # When only one sweep has a probe, leaving out that sweep yields fold_est=None -> MUST fall back
    # to k=1.0 (unestimated) rather than leaking full-dataset k=0.8 into the missing-probe fold!
    import autocal.anchor_uncertainty as au
    ds_single_probe = json.loads(json.dumps(dataset))
    dummy_probe = {"sensor_anchor": 2, "levels": [{"force_n": 1.0}, {"force_n": 2.0}]}
    ds_single_probe["sweeps"][0]["metadata"] = {"compliance_probes": [dummy_probe]}
    seen_ks = []
    orig_fit = au.fit_pose_least_squares
    orig_est = au.estimate_compliance_scale
    def _mock_est(sub, *_a, **_kw):
        has_p = any((sw.get("metadata") or {}).get("compliance_probes") for sw in sub.get("sweeps", []))
        return {"spring_k_multiplier": 0.82} if has_p else None
    def _spy_fit(*args, **kwargs):
        seen_ks.append(float(kwargs.get("spring_k_multiplier", 1.0)))
        return orig_fit(*args, **kwargs)
    au.estimate_compliance_scale = _mock_est
    au.fit_pose_least_squares = _spy_fit
    try:
        det_missing = au.sweep_jackknife_details(
            ds_single_probe, fit["anchors"], physical_model=cond_model, reestimate_stiffness=True,
        )
    finally:
        au.estimate_compliance_scale = orig_est
        au.fit_pose_least_squares = orig_fit
    assert det_missing["uncertainty_scope"] == "fold_stiffness_with_missing_probe_folds"
    assert det_missing["folds_missing_stiffness"] == 1
    assert det_missing["fold_stiffness_reestimated"] == 2
    assert det_missing["stiffness_conditioned_on_full_geometry"] is True
    assert seen_ks == pytest.approx([1.0, 0.82, 0.82])

    # When every fold has probes: given_full_geometry vs independent scope labels are distinct.
    ds_all_probe = json.loads(json.dumps(dataset))
    for sw in ds_all_probe["sweeps"]:
        sw["metadata"] = {"compliance_probes": [{"sensor_anchor": sw["sensor_anchor"], "levels": [{"force_n": 1.0}, {"force_n": 2.0}]}]}
    au.estimate_compliance_scale = lambda sub, *_a, **_kw: {"spring_k_multiplier": 0.81}
    try:
        det_cond_geom = au.sweep_jackknife_details(
            ds_all_probe, fit["anchors"], physical_model=cond_model, reestimate_stiffness=True,
        )
        det_indep = au.sweep_jackknife_details(
            ds_all_probe, fit["anchors"], physical_model=cond_model, reestimate_stiffness="independent",
        )
    finally:
        au.estimate_compliance_scale = orig_est
    assert det_cond_geom["uncertainty_scope"] == "fold_stiffness_given_full_geometry"
    assert det_cond_geom["stiffness_conditioned_on_full_geometry"] is True
    assert det_indep["uncertainty_scope"] == "full_independent_fold_stiffness"
    assert det_indep["stiffness_conditioned_on_full_geometry"] is False
