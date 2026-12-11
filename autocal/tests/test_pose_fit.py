import json
from pathlib import Path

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


def _trace_each_point(dataset, raw_lengths, sensor_forces, sensor):
    """Give `dataset` a collector trace with one encoder read per point (mm_per_degree 1)."""
    num = len(raw_lengths)
    forces = [[float(f) if axis == sensor else None for f in sensor_forces] for axis in range(raw_lengths.shape[1])]
    dataset["config"]["mm_per_degree"] = [1.0] * raw_lengths.shape[1]
    dataset["spool_trace"] = [{
        "session_id": "s1", "mm_per_degree": [1.0] * raw_lengths.shape[1], "encoder_rezeroed": False,
        "read_count": num, "read": list(range(num)), "time_ms": [1000.0 * (k + 1) for k in range(num)],
        "angles_deg": [[float(v) for v in axis] for axis in np.asarray(raw_lengths).T], "forces_n": forces,
    }]
    for k, point in enumerate(dataset["sweeps"][0]["data_points"]):
        point.update(spool_trace_session="s1", spool_trace_reads=k + 1)


def _spool_dataset(sensor_forces, positions, *, traced=True):
    m666 = {"S": 20000.0, "W": 0.081, "U": [1.0] * 4, "N": [1.0] * 4, "Y": [500.0, 500.0, 500.0, 400.0],
            "R": [30.0] * 4, "K": 0.015, "V": 1}
    raw_lengths = np.array([np.linalg.norm(ANCHORS - p, axis=1) - np.linalg.norm(ANCHORS, axis=1) for p in positions])
    points = [{"l_drive": float(row[1]), "l_sensor": float(row[2]), "sensor_force_n": float(force),
               "clock_time_ms": 1000.0 * (k + 1)}
              for k, (row, force) in enumerate(zip(raw_lengths, sensor_forces))]
    dataset = {
        "machine_type": "hangprinter_3", "num_anchors": 4, "dimensions": 3,
        "config": {"m669": {k: row.tolist() for k, row in zip("ABCD", ANCHORS)},
                   "m666_before_data_collection": m666, "force_tuning": {"force_low_n": 0.2}},
        "sweeps": [{"id": "sweep_001", "fixed_anchors": [0, 3],
                    "fixed_lengths": [float(raw_lengths[0, 0]), float(raw_lengths[0, 3])],
                    "drive_anchor": 1, "sensor_anchor": 2, "data_points": points}],
    }
    if traced:
        _trace_each_point(dataset, raw_lengths, sensor_forces, 2)
    return dataset, raw_lengths


def test_rejected_point_preserves_physical_spool_winding_history_under_varying_tension():
    from autocal.pose_fit import consistency_residuals, dataset_stretch, fit_point_positions

    # Sensor tension varies nonlinearly (2 -> 18 -> 3 -> 14 N). Rejecting point 1 from the
    # geometric fit must not alter the winding history of points 2 and 3: it still happened.
    positions = [np.array([-200.0, 150.0, 100.0]), np.array([-100.0, 120.0, 150.0]),
                 np.array([50.0, 90.0, 200.0]), np.array([200.0, 60.0, 250.0])]
    dataset, _ = _spool_dataset([2.0, 18.0, 3.0, 14.0], positions)
    stretch = dataset_stretch(dataset)
    assert stretch is not None and np.any(stretch["spool_correction_mm"][:, 2])
    lengths = dataset_line_lengths(dataset)["lengths_mm"]
    masked = np.where(np.array([True, False, True, True])[:, None], lengths, np.nan)
    _, abs_full = fit_point_positions(ANCHORS, lengths, np.zeros(4), stretch=stretch)
    _, abs_masked = fit_point_positions(ANCHORS, masked, np.zeros(4), stretch=stretch)
    np.testing.assert_allclose(abs_masked[[0, 2, 3], :], abs_full[[0, 2, 3], :], atol=1e-12)
    res_full = consistency_residuals(ANCHORS, lengths, np.zeros(4), stretch=stretch)
    res_masked = consistency_residuals(ANCHORS, masked, np.zeros(4), stretch=stretch)
    assert np.all(res_masked[1] == 0.0)
    np.testing.assert_allclose(res_masked[[0, 2, 3], :], res_full[[0, 2, 3], :], atol=1e-12)


def _traced_spool_dataset():
    """Two points at 5 N after the sensor wound 300 mm at 20 N, with the collector's trace.

    Reads 1 and 2 repeat the clock tick of read 0; read 4 is an unstored still read.
    """
    from autocal.pose_fit import dataset_stretch

    positions = [np.array([0.0, 0.0, 100.0]), np.array([0.0, 0.0, 200.0])]
    dataset, raw = _spool_dataset([5.0, 5.0], positions)
    detour = raw[0, 2] - 300.0
    rows = [[0.0] * 4, [0.0, 0.0, detour, 0.0], [*raw[0]], [*raw[1]]]
    forces = [[None] * 4, [None, None, 20.0, None], [None, None, 5.0, None], [None, None, 5.0, None]]
    dataset["config"]["mm_per_degree"] = [1.0] * 4
    dataset["spool_trace"] = [{
        "session_id": "s1", "mm_per_degree": [1.0] * 4, "encoder_rezeroed": False, "read_count": 6,
        "read": [0, 1, 2, 5], "time_ms": [0.0, 0.0, 0.0, 2000.0],
        "angles_deg": [list(axis) for axis in zip(*rows)], "forces_n": [list(axis) for axis in zip(*forces)],
    }]
    for point, reads in zip(dataset["sweeps"][0]["data_points"], (4, 6)):
        point.update(spool_trace_session="s1", spool_trace_reads=reads)
    return dataset, [(detour, 20.0), (raw[0, 2], 5.0), (raw[1, 2], 5.0)], dataset_stretch(dataset)["model"]


def test_collector_trace_replaces_point_history():
    from autocal.flex import SpoolStack
    from autocal.pose_fit import dataset_stretch

    dataset, moves, model = _traced_spool_dataset()
    stack = SpoolStack()
    expected = []
    for length, force in moves:
        stack.move(length, model.spool_rho(np.array([force]), axis=2)[0])
        expected.append(stack.correction_mm)
    np.testing.assert_allclose(dataset_stretch(dataset)["spool_correction_mm"][:, 2], expected[1:])


def test_spool_force_summary_distinguishes_commanded_and_measured_sources():
    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

    dataset, _, _ = _traced_spool_dataset()
    # Row 0 has all 4 axes None (> dims=3 -> "missing"); rows 1..3 have 1 known command + 3 None (-> "estimated").
    # The trace has no command_outcomes, so every setpoint rests on the request alone.
    anchors = np.asarray(list(dataset["config"]["m669"].values()))
    cmd_only = dataset_spool_force_summary(dataset, anchors=anchors)
    assert cmd_only["direction_counts"] == {"proxy:command_assumed": 3, "estimated": 9, "missing": 4}
    assert cmd_only["winding_counts"] == {"projected:proxy:command_assumed": 3, "projected:estimated": 9, "missing": 4}
    assert cmd_only["assumed_command_cells"] == 3

    # One reading on axis 2 of a new trailing row, whose all-None commands are then "carried".
    tr = dataset["spool_trace"][0]
    tr["clock"] = "simulation"
    tr["read"].append(6)
    tr["read_count"] = 7
    tr["time_ms"].append(2100.0)
    for ax in range(4):
        tr["angles_deg"][ax].append(tr["angles_deg"][ax][-1])
        tr["forces_n"][ax].append(None)
    rows = [[None] * 4, [None] * 4, [None, None, 6.2, None], [None] * 4, [None] * 4]
    meas = [list(axis) for axis in zip(*rows)]
    base = {"proxy:command_assumed": 3, "estimated": 9, "carried": 4, "missing": 4}

    # A3: an untyped legacy reading declares neither station nor source. It is reported and never replayed.
    tr["measured_forces_n"] = meas
    legacy = dataset_spool_force_summary(dataset, anchors=anchors)
    assert legacy["direction_counts"] == base and legacy["unknown_station_readings"] == 1
    del tr["measured_forces_n"]

    # An M569.8-style estimate is a drive-side proxy, never an observation at the mover.
    tr["force_readings"] = [_reading("nominal_direction_force", "firmware", meas, times=tr["time_ms"])]
    nominal = dataset_spool_force_summary(dataset, anchors=anchors)
    assert nominal["direction_counts"] == {**base, "proxy:command_assumed": 2, "proxy:nominal:firmware": 1}
    assert not any(label.startswith("observed:") for label in nominal["direction_counts"])
    assert nominal["readings"][0]["assumptions"] == WINDING["m569_8_inference"]["assumptions"]

    # A proximal strand reading enters at the drum and leaves the direction basis untouched.
    tr["force_readings"] = [_reading("proximal_strand_tension", "sensor", meas, times=tr["time_ms"])]
    proximal = dataset_spool_force_summary(dataset, anchors=anchors)
    assert proximal["direction_counts"] == base
    assert proximal["winding_counts"]["proximal:sensor"] == 1
    assert proximal["unknown_station_readings"] == 0


FORCE_CASES = json.loads((Path(__file__).resolve().parents[2]
                          / "tests/fixtures/kinematics/force_observation.json").read_text())
WINDING = FORCE_CASES["winding_station"]
_INSTRUMENTS = {"simulator": "native cable solver", "sensor": "synthetic load cell", "firmware": "RRF M569.8"}


def _reading(quantity, source, values, *, times=(0.0, 2000.0), **extra):
    """A force_readings stream with the provenance the contract requires (one row list per axis).

    `times` are the sample times of the rows on the "simulation" clock; by default those of
    `_winding_dataset`'s two encoder reads, so the stream is aligned with zero tolerance.
    """
    values = [list(axis) for axis in values]
    stamp = lambda per_row: [[None if v is None else t for v, t in zip(axis, per_row)] for axis in values]
    entry = {"quantity": quantity, "source": source, "instrument": _INSTRUMENTS[source], "clock": "simulation",
             "alignment_tolerance_ms": 0.0,
             "locations": [{"strand": f"axis {axis} drum leg"} for axis in range(len(values))],
             "values_n": values, "sample_time_ms": stamp(list(times))}
    if source == "simulator":
        entry.update(generation=1, sample_ids=stamp(list(range(len(values[0])))))
    if source == "sensor":
        entry["calibration"] = "synthetic, unit gain"
    if quantity == "nominal_direction_force" or source == "firmware":
        entry["inference"] = WINDING["m569_8_inference"]
    entry.update(extra)
    return entry


def _winding_dataset(forces, readings=(), legacy=None, outcomes=None, setpoints=None, clock="simulation"):
    """The audit's U=N=2 drum winding 1000 mm at one trace row (physics/force_observation.md)."""
    from autocal.flex import FlexModel

    trace = {"session_id": "a3", "read_count": 2, "read": [0, 1], "time_ms": [0.0, 2000.0], "mm_per_degree": [1.0],
             "angles_deg": [WINDING["payout_mm"]], "forces_n": [forces]}
    if clock is not None:
        trace["clock"] = clock
    if readings:
        # Each reading is (quantity, source, per-row values) with optional extra stream fields.
        trace["force_readings"] = [_reading(quantity, source, [values], **(extra[0] if extra else {}))
                                   for quantity, source, values, *extra in readings]
    if legacy is not None:
        trace["measured_forces_n"] = [legacy]
    if outcomes is not None:
        trace["command_outcomes"] = [outcomes]
    if setpoints is not None:
        trace["setpoint_outcomes"] = [setpoints]
    dataset = {"num_anchors": 1, "config": {"mm_per_degree": [1.0], "m666_before_data_collection": WINDING["m666"]},
               "sweeps": [{"data_points": [{"spool_trace_session": "a3", "spool_trace_reads": 2}]}],
               "spool_trace": [trace]}
    return dataset, FlexModel.from_m666(WINDING["m666"], num_axes=1)


def _replay(dataset, model):
    from autocal.tools.spool_replay_diagnostics import (
        instrumented_force_context, instrumented_spool_corrections, winding_tensions_with_sources,
    )
    traced, forces, sources = instrumented_force_context(dataset)
    _, labels = winding_tensions_with_sources(model, traced, forces, sources)
    return instrumented_spool_corrections(dataset, model).item(), forces[1, 0], sources[1, 0], labels[1, 0]


_F, _P, _LOSSY, _NOMINAL, _TOTAL = (WINDING[k] for k in (
    "requested_direction_force_n", "proximal_strand_n", "lossy_proximal_strand_n",
    "nominal_direction_force_n", "total_direction_force_n"))


@pytest.mark.parametrize("forces, readings, expected, winding_label", [
    ([_F, _F], (), "expected_deficit_mm", "projected:proxy:command_assumed"),
    ([_F, _F], [("proximal_strand_tension", "sensor", [_P, _P])], "expected_deficit_mm", "proximal:sensor"),
    ([None, None], [("proximal_strand_tension", "simulator", [_P, _P])], "expected_deficit_mm", "proximal:simulator"),
    ([None, None], [("nominal_direction_force", "firmware", [_NOMINAL, _NOMINAL])], "expected_deficit_mm",
     "projected:proxy:nominal:firmware"),
    ([_F, _F], [("proximal_strand_tension", "sensor", [_LOSSY, _LOSSY])], "expected_lossy_deficit_mm", "proximal:sensor"),
    ([_F, _F], [("total_direction_force", "sensor", [_TOTAL, _TOTAL])], "expected_deficit_mm",
     "projected:proxy:command_assumed"),
], ids=["command-proxy", "proximal-sensor", "proximal-simulator", "m569.8-proxy", "proximal-below-command",
        "mover-force-not-wound"])
def test_winding_replays_each_force_at_its_station(forces, readings, expected, winding_label):
    """A3: an 80 N direction command and a 20 N proximal reading describe the same U=N=2 loading."""
    dataset, model = _winding_dataset(forces, readings)
    deficit, _, _, label = _replay(dataset, model)
    assert deficit == pytest.approx(WINDING[expected], rel=1e-12)
    assert deficit != pytest.approx(WINDING["conflated_deficit_mm"], rel=1e-3)
    assert deficit != pytest.approx(WINDING["b1_conflated_deficit_mm"], rel=1e-3)
    assert label == winding_label


def test_calibration_winding_ignores_all_instrument_streams():
    from autocal.spool_replay import dataset_spool_corrections

    for source in ("simulator", "sensor"):
        readings = [("proximal_strand_tension", source, [_LOSSY, _LOSSY]),
                    ("total_direction_force", source, [_TOTAL, _TOTAL])]
        for commands in ([_F, _F], [None, None]):
            assert dataset_spool_corrections(*_winding_dataset(commands, readings)).item() == (
                dataset_spool_corrections(*_winding_dataset(commands)).item())
    # No command or recoverable geometry: fall back to the assumed prewound density.
    assert dataset_spool_corrections(*_winding_dataset([None, None])).item() == 0.0


def test_nominal_estimate_stays_a_proxy_next_to_an_observed_mover_force():
    """Review case: M569.8 reports 80 N, the drum strand carries 20 N, the distal strand 17 N, the mover 68 N."""
    readings = [("nominal_direction_force", "firmware", [_NOMINAL, _NOMINAL]),
                ("total_direction_force", "sensor", [_TOTAL, _TOTAL])]
    deficit, direction, source, label = _replay(*_winding_dataset([_F, _F], readings))
    assert (direction, source) == (_TOTAL, "observed:sensor")
    assert (deficit, label) == (pytest.approx(WINDING["expected_deficit_mm"], rel=1e-12),
                                "projected:proxy:nominal:firmware")

    deficit, direction, source, label = _replay(*_winding_dataset(
        [_F, _F], [*readings, ("proximal_strand_tension", "sensor", [_P, _P])]))
    assert (direction, source, label) == (_TOTAL, "observed:sensor", "proximal:sensor")
    assert deficit == pytest.approx(WINDING["expected_deficit_mm"], rel=1e-12)

    # Without a command, nominal estimate or proximal reading, the observed mover force is projected
    # to the drum and the label names the no-B1-loss assumption: 68 N / 4 gives the distal 17 N.
    deficit, _, _, label = _replay(*_winding_dataset([None, None], [readings[1]]))
    assert label == "projected:observed:sensor"
    assert deficit == pytest.approx(WINDING["b1_conflated_deficit_mm"], rel=1e-12)


def test_untyped_legacy_readings_are_not_replayed():
    from autocal.pose_fit import dataset_spool_corrections
    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

    dataset, model = _winding_dataset([_F, _F], legacy=[_P, _P])
    assert dataset_spool_corrections(dataset, model).item() == pytest.approx(WINDING["expected_deficit_mm"], rel=1e-12)
    summary = dataset_spool_force_summary(dataset)
    assert summary["unknown_station_readings"] == 2
    assert not any(label.startswith(("observed:", "proximal:")) for label in summary["winding_counts"])


def test_direction_and_proximal_inputs_vary_independently():
    """The mover force (equilibrium input) and the drum's strand tension are separate inputs."""
    deficits, directions = [], []
    for total in (60.0, 100.0):
        deficit, direction, _, _ = _replay(*_winding_dataset(
            [_F, _F], [("proximal_strand_tension", "sensor", [_P, _P]), ("total_direction_force", "sensor", [total, total])]))
        deficits.append(deficit)
        directions.append(direction)
    assert deficits == pytest.approx([WINDING["expected_deficit_mm"]] * 2, rel=1e-12)
    assert directions == [60.0, 100.0]

    deficit, direction, _, _ = _replay(*_winding_dataset([_F, _F], [("proximal_strand_tension", "sensor", [_LOSSY, _LOSSY])]))
    assert deficit == pytest.approx(WINDING["expected_lossy_deficit_mm"], rel=1e-12)
    assert direction == _F


@pytest.mark.parametrize("entry, message", [
    (_reading("total_direction_force", "firmware", [[_F, _F]]), "nominal_direction_force"),
    (_reading("proximal_strand_tension", "firmware", [[_P, _P]]), "nominal_direction_force"),
    ({**_reading("nominal_direction_force", "firmware", [[_F, _F]]), "inference": None}, "needs inference"),
    (_reading("nominal_direction_force", "firmware", [[_F, _F]], inference={**WINDING["m569_8_inference"], "assumptions": []}),
     "assumptions"),
    (_reading("proximal_strand_tension", "sensor", [[_P, _P]], sample_time_ms=[[0.0, None]]), "sample_time_ms"),
    (_reading("proximal_strand_tension", "simulator", [[_P, _P]], sample_ids=[[None, None]]), "physics step"),
    ({**_reading("proximal_strand_tension", "sensor", [[_P, _P]]), "calibration": ""}, "calibration"),
    (_reading("proximal_strand_tension", "sensor", [[_P, _P]], locations=[None]), "without a location"),
    (_reading("proximal_strand_tension", "sensor", [[_P, _P]], instrument=""), "instrument"),
    ({**_reading("proximal_strand_tension", "sensor", [[_P, _P]]), "alignment_tolerance_ms": None}, "alignment_tolerance_ms"),
    (_reading("proximal_strand_tension", "sensor", [[_P, _P]], alignment_tolerance_ms=-1.0), "alignment_tolerance_ms"),
    ({**_reading("proximal_strand_tension", "sensor", [[_P, _P]]), "quantity": "distal_leg_tension"}, "unsupported quantity"),
], ids=["firmware-mover-force", "firmware-proximal", "no-inference", "no-assumptions", "no-sample-time",
        "no-physics-step", "no-calibration", "no-location", "no-instrument", "no-tolerance", "negative-tolerance",
        "distal-leg"])
def test_force_readings_must_carry_their_provenance(entry, message):
    from autocal.tools.spool_replay_diagnostics import instrumented_spool_corrections

    dataset, model = _winding_dataset([_F, _F])
    dataset["spool_trace"][0]["force_readings"] = [entry]
    with pytest.raises(ValueError, match=message):
        instrumented_spool_corrections(dataset, model)


SNAPSHOT = FORCE_CASES["snapshot_readings"]


def _snapshot_dataset(**changes):
    """The collector's reading of two parallel 19/21 N drum strands (spool_trace.test.mjs) on the audit drum."""
    dataset, model = _winding_dataset([None, None], clock=SNAPSHOT["clock"])
    dataset["spool_trace"][0]["force_readings"] = [{**json.loads(json.dumps(SNAPSHOT["force_reading"])), **changes}]
    return dataset, model


def test_collector_snapshot_winds_at_the_mean_of_the_drum_strands():
    """A3 handoff: the collector's simulator reading is replayed as is, with its strand reduction declared."""
    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

    dataset, model = _snapshot_dataset()
    deficit, _, _, label = _replay(dataset, model)
    assert deficit == pytest.approx(WINDING["expected_deficit_mm"], rel=1e-12)
    assert label == "proximal:simulator"
    [reading] = dataset_spool_force_summary(dataset)["readings"]
    assert reading["timing"] == "aligned" and reading["max_abs_lag_ms"] == 0.0
    assert reading["assumptions"] == SNAPSHOT["force_reading"]["inference"]["assumptions"]


@pytest.mark.parametrize("changes, message", [
    ({"strand_values_n": [[[19, 21], [19, 22]]]}, "not the mean"),
    ({"strand_values_n": [[[19, 21], [40]]]}, "one strand_values_n entry per listed strand"),
    ({"strand_values_n": [[[19, 21]]]}, "malformed strand_values_n"),
    # A positive 20 N mean hides a compressive strand; the policy applies to each strand.
    ({"strand_values_n": [[[19, 21], [-1, 41]]]}, "a -1 N strand on axis 0, row 1"),
    ({"locations": [{"axis": "A", "motor_entity": 3, "strands": [{"path": 6, "segment": 9}, {"path": 6, "segment": 9}]}]},
     "lists a strand more than once"),
    ({"locations": [{"axis": "A", "motor_entity": 3, "strands": [{"path": 6, "segment": 9}, {"path": 7}]}]},
     "integer path and segment"),
], ids=["not-the-mean", "strand-count", "row-count", "negative-strand", "duplicate-strand", "strand-without-segment"])
def test_strand_values_must_reduce_to_the_reading(changes, message):
    from autocal.tools.spool_replay_diagnostics import instrumented_spool_corrections

    with pytest.raises(ValueError, match=message):
        instrumented_spool_corrections(*_snapshot_dataset(**changes))


def test_declared_negative_processing_drops_a_cell_with_a_negative_strand():
    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

    dataset, _ = _snapshot_dataset(strand_values_n=[[[19, 21], [-1, 41]]], negative_values="unavailable")
    summary = dataset_spool_force_summary(dataset)
    [reading] = summary["readings"]
    assert reading["dropped_negative"] == 1 and reading["cells"] == 1
    # The dropped 20 N mean is not wound; with no other force the winding row stays unresolved.
    assert summary["winding_counts"].get("proximal:simulator") == 1 and summary["missing_winding_rows"] == 1


def test_merged_snapshots_must_agree_on_strand_values():
    from autocal.spool_trace_readings import check_snapshot_extends

    long = _snapshot_dataset()[0]["spool_trace"][0]
    short = json.loads(json.dumps(long))
    short.update(read=[0], read_count=1, time_ms=[0.0], angles_deg=[[0]], forces_n=[[None]])
    reading = short["force_readings"][0]
    for key in ("values_n", "sample_time_ms", "sample_ids", "strand_values_n"):
        reading[key] = [axis[:1] for axis in reading[key]]
    check_snapshot_extends(short, long)
    reading["strand_values_n"] = [[[18, 22]]]
    with pytest.raises(ValueError, match="strand_values_n"):
        check_snapshot_extends(short, long)


def test_overlapping_readings_of_one_quantity_are_rejected():
    from autocal.pose_fit import dataset_spool_corrections

    from autocal.tools.spool_replay_diagnostics import instrumented_spool_corrections

    dataset, model = _winding_dataset([_F, _F], [("proximal_strand_tension", "sensor", [_P, _P]),
                                                 ("proximal_strand_tension", "simulator", [None, _P])])
    # Calibration uses the command independently of overlapping instrumentation.
    assert dataset_spool_corrections(dataset, model).item() == pytest.approx(WINDING["expected_deficit_mm"])
    with pytest.raises(ValueError, match="overlapping proximal_strand_tension"):
        instrumented_spool_corrections(dataset, model)


def test_unreported_commands_stay_identifiable_as_assumptions():
    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

    labels = {}
    for setpoint in ("torque", "unreported"):
        _, _, source, label = _replay(*_winding_dataset([_F, _F], outcomes=["torque", setpoint],
                                                        setpoints=["torque", setpoint]))
        labels[setpoint] = (source, label)
    assert labels == {"torque": ("proxy:command_reported", "projected:proxy:command_reported"),
                      "unreported": ("proxy:command_assumed", "projected:proxy:command_assumed")}

    # A trace without setpoint_outcomes cannot show which reply set its setpoints: all are assumed.
    _, _, source, _ = _replay(*_winding_dataset([_F, _F], outcomes=["torque", "torque"]))
    assert source == "proxy:command_assumed"

    summary = dataset_spool_force_summary(_winding_dataset(
        [_F, _F], outcomes=["unreported", "rejected"], setpoints=["unreported", "unreported"])[0])
    assert summary["sampled_command_state"] == {"torque": 0, "position": 0, "rejected": 1, "unreported": 1}
    assert summary["assumed_command_cells"] == 2


def test_rejection_keeps_the_provenance_of_the_accepted_setpoint():
    """Review case: the firmware accepts 80 N, then rejects 60 N. 80 N stays in effect and stays reported."""
    dataset, model = _winding_dataset([_F, _F], outcomes=["torque", "rejected"], setpoints=["torque", "torque"])
    dataset["spool_trace"][0]["requested_forces_n"] = [[_F, 60.0]]
    _, direction, source, label = _replay(dataset, model)
    assert (direction, source, label) == (_F, "proxy:command_reported", "projected:proxy:command_reported")

    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary
    summary = dataset_spool_force_summary(dataset)
    assert summary["sampled_command_state"]["rejected"] == 1 and summary["assumed_command_cells"] == 0

    dataset["spool_trace"][0]["setpoint_outcomes"] = [["torque", "rejected"]]
    with pytest.raises(ValueError, match="unknown setpoint outcome 'rejected'"):
        _replay(dataset, model)


@pytest.mark.parametrize("sample_ms, tolerance_ms", [(1000.0, 50.0), (2060.0, 50.0)], ids=["early", "late"])
def test_reading_on_the_trace_clock_must_accompany_its_read(sample_ms, tolerance_ms):
    """Review case: a 20 N reading sampled 1,000 ms before its read is not a sample of that read."""
    from autocal.tools.spool_replay_diagnostics import instrumented_spool_corrections

    dataset, model = _winding_dataset([_F, _F], [("proximal_strand_tension", "sensor", [_P, _P], {
        "sample_time_ms": [[0.0, sample_ms]], "alignment_tolerance_ms": tolerance_ms})])
    with pytest.raises(ValueError, match="from its encoder read; alignment_tolerance_ms is 50"):
        instrumented_spool_corrections(dataset, model)


def test_aligned_and_unaligned_readings_are_labelled():
    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

    dataset, model = _winding_dataset([_F, _F], [("proximal_strand_tension", "sensor", [_P, _P], {
        "sample_time_ms": [[5.0, 1990.0]], "alignment_tolerance_ms": 20.0})])
    deficit, _, _, label = _replay(dataset, model)
    assert label == "proximal:sensor" and deficit == pytest.approx(WINDING["expected_deficit_mm"], rel=1e-12)
    reading = dataset_spool_force_summary(dataset)["readings"][0]
    assert (reading["timing"], reading["max_abs_lag_ms"]) == ("aligned", 10.0)

    # Another clock, or a trace that names none: the values are kept, with their alignment unknown.
    for clock_fields, trace_clock in (({"clock": "load-cell DAQ"}, "simulation"), ({}, None)):
        dataset, model = _winding_dataset([_F, _F], [("proximal_strand_tension", "sensor", [_P, _P], {
            "sample_time_ms": [[123.0, 456.0]], **clock_fields})], clock=trace_clock)
        _, _, _, label = _replay(dataset, model)
        summary = dataset_spool_force_summary(dataset)
        assert label == "proximal:sensor:unaligned"
        assert summary["readings"][0]["timing"] == "unaligned"
        assert summary["readings"][0]["max_abs_lag_ms"] is None
        assert "proximal:sensor:unaligned" in summary["winding_counts"]


@pytest.mark.parametrize("quantity", ["proximal_strand_tension", "total_direction_force"])
def test_negative_force_readings_are_rejected(quantity):
    from autocal.tools.spool_replay_diagnostics import instrumented_spool_corrections

    dataset, model = _winding_dataset([_F, _F], [(quantity, "sensor", [_P, -3.0])])
    with pytest.raises(ValueError, match="-3 N on axis 0, row 1; a .* is a tensile magnitude"):
        instrumented_spool_corrections(dataset, model)


def test_declared_negative_processing_drops_samples_instead_of_clipping():
    """A dropped sample leaves the cell to the next input in order, never a 0 N reading."""
    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

    dataset, model = _winding_dataset([_F, _F], [("proximal_strand_tension", "sensor", [_P, -3.0],
                                                  {"negative_values": "unavailable"})])
    deficit, _, _, label = _replay(dataset, model)
    assert label == "projected:proxy:command_assumed"
    assert deficit == pytest.approx(WINDING["expected_deficit_mm"], rel=1e-12)
    reading = dataset_spool_force_summary(dataset)["readings"][0]
    assert (reading["negative_values"], reading["dropped_negative"], reading["cells"]) == ("unavailable", 1, 1)

    dataset, model = _winding_dataset([_F, _F], [("proximal_strand_tension", "sensor", [_P, -3.0],
                                                  {"negative_values": "clip"})])
    with pytest.raises(ValueError, match="unknown negative_values rule 'clip'"):
        _replay(dataset, model)


def test_sampled_command_state_counts_retained_reads_not_commands():
    """One rejected request seen at three retained reads is three cells, reported as sampled state."""
    from autocal.tools.spool_replay_diagnostics import dataset_spool_force_summary

    dataset, _ = _winding_dataset([_F, _F], outcomes=["rejected", "rejected"])
    trace = dataset["spool_trace"][0]
    trace.update(read=[0, 1, 2], read_count=3, time_ms=[0.0, 2000.0, 2100.0],
                 angles_deg=[[0.0, -1000.0, -1000.0]], forces_n=[[_F, _F, _F]],
                 command_outcomes=[["rejected"] * 3])
    dataset["sweeps"][0]["data_points"][0]["spool_trace_reads"] = 3
    summary = dataset_spool_force_summary(dataset)
    assert summary["sampled_command_state"]["rejected"] == 3
    assert "command_outcomes" not in summary


def test_summary_states_the_endpoint_winding_approximation():
    from autocal.tools.spool_replay_diagnostics import WINDING_INTERVAL_RULE, dataset_spool_force_summary

    summary = dataset_spool_force_summary(_winding_dataset([_F, _F], [("proximal_strand_tension", "sensor", [_P, _P])])[0])
    assert summary["winding_interval_rule"] == WINDING_INTERVAL_RULE
    assert "closing read" in WINDING_INTERVAL_RULE
    assert summary["winding_intervals"] == {"proximal:sensor": {"count": 1, "max_duration_ms": 2000.0}}


@pytest.mark.parametrize("corrupt, message", [
    (lambda d: d.update(spool_trace={}), "must list the collector sessions"),
    (lambda d: d.update(spool_trace={"time_ms": [], "angles_deg": [], "forces_n": []}), "must list"),
    (lambda d: d["spool_trace"][0]["angles_deg"].pop(), "malformed"),
    (lambda d: d["spool_trace"][0].update(read=[0, 2, 1, 5]), "malformed"),
    (lambda d: d["spool_trace"][0].update(read_count=5), "malformed"),
    (lambda d: d["spool_trace"][0].update(encoder_rezeroed=True), "re-zeroed"),
    (lambda d: d["spool_trace"][0].update(mm_per_degree=[2.0] * 4), "mm_per_degree"),
    (lambda d: d["sweeps"][0]["data_points"][1].pop("spool_trace_session"), "cannot be merged"),
    (lambda d: d["sweeps"][0]["data_points"][1].update(spool_trace_reads=7), "cannot be merged"),
    (lambda d: d["spool_trace"][0].update(force_source="measured"), "force_source"),
    (lambda d: d["spool_trace"][0].update(command_outcomes=[["acknowledged"] * 4] * 4), "command outcome"),
])
def test_inconsistent_spool_trace_is_an_error(corrupt, message):
    from autocal.pose_fit import dataset_stretch

    dataset, _, _ = _traced_spool_dataset()
    corrupt(dataset)
    with pytest.raises(ValueError, match=message):
        dataset_stretch(dataset)


def test_untraced_dataset_with_drum_storage_is_an_error():
    from autocal.pose_fit import dataset_stretch, untraced_history_error

    dataset, _ = _spool_dataset([5.0, 5.0], [np.array([0.0, 0.0, 100.0]), np.array([0.0, 0.0, 200.0])],
                                traced=False)
    with pytest.raises(ValueError, match="fresh calibration"):
        dataset_stretch(dataset)
    assert "fresh calibration" in untraced_history_error(dataset)
    traced, _, _ = _traced_spool_dataset()
    assert untraced_history_error(traced) is None
    assert untraced_history_error({"sweeps": []}) is None
    # Without K and V too: the next collection may enable them, and these points have no history.
    dataset["config"]["m666_before_data_collection"].update(K=0.0, V=0)
    assert "fresh calibration" in untraced_history_error(dataset)


def test_winding_reconstructs_with_fitted_geometry_only():
    from autocal.spool_replay import dataset_spool_corrections

    dataset, _, model = _traced_spool_dataset()
    fitted = np.asarray(list(dataset["config"]["m669"].values()))
    provisional = dataset_spool_corrections(dataset, model)
    reconstructed = dataset_spool_corrections(dataset, model, anchors=fitted)
    assert np.max(np.abs(reconstructed - provisional)) > 1e-4
    dataset["config"]["m669"]["C"] = [-500, 1400, -1800]
    np.testing.assert_array_equal(dataset_spool_corrections(dataset, model), provisional)
    np.testing.assert_array_equal(dataset_spool_corrections(dataset, model, anchors=fitted), reconstructed)


def test_point_friction_sensitivity():
    """Friction sensitivity computes finite amplification."""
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
            "m669": {k: row.tolist() for k, row in zip("ABCD", anchors)},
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
    _trace_each_point(dataset, raw, forces, 2)
    stretch = dataset_stretch(dataset)
    lengths = dataset_line_lengths(dataset)["lengths_mm"]
    sens = point_friction_sensitivity(anchors, lengths, np.zeros(4), stretch)
    assert sens["tension_amplification"].shape == (4,)
    assert np.all(np.isfinite(sens["tension_amplification"]))
    assert np.all(sens["tension_amplification"] >= 1.0)
    assert np.all(sens["stretch_sensitivity_mm_per_n"] > 0.0)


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


def test_fold_information_uses_fitted_rope_and_support_properties():
    from autocal.anchor_uncertainty import fold_information_ratios
    from autocal.pose_fit import PosePhysicalModel

    ds = _dataset()
    ds["config"]["m666_before_data_collection"] = {"S": 50_000., "W": 1.5, "T": 2.}
    for sweep in ds["sweeps"]:
        sweep["data_points"][0]["sensor_force_n"] = 12.
    groups = [range(i, i + 9) for i in range(0, 81, 9)]
    configured = PosePhysicalModel()
    fitted = PosePhysicalModel(rope_stiffness_n=10_000., structural_compliance_mm_per_n=(.15, .12, .09, .04))
    def ratios(model):
        return fold_information_ratios(ds, ANCHORS, groups, physical_model=model)

    old = ratios(configured)
    actual = ratios(fitted)
    ds["config"]["m666_before_data_collection"].update(S=10_000., structural_compliance=[.15, .12, .09, .04])
    expected = ratios(configured)
    assert np.max(np.abs(old - expected)) > 1e-4
    np.testing.assert_allclose(actual, expected, rtol=1e-12)
