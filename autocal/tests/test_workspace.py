import copy

import pytest

from autocal.active_learning import generate_candidate_sweeps
from autocal.workspace import exploration_grid
from autocal._autocal_common import _merge_sweep_datasets
from autocal.spool_trace_readings import check_archive_readings_extend


def _data():
    return {"num_anchors": 4, "config": {"max_travel_mm": 390.}, "sweeps": [
        {"fixed_anchors": [0, 3], "fixed_lengths": [390., -390.],
         "data_points": [{"l_drive": 0., "l_sensor": 0.}]}]}


def test_successive_completed_probes_expand_beyond_initial_travel_without_a_geometry_input():
    data = _data()
    grid, bounds = exploration_grid(data, 9)
    assert bounds[3] == (-780., 390.)
    candidates = generate_candidate_sweeps(num_anchors=4, dimensions=3,
        fixed_delta_values_mm=grid, fixed_delta_bounds_by_anchor=bounds, machine_type="hangprinter_3")
    assert any(cfg.fixed_deltas_mm == (780., -780.) for cfg in candidates)
    assert all(-780. <= cfg.fixed_deltas_mm[-1] <= 0. for cfg in candidates)
    assert any(cfg.fixed_deltas_mm[0] < 0. for cfg in candidates)
    new = copy.deepcopy(data["sweeps"][0])
    new["fixed_lengths"] = [0., -780.]
    data["sweeps"].append(new)
    assert exploration_grid(data, 9)[1][3][0] == -1170.


def test_empty_probe_does_not_expand_observed_workspace():
    data = _data()
    data["sweeps"].append({"fixed_anchors": [0, 3], "fixed_lengths": [5000., -5000.], "data_points": []})
    assert exploration_grid(data, 9)[1][3][0] == -780.


def test_probe_excursion_can_seed_exploration_without_historical_max_travel():
    data = _data()
    data["config"].clear()
    assert exploration_grid(data, 9)[1][3][0] == -780.


def test_recorded_free_line_motion_can_seed_a_legacy_zero_fixed_target_dataset():
    data = _data()
    data["config"].clear()
    data["sweeps"][0]["fixed_lengths"] = [0., 0.]
    data["sweeps"][0]["data_points"][0]["l_drive"] = 100.
    assert exploration_grid(data, 9)[1][3][0] == -100.


def test_failed_probe_records_boundary_without_changing_measurements_or_force_reference():
    base = {**_data(), 'machine_type': 'hangprinter_3', 'dimensions': 3}
    rejected = {**copy.deepcopy(base), 'sweeps': [], 'config': {'force_tuning': {'force_mid_n': 99.}},
                'acquisition_rejections': [{'fixed_anchors': [0,3], 'fixed_lengths': [0.,-780.],
                                            'drive_anchor': 1, 'sensor_anchor': 2, 'reason': 'uncoupled'}]}
    merged = _merge_sweep_datasets(base, rejected)
    assert merged['sweeps'] == base['sweeps']
    assert merged['config'] == base['config']
    assert len(merged['acquisition_rejections']) == 1
    assert exploration_grid(merged, 9)[1] == exploration_grid(base, 9)[1]


def _session(session_id, reads, angles, read_count=None):
    return {'session_id': session_id, 'mm_per_degree': [0.5], 'encoder_rezeroed': False,
            'read_count': read_count or reads[-1] + 1, 'read': reads, 'time_ms': [10 * r for r in reads],
            'angles_deg': [angles], 'forces_n': [[None] * len(reads)]}


def _traced(*sessions):
    return {**_data(), 'machine_type': 'hangprinter_3', 'dimensions': 3, 'spool_trace': list(sessions)}


def test_merge_keeps_the_longest_snapshot_of_each_session_in_collection_order():
    first, longer = _session('a', [0, 1], [0., 1.]), _session('a', [0, 1, 4], [0., 1., 2.])
    second = _session('b', [0, 3], [2.5, 6.])
    later = {**_traced(longer, second), 'sweeps': [], 'acquisition_rejections': [{'reason': 'uncoupled'}]}
    assert _merge_sweep_datasets(_traced(first), later)['spool_trace'] == [longer, second]
    assert _merge_sweep_datasets(_traced(longer), _traced(first))['spool_trace'] == [longer]


@pytest.mark.parametrize('trace, message', [
    ([_session('a', [0, 1, 4], [0., 3., 2.])], 'diverging snapshots'),
    ([_session('b', [0], [4.])], 'starts 1.50 mm from where'),
    ([{**_session('b', [0], [1.]), 'mm_per_degree': [0.25]}], 'different mm_per_degree'),
    ({'time_ms': [0], 'angles_deg': [[1.]], 'forces_n': [[None]]}, 'predates collector sessions'),
])
def test_merge_rejects_a_broken_encoder_history(trace, message):
    with pytest.raises(ValueError, match=message):
        _merge_sweep_datasets(_traced(_session('a', [0, 1], [0., 1.])), {**_traced(), 'spool_trace': trace})


def _with_reading(session, values, **extra):
    """A proximal sensor reading aligned with the session's rows (autocal.spool_trace_readings)."""
    return {**session, 'force_readings': [{
        'quantity': 'proximal_strand_tension', 'source': 'sensor', 'instrument': 'drum load cell', 'clock': 'sim',
        'alignment_tolerance_ms': 0.0,
        'calibration': 'unit gain', 'locations': [{'mount': 'drum A'}], 'values_n': [values],
        'sample_time_ms': [[None if v is None else 10 * r for r, v in zip(session['read'], values)]], **extra}]}


def test_merge_keeps_a_consistent_force_reading():
    short = _with_reading(_session('a', [0, 1], [0., 1.]), [None, 20.])
    long = _with_reading(_session('a', [0, 1, 4], [0., 1., 2.]), [None, 20., 12.])
    assert _merge_sweep_datasets(
        _traced(short), _traced(long), check_archive_readings=check_archive_readings_extend,
    )['spool_trace'] == [long]


def test_merge_accepts_streams_and_locations_that_start_later():
    """Force readings are append-only: a delayed first observation, a new scene generation or a
    location first known later extends the earlier snapshot without rewriting its rows."""
    short = _with_reading(_session('a', [0, 1], [0., 1.]), [None, None], locations=[None])
    later = _with_reading(_session('a', [0, 1, 4], [0., 1., 2.]), [None, None, 12.])
    generation = {**later, 'force_readings': [*later['force_readings'], {
        **later['force_readings'][0], 'instrument': 'second cell', 'values_n': [[None, None, None]],
        'sample_time_ms': [[None, None, None]]}]}
    for before, after in [(_session('a', [0, 1], [0., 1.]), later), (short, later),
                          (later, generation), (generation, short)]:
        expected = later if after is later else generation
        assert _merge_sweep_datasets(
            _traced(before), _traced(after), check_archive_readings=check_archive_readings_extend,
        )['spool_trace'] == [expected]


@pytest.mark.parametrize('short, long, message', [
    (_with_reading(_session('a', [0, 1], [0., 1.]), [None, 20.]),
     _with_reading(_session('a', [0, 1, 4], [0., 1., 2.]), [None, 10., 12.]), r'force_readings\[0\] values_n diverges'),
    (_with_reading(_session('a', [0, 1], [0., 1.]), [None, 20.]),
     _session('a', [0, 1, 4], [0., 1., 2.]), 'force_readings disappear'),
    (_session('a', [0, 1], [0., 1.]),
     _with_reading(_session('a', [0, 1, 4], [0., 1., 2.]), [None, 20., 12.]),
     r'force_readings\[0\] appears with values_n in rows the earlier snapshot already holds'),
    (_session('a', [0, 1], [0., 1.]),
     {**_with_reading(_session('a', [0, 1, 4], [0., 1., 2.]), [None, None, 12.]),
      'force_readings': [{**_with_reading(_session('a', [0, 1, 4], [0., 1., 2.]), [None, None, 12.])['force_readings'][0],
                          'sample_time_ms': [[None, 10, 40]]}]},
     'appears with sample_time_ms'),
    (_with_reading(_session('a', [0, 1], [0., 1.]), [None, 20.]),
     _with_reading(_session('a', [0, 1, 4], [0., 1., 2.]), [None, 20., 12.], locations=[{'mount': 'drum B'}]),
     'location on axis 0 differs'),
    (_with_reading(_session('a', [0, 1], [0., 1.]), [None, 20.]),
     _with_reading(_session('a', [0, 1, 4], [0., 1., 2.]), [None, 20., 12.], instrument='other cell'), 'metadata differs'),
    ({**_session('a', [0, 1], [0., 1.]), 'requested_forces_n': [[None, 5.]]},
     _session('a', [0, 1, 4], [0., 1., 2.]), 'requested_forces_n is in only one'),
    ({**_session('a', [0, 1], [0., 1.]), 'command_outcomes': [[None, 'torque']]},
     {**_session('a', [0, 1, 4], [0., 1., 2.]), 'command_outcomes': [[None, 'torque']]}, 'malformed dimensions'),
    ({**_session('a', [0, 1], [0., 1.]), 'command_outcomes': [[None, 'torque']]},
     {**_session('a', [0, 1, 4], [0., 1., 2.]), 'command_outcomes': [[None, 'rejected', 'torque']]}, 'command_outcomes diverges'),
    ({**_session('a', [0, 1], [0., 1.]), 'setpoint_outcomes': [[None, 'torque']]},
     {**_session('a', [0, 1, 4], [0., 1., 2.]), 'setpoint_outcomes': [[None, 'unreported', 'torque']]},
     'setpoint_outcomes diverges'),
    ({**_session('a', [0, 1], [0., 1.]), 'clock': 'browser.researchClock'},
     {**_session('a', [0, 1, 4], [0., 1., 2.]), 'clock': 'collector.Date.now'}, 'clock differs'),
], ids=['conflicting', 'disappearing', 'appearing-with-history', 'appearing-with-sample-times', 'relocated', 'metadata', 'column-absent', 'dimensions', 'outcome-conflict',
        'setpoint-conflict', 'clock'])
def test_merge_rejects_inconsistent_force_snapshots(short, long, message):
    with pytest.raises(ValueError, match=message):
        _merge_sweep_datasets(_traced(short), _traced(long), check_archive_readings=check_archive_readings_extend)
