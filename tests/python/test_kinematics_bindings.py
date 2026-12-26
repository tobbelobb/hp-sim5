"""Portable host state, independent Autocal reference and boundary errors."""
import math

import numpy as np
import pytest

from autocal.flex import FlexModel, replay_spool_material
from hp_kinematics.bindings import Homing, HomingError, HomingStatus, replay
from .test_homing_core import machine, start


def _model(ea=17500.):
    return FlexModel.from_m666({
        "S": ea, "V": 1, "K": 0.015, "R": [30., 45., 32., 50.],
        "U": [1., 2., 2., 4.], "N": [2., 2., 1., 3.],
        "Z": [35., 20., 60., 10.], "T": [10., 55., 30., 20.],
    }, num_axes=4)


def _assert_same(a, b):
    np.testing.assert_array_equal(a.length_mm, b.length_mm)
    np.testing.assert_allclose(a.material_mm, b.material_mm, rtol=0, atol=1e-10)
    np.testing.assert_allclose(a.unknown_payout_mm, b.unknown_payout_mm, rtol=0, atol=1e-10)
    np.testing.assert_array_equal(a.history_known, b.history_known)


@pytest.mark.parametrize("basis", ["direction_force", "proximal_strand"])
@pytest.mark.parametrize("initial", ["prewound", "unknown"])
@pytest.mark.parametrize("ea", [2500., 17500.])
def test_native_replay_matches_independent_stacks(basis, initial, ea):
    rng = np.random.default_rng(5156)
    # More than 256 separate windings overflow a full drum stack. Then
    # alternate partial and full payouts, crossing the encoder origin.
    motion = rng.uniform(-5., -.1, (380, 4))
    motion[300:370:2] *= -4
    motion[-10:] = 180.
    lengths = np.cumsum(motion, axis=0)
    lengths[:5, 2] = np.nan
    lengths[34, 3] = np.inf
    loads = rng.uniform(1., 180., lengths.shape)
    loads[34, 3] = np.nan  # no reading, so the encoder did not move
    loads[370:, 1] = np.nan  # unwinding uses stored material
    # Query duplicate and unsorted exclusive ends, including empty prefixes.
    ends = np.array([380, 0, 3, 300, 372, 317, 0, 317, *range(380, 0, -7)])
    args = (_model(ea), np.asfortranarray(lengths), loads, ends)
    expected = replay_spool_material(*args, force_station=basis, start=initial, backend="python")
    actual = replay_spool_material(*args, force_station=basis, start=initial, backend="native")
    _assert_same(actual, expected)


def test_native_replay_unknown_start_and_missing_force():
    lengths = np.array([[10., np.nan], [6., 21.], [12., 15.], [20., 26.]])
    rho = np.array([[np.nan, np.nan], [.75, np.nan], [np.nan, .5], [np.nan, np.nan]])
    lengths.setflags(write=False)
    encoder, material, unknown = replay(lengths, rho, [.1, .2], [4, 1, 2, 3], unknown_start=True)
    np.testing.assert_array_equal(encoder, [[20, 26], [10, 0], [6, 21], [12, 15]])
    np.testing.assert_array_equal(material, [[20, 26], [10, 0], [7, 21], [12, 18]])
    np.testing.assert_array_equal(unknown, [[10, 5], [0, 0], [0, 0], [2, 0]])
    assert all(a.shape == (0, 2) for a in replay(lengths, rho, [1, 1], []))


@pytest.mark.parametrize("backend", ["python", "native"])
def test_unknown_history_changes_only_beyond_furthest_encoder_reading(backend):
    # Unwinding 7 mm from 22 leaves 22 * (15 / 22) = 14.999999999999998
    # in the portable coil. Reaching the starting coordinate remains known.
    further = np.nextafter(10., np.inf)
    points = np.array([10., -12., -5., 10., further, -8., 10., 14.])[:, None]
    model = FlexModel.from_m666({"S": 1200., "V": 1}, num_axes=1)
    result = replay_spool_material(model, points, np.full_like(points, 20.), [4, 5, 7, 8],
                                   force_station="direction_force", start="unknown", backend=backend)
    np.testing.assert_array_equal(result.unknown_payout_mm[:, 0], [0, further - 10, further - 10, 4])
    np.testing.assert_array_equal(result.history_known[:, 0], [True, False, False, False])


@pytest.mark.parametrize("backend", ["python", "native"])
def test_winding_error_reports_first_invalid_reading(backend):
    loads = np.full((4, 4), 12.)
    loads[1:, 2] = np.nan
    loads[3, 0] = np.nan
    lengths = np.zeros_like(loads)
    lengths[1, 2] = np.nan
    lengths[2:, 2] = -4.
    lengths[3, 0] = -1.
    replay_spool_material(_model(), lengths, loads, [2], force_station="proximal_strand", backend=backend)
    with pytest.raises(ValueError, match=r"winding row 2, axis 2 \(d_enc=-4.000000 mm\)"):
        replay_spool_material(_model(), lengths, loads, [4, 1, 3],
                              force_station="proximal_strand", backend=backend)


def test_native_opt_in_preserves_force_stations(monkeypatch):
    lengths = np.array([[0.] * 4, [-20.] * 4, [-15.] * 4])
    args = (_model(), lengths, np.full_like(lengths, 100.), [1, 2, 3])
    monkeypatch.setenv("HP_KINEMATICS_REPLAY", "native")
    direction = replay_spool_material(*args, force_station="direction_force")
    proximal = replay_spool_material(*args, force_station="proximal_strand")
    assert not np.allclose(direction.material_mm, proximal.material_mm)
    _assert_same(direction, replay_spool_material(*args, force_station="direction_force", backend="python"))
    _assert_same(proximal, replay_spool_material(*args, force_station="proximal_strand", backend="python"))
    with pytest.raises(ValueError, match="force_station"):
        replay_spool_material(*args, force_station="unspecified")
    monkeypatch.setenv("HP_KINEMATICS_REPLAY", "typo")
    with pytest.raises(ValueError, match="Unknown winding replay"):
        replay_spool_material(*args, force_station="direction_force")


@pytest.mark.parametrize("ends", [[-1], [4], [[1]], [1.5], [math.nan]])
def test_native_replay_validates_bounds_before_calling_c(ends):
    with pytest.raises(ValueError, match="row ends"):
        replay(np.zeros((3, 2)), np.ones((3, 2)), [1, 1], ends)


def test_native_replay_rejects_mismatched_matrices():
    with pytest.raises(ValueError, match="matching"):
        replay(np.zeros((3, 2)), np.ones((2, 3)), [1, 1], [2])
    with pytest.raises(ValueError, match="initial"):
        replay(np.zeros((3, 2)), np.ones((3, 2)), [1], [2])


def test_homing_sessions_are_independent_and_reports_are_snapshots():
    four, eight = Homing(), Homing()
    assert start(four, machine(4)) == start(eight, machine(8)) == HomingError.OK
    first = four.tick([0.] * 4)
    previous = first.force_n.copy()
    assert first.ticks == 1
    assert len(eight.tick(np.zeros(16, dtype=np.float32)[::2]).force_n) == 8
    failed = eight.tick([0.] * 8, 6)
    assert failed.status == HomingStatus.FAILED
    assert failed.error == HomingError.TOO_LATE
    assert four.tick([0.] * 4).status == HomingStatus.RUNNING
    assert four.error == HomingError.OK
    assert start(eight, machine(5)) == HomingError.OK
    assert eight.tick([0.] * 5).ticks == 1
    np.testing.assert_array_equal(first.force_n, previous)
    assert first.pos_mm.shape == (3,) and first.tension_n.shape == (4,)


def test_homing_validates_input_lengths_before_calling_c():
    core = Homing()
    with pytest.raises(RuntimeError, match="Start homing"):
        core.tick([])
    with pytest.raises(ValueError, match="ten values"):
        start(core, np.zeros((4, 9)))
    assert start(core, machine(4)) == HomingError.OK
    for turns in ([0.] * 3, [0.] * 5, np.zeros((2, 2))):
        with pytest.raises(ValueError, match="encoder readings"):
            core.tick(turns)
    for elapsed in (-1, 1 << 32):
        with pytest.raises(ValueError, match="unsigned"):
            core.tick([0.] * 4, elapsed)
