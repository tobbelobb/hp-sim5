"""Small stage-level checks that need neither a controller nor a fit."""

import numpy as np
import pytest

from autocal.compliance import _probe_rows
from autocal.probes.mechanics import _evaluate_step_compatibility


def test_probe_index_tracks_input_order_after_rejected_levels():
    # Keep raw indices, since winding traces reference the original acquisition.
    levels = [{"force_n": 5, "mu_deg": [4, 3, 2]}, {"force_n": 9, "mu_deg": [5, 1, 0]}]
    probe = {
        "sensor_anchor": 1,
        "held_anchors": [2, 0, 1, 2],
        "levels": levels,
        "direction": -1,
        "phase_role": "antiphase",
        "antiphase_positioning": {"period_deg": 7.5},
    }
    dataset = {
        "num_anchors": 3,
        "config": {"mm_per_degree": [2.0, -0.5, 0.25]},
        "sweeps": [{}, {"metadata": {"compliance_probes": [{"levels": levels[:1]}, probe]}}],
    }
    row, = _probe_rows(dataset)
    assert row.key == (1, 1)
    assert (row.direction, row.sensor, row.held) == (-1, 1, [0, 2])
    assert (row.phase_role, row.period_deg) == ("antiphase", 7.5)
    np.testing.assert_array_equal(row.forces_n, [5, 9])
    np.testing.assert_array_equal(row.lengths_mm, [[8, -1.5, 0.5], [10, -0.5, 0]])
    # Existing analysis scripts may still unpack or slice the original tuple.
    assert row[:2] == row.key
    assert row[10] is row.lengths_mm


def test_step_derivative_keeps_structural_compliance_fixed():
    # Two opposed cables in 1D. A force step elongates both series elements.
    rope = np.array([0.11, 0.19])
    structure = np.array([0.01, 0.04])
    force_step = 3.0
    held_motion = 0.07
    for scale in (0.5, 2.0):
        result = _evaluate_step_compatibility(
            np.array([[1.0], [-1.0]]), 0, [1], force_step,
            np.array([held_motion]), rope, structure, k_rope=scale,
        )
        expected = -force_step * (scale * rope.sum() + structure.sum()) - held_motion
        assert result == pytest.approx((expected, -force_step * rope.sum()))


def test_step_without_enough_independent_held_directions_is_rejected():
    assert _evaluate_step_compatibility(
        np.array([[1.0, 0.0], [-1.0, 0.0]]), 0, [1], 3.0, np.zeros(1), np.ones(2), np.zeros(2),
    ) is None
