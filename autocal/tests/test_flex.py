import numpy as np

import pytest

from autocal.flex import FlexModel, SpoolStack, extract_spool_history, spool_rest_correction_mm, spool_trace_corrections


def test_flex_model_corrects_length_monotonically():
    m666 = {"S": 20000.0, "U": [1.0], "Y": [500.0]}
    model = FlexModel.from_m666(m666, num_axes=1)
    assert model is not None

    l = np.array([2000.0], dtype=float)
    d0 = model.corrected_distance_mm(l, np.array([0.0]), axis=0)[0]
    d1 = model.corrected_distance_mm(l, np.array([10.0]), axis=0)[0]

    assert d1 > d0
    assert np.isclose(d0, 2000.0)


def test_flex_model_handles_nan_tension_as_zero():
    m666 = {"S": 20000.0, "U": [1.0], "Y": [0.0]}
    model = FlexModel.from_m666(m666, num_axes=1)
    assert model is not None

    l = np.array([1234.0], dtype=float)
    out = model.corrected_distance_mm(l, np.array([np.nan]), axis=0)[0]
    assert np.isclose(out, 1234.0)


def test_flex_inverse_matches_firmware_ma_squared_and_strand_scaling():
    for ma, strands in ((1., 2.), (2., 2.), (4., 4.)):
        model = FlexModel.from_m666({'S': 20000., 'U': [ma], 'N': [strands], 'Y': [429.1]}, num_axes=1)
        distance, force = np.array([1000., 1800., 2200.]), np.array([2., 4., 12.])
        material = distance - force * (ma * distance + 429.1) / (20000. * ma ** 2 * strands)
        assert np.allclose(model.corrected_distance_mm(material, force, axis=0), distance, atol=1e-10)


def test_spool_rho_matches_flattening_and_strained_storage_and_disables_with_q():
    m666 = {"S": 20000.0, "U": [2.0], "N": [2.0], "R": [75.0], "K": 0.015, "V": 1, "Q": 0.0}
    model = FlexModel.from_m666(m666, num_axes=1)
    assert model is not None
    assert model.has_spool_physics

    t = np.array([0.0, 20.0, 40.0])
    # Strand tension per strand = T / (U * N) = T / 4, flattening dr/R = K * (T/4) / R
    # Strain = (T/4) / (S_eff / N) = T / (U * N * S)
    t_line = t / 4.0
    expected = (1.0 - 0.015 * t_line / (75.0 ** 2)) / (1.0 + t_line / 20000.0)
    np.testing.assert_allclose(model.spool_rho(t, axis=0), expected, atol=1e-12)

    # Flattening-only mode (V=0) clamps radius contraction at 0.5.
    flat_only = FlexModel.from_m666({**m666, "V": 0}, num_axes=1)
    assert flat_only is not None and flat_only.has_spool_physics
    assert np.isclose(flat_only.spool_rho(np.array([1e7]), axis=0)[0], 0.5)

    # Nonzero buildup Q disables K and V to match firmware mutual exclusion.
    layered = FlexModel.from_m666({**m666, "Q": 0.6366}, num_axes=1)
    assert layered is not None
    assert not layered.has_spool_physics
    np.testing.assert_allclose(layered.spool_rho(t, axis=0), 1.0, atol=1e-12)


def test_home_tension_shifts_corrected_distance_exactly():
    m666 = {"S": 118500.0, "U": [1.0], "N": [1.0], "Y": [200.0], "T": [90.0]}
    model = FlexModel.from_m666(m666, num_axes=1)
    assert model is not None and model.has_home_tension
    d_home = 3800.0
    d_true = np.array([3500.0, 4100.0])
    tension = np.array([60.0, 120.0])
    home_flex = 90.0 * (d_home + 200.0) / 118500.0
    assert np.isclose(model.home_flex_mm(d_home, axis=0), home_flex)
    # Forward firmware flex: l_meas = d - F*(d + Y)/EA + home_flex
    l_meas = d_true - tension * (d_true + 200.0) / 118500.0 + home_flex
    np.testing.assert_allclose(
        model.corrected_distance_mm(l_meas, tension, axis=0, home_distance_mm=d_home),
        d_true,
        atol=1e-10,
    )


RHO_1, RHO_2 = 0.99, 0.97


def test_winding_stores_material_at_the_winding_tension():
    stack = SpoolStack()
    stack.move(-100.0, RHO_1)
    assert stack.material_mm == pytest.approx(-99.0)
    assert stack.correction_mm == pytest.approx(1.0)
    stack.move(-150.0, RHO_2)
    assert stack.coils == [[100.0, RHO_1], [50.0, RHO_2]]
    assert stack.correction_mm == pytest.approx(1.0 + 1.5)


def test_payout_unwinds_the_newest_coil_first_whatever_the_current_tension():
    stack = SpoolStack()
    stack.move(-100.0, RHO_1)
    stack.move(-150.0, RHO_2)
    stack.move(-120.0, 0.5)
    assert stack.coils == [[100.0, RHO_1], [pytest.approx(20.0), RHO_2]]
    assert stack.correction_mm == pytest.approx(1.0 + 20.0 * (1 - RHO_2))


def test_reversal_past_the_coils_pays_out_prewound_rope():
    stack = SpoolStack(rho_init=0.995)
    stack.move(-100.0, RHO_1)
    stack.move(-150.0, RHO_2)
    stack.move(50.0, RHO_1)
    assert stack.coils == []
    assert stack.material_mm == pytest.approx(50.0 * 0.995)
    # Back at zero after an excursion, the 50 mm taken from the prewound rope is now a coil at RHO_2.
    stack.move(-150.0, RHO_2)
    stack.move(0.0, RHO_1)
    assert stack.correction_mm == pytest.approx(50.0 * (0.995 - RHO_2))


def test_payout_past_the_base_leaves_a_deficit_refilled_at_rho_init():
    # SpoolEnd: paying out past the prewound base borrows at rho_init; winding back refills that
    # deficit at rho_init before it lays coils at the winding tension.
    stack = SpoolStack(rho_init=0.995, base_arc_mm=30.0)
    stack.move(-20.0, RHO_1)
    stack.move(50.0, RHO_2)
    assert stack.coils == [] and stack.base_arc_mm == pytest.approx(-20.0)
    assert stack.material_mm == pytest.approx(-20.0 * RHO_1 + 20.0 * RHO_1 + 50.0 * 0.995)
    stack.move(-10.0, RHO_2)
    assert stack.base_arc_mm == pytest.approx(0.0) and stack.coils == [[pytest.approx(40.0), RHO_2]]
    assert stack.correction_mm == pytest.approx(40.0 * (1.0 - RHO_2) - 30.0 * (1.0 - 0.995))
    # An unlimited base (the default) never runs dry: the same moves leave no deficit to refill.
    unlimited = SpoolStack(rho_init=0.995)
    for length, rho in ((-20.0, RHO_1), (50.0, RHO_2), (-10.0, RHO_2)):
        unlimited.move(length, rho)
    assert unlimited.coils == [[pytest.approx(60.0), RHO_2]]


def test_held_axis_keeps_its_coils_while_tension_changes():
    model = FlexModel.from_m666({"S": 20000.0, "U": [1.0], "N": [1.0], "R": [30.0], "K": 0.015, "V": 1}, num_axes=1)
    lengths = np.array([[0.0], [-100.0], [-100.0], [-100.0], [-90.0]])
    tensions = np.array([[0.0], [5.0], [20.0], [1.0], [1.0]])
    corrections = spool_trace_corrections(model, lengths, tensions, np.array([4, 2, 5, 0]))
    wound = 1.0 - model.spool_rho(np.array([5.0]), axis=0)[0]
    np.testing.assert_allclose(corrections[:, 0], [100 * wound, 100 * wound, 90 * wound, 0.0])


def test_trace_corrections_skip_missing_reads_and_vanish_without_spool_physics():
    model = FlexModel.from_m666({"S": 20000.0, "U": [1.0, 1.0], "N": [1.0, 1.0], "R": [30.0, 30.0], "K": 0.015, "V": 1},
                                num_axes=2)
    lengths = np.array([[-50.0, np.nan], [np.nan, -20.0], [-50.0, -20.0]])
    corrections = spool_trace_corrections(model, lengths, np.full((3, 2), 10.0), np.array([3]))
    wound = 1.0 - model.spool_rho(np.array([10.0]), axis=0)[0]
    np.testing.assert_allclose(corrections, [[50 * wound, 20 * wound]])
    rigid = FlexModel.from_m666({"S": 20000.0, "U": [1.0, 1.0]}, num_axes=2)
    assert not spool_trace_corrections(rigid, lengths, np.zeros((3, 2)), np.array([3])).any()


def test_spool_rest_correction_tracks_lifo_sensor_rewind_and_drive_pullout():
    m666 = {"S": 20000.0, "U": [1.0, 1.0], "N": [1.0, 1.0], "R": [30.0, 30.0], "K": 0.015, "V": 1}
    model = FlexModel.from_m666(m666, num_axes=2)
    # One pass: drive=0 winds to -100..-300 at pullout_force=4 N;
    # sensor=1 paid out to +200 mm (pre-wound at rho_init=1), then rewound to +100, 0, -100 at T=[2, 6, 10] N.
    dataset = {
        "config": {"force_tuning": {"pullout_force_n": 4.0}},
        "sweeps": [
            {
                "drive_anchor": 0,
                "sensor_anchor": 1,
                "metadata": {
                    "spool_reserves": [{"sensor_payout_mm": 200.0}],
                    "direction_forces": [{"pullout_force_n": 4.0}],
                },
                "data_points": [
                    {"l_drive": -100.0, "l_sensor": 100.0},
                    {"l_drive": -200.0, "l_sensor": 0.0},
                    {"l_drive": -300.0, "l_sensor": -100.0},
                ],
            }
        ],
    }
    history = extract_spool_history(dataset)
    lengths = np.array([[-100.0, 100.0], [-200.0, 0.0], [-300.0, -100.0]])
    tensions = np.array([[10.0, 2.0], [10.0, 6.0], [10.0, 10.0]])
    corr = spool_rest_correction_mm(lengths, tensions, model, history)

    # Drive coils were wound at pullout force (4 N), not current tension (10 N).
    drho_pull = 1.0 - float(model.spool_rho(np.array([4.0]), axis=0)[0])
    np.testing.assert_allclose(corr[:, 0], np.array([100.0, 200.0, 300.0]) * drho_pull, atol=1e-12)

    # Sensor integrated LIFO rewind from payout=200 mm:
    drho_s = 1.0 - model.spool_rho(tensions[:, 1], axis=1)
    c0 = 100.0 * drho_s[0]
    c1 = c0 + 100.0 * 0.5 * (drho_s[0] + drho_s[1])
    c2 = c1 + 100.0 * 0.5 * (drho_s[1] + drho_s[2])
    np.testing.assert_allclose(corr[:, 1], np.array([c0, c1, c2]), atol=1e-12)


def test_spool_rest_correction_skips_nan_rejected_points_without_corrupting_subsequent_coils():
    m666 = {"S": 20000.0, "U": [1.0, 1.0], "N": [1.0, 1.0], "R": [30.0, 30.0], "K": 0.015, "V": 1}
    model = FlexModel.from_m666(m666, num_axes=2)
    dataset = {
        "config": {"force_tuning": {"pullout_force_n": 4.0}},
        "sweeps": [
            {
                "drive_anchor": 0,
                "sensor_anchor": 1,
                "metadata": {
                    "spool_reserves": [{"sensor_payout_mm": 500.0}],
                    "direction_forces": [{"pullout_force_n": 4.0}],
                },
                "data_points": [
                    {"l_drive": -300.0, "l_sensor": 400.0},
                    {"l_drive": -200.0, "l_sensor": 300.0},
                    {"l_drive": -100.0, "l_sensor": 200.0},
                    {"l_drive": 0.0, "l_sensor": 100.0},
                ],
            }
        ],
    }
    history = extract_spool_history(dataset)
    lengths_clean = np.array([[-300.0, 400.0], [-200.0, 300.0], [-100.0, 200.0], [0.0, 100.0]])
    tensions = np.array([[10.0, 8.0], [10.0, 8.0], [10.0, 8.0], [10.0, 8.0]])
    corr_clean = spool_rest_correction_mm(lengths_clean, tensions, model, history)

    # Rejecting a mid-sweep point (masking row 1 to NaN) must not inject a fake jump to 0 mm.
    lengths_masked = lengths_clean.copy()
    lengths_masked[1, :] = np.nan
    corr_masked = spool_rest_correction_mm(lengths_masked, tensions, model, history)
    assert corr_masked[1, 1] == 0.0
    np.testing.assert_allclose(corr_masked[[0, 2, 3], 1], corr_clean[[0, 2, 3], 1], atol=1e-12)

    # Rejecting the very first point of a pass must also initialize cleanly from payout to row 1.
    lengths_first_nan = lengths_clean.copy()
    lengths_first_nan[0, :] = np.nan
    corr_first_nan = spool_rest_correction_mm(lengths_first_nan, tensions, model, history)
    assert corr_first_nan[0, 1] == 0.0
    np.testing.assert_allclose(corr_first_nan[[1, 2, 3], 1], corr_clean[[1, 2, 3], 1], atol=1e-12)
