import numpy as np

import pytest

from autocal.flex import FlexModel, SpoolStack, spool_trace_corrections
from autocal._autocal_common import (
    _enable_calibrated_flex, _m666_from_plan,
    _verify_applied_firmware_parameters,
)


def test_calibrated_storage_uses_intrinsic_ea_and_preserves_compatibility():
    m666 = {"Q": 0.0, "V": 0, "S": 20000.0, "T": [40.0]}
    legacy = FlexModel.from_m666(m666, num_axes=1)
    model = FlexModel.from_m666(m666, num_axes=1, use_intrinsic_storage=True)
    assert not legacy.has_spool_physics
    assert model.strained_spool_storage and model.has_home_tension
    assert model.spool_flattening == 0.0
    assert not model.has_structural_compliance and not model.has_initial_storage_tension
    rho = model.spool_rho(np.array([40.0]), axis=0)[0]
    assert rho == pytest.approx(1.0 / (1.0 + 40.0 / 20000.0))
    for unsupported in ({**m666, "Q": [0.0, 0.08]}, {"Q": 0.0, "S": 20000.0}):
        assert not FlexModel.from_m666(unsupported, num_axes=2, use_intrinsic_storage=True).has_spool_physics
    assert FlexModel.from_m666({**m666, "S": 0.0}, num_axes=1, use_intrinsic_storage=True) is None

    plan = {"dataset": {"config": {"m666_before_data_collection": m666}, "spool_trace": [{}]},
            "measured_stiffness": {"stiffness_n": 21500.0, "intrinsic_rope_stiffness_n": 21500.0,
                                   "stiffness_provenance": "joint_identified", "export_m666_s": True}}
    assert _m666_from_plan(plan) == "M666 S21500.0 V1"
    plan["dataset"].pop("spool_trace")
    assert _m666_from_plan(plan) == "M666 S21500.0"
    plan["measured_stiffness"]["export_m666_s"] = False
    assert _m666_from_plan(plan) is None


def test_one_click_rrf_compensation_preserves_selected_solver_and_checks_writes():
    bare = "M666 Q0.0000 K0.0000 V0\nS20000.00\nT40.00\nZ0.00\nF0 B0 P0"
    assert _enable_calibrated_flex(None, bare, known_rope_ea=None, fitted_storage=False) is None
    storage_on = bare.replace("V0", "V1")
    assert _enable_calibrated_flex(None, storage_on, known_rope_ea=None, fitted_storage=True) is None
    assert _enable_calibrated_flex(None, bare, known_rope_ea=20000., fitted_storage=True) == "M666 V1 F1"
    assert _enable_calibrated_flex(None, bare, known_rope_ea=18000., fitted_storage=True) is None
    assert _enable_calibrated_flex(None, storage_on, known_rope_ea=20000., fitted_storage=True) == "M666 F1"
    assert _enable_calibrated_flex(None, bare.replace("F0", "F2"), known_rope_ea=20000.,
                                   fitted_storage=True) == "M666 V1"
    assert _enable_calibrated_flex(None, bare.replace("Q0.0000", "Q0.0070"), known_rope_ea=20000.,
                                   fitted_storage=True) == "M666 F1"
    command = _enable_calibrated_flex("M666 S21500.0 V1", bare, known_rope_ea=None, fitted_storage=True)
    assert command == "M666 S21500.0 V1 F1"
    written = storage_on.replace("S20000.00", "S21500.00").replace("F0", "F1")
    _verify_applied_firmware_parameters([command], m666_reply=written)
    for missing in ("V1", "F1"):
        with pytest.raises(RuntimeError, match="Firmware did not accept"):
            _verify_applied_firmware_parameters([command], m666_reply=written.replace(missing, ""))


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


def test_held_axis_keeps_its_coils_while_tension_changes():
    model = FlexModel.from_m666({"S": 20000.0, "U": [1.0], "N": [1.0], "R": [30.0], "K": 0.015, "V": 1}, num_axes=1)
    lengths = np.array([[0.0], [-100.0], [-100.0], [-100.0], [-90.0]])
    tensions = np.array([[0.0], [5.0], [20.0], [1.0], [1.0]])
    corrections = spool_trace_corrections(model, lengths, tensions, np.array([4, 2, 5, 0]), force_station="direction_force")
    wound = 1.0 - model.spool_rho(np.array([5.0]), axis=0)[0]
    np.testing.assert_allclose(corrections[:, 0], [100 * wound, 100 * wound, 90 * wound, 0.0])


def test_trace_corrections_skip_missing_reads_and_vanish_without_spool_physics():
    model = FlexModel.from_m666({"S": 20000.0, "U": [1.0, 1.0], "N": [1.0, 1.0], "R": [30.0, 30.0], "K": 0.015, "V": 1},
                                num_axes=2)
    lengths = np.array([[-50.0, np.nan], [np.nan, -20.0], [-50.0, -20.0]])
    corrections = spool_trace_corrections(model, lengths, np.full((3, 2), 10.0), np.array([3]), force_station="direction_force")
    wound = 1.0 - model.spool_rho(np.array([10.0]), axis=0)[0]
    np.testing.assert_allclose(corrections, [[50 * wound, 20 * wound]])
    rigid = FlexModel.from_m666({"S": 20000.0, "U": [1.0, 1.0]}, num_axes=2)
    assert not spool_trace_corrections(rigid, lengths, np.zeros((3, 2)), np.array([3]), force_station="direction_force").any()


def test_spool_stack_bounded_overflow_and_speculative_preview_match_reference():
    import json
    from pathlib import Path

    payload = json.loads(
        (Path(__file__).resolve().parents[2] / "tests/fixtures/kinematics/spool_history.json").read_text()
    )
    for case in payload["cases"]:
        params = case["params"]
        model = FlexModel.from_m666(
            {
                "S": params["ea_n"],
                "U": [params["ma"]],
                "N": [params["lines_per_axis"]],
                "R": [params["spool_radius_mm"]],
                "K": params["spool_flattening"],
                "V": params["strained_storage"],
                "Z": [params["initial_storage_tension_n"]],
                "T": [params["initial_storage_tension_n"] + 50.0],
            },
            num_axes=1,
        )
        assert model is not None
        rho_init = float(model.spool_rho(np.array([params["initial_storage_tension_n"]]), axis=0)[0])
        assert 1.0 - float(model._arrays_for(1)["rho_init"][0]) == pytest.approx(case["expected_omr_init"], abs=1e-12)
        assert 1.0 - rho_init == pytest.approx(case["expected_omr_init"], abs=1e-12)
        stack = SpoolStack(rho_init=rho_init, max_coils=params["max_coils"])
        for step in case["steps"]:
            rho_now = float(model.spool_rho(np.array([step["axis_force_n"]]), axis=0)[0])
            assert 1.0 - rho_now == pytest.approx(step["expected_omr"], abs=1e-12)
            snap = (stack.length_mm, stack.material_mm, [list(c) for c in stack.coils])
            if step["mode"] == "rest":
                p_enc = stack.preview_enc(step["target_mm"], rho_now)
                assert (stack.length_mm, stack.material_mm, stack.coils) == snap
                if step["commit"]:
                    c_enc = stack.commit_rest(step["target_mm"], rho_now)
                    assert p_enc == pytest.approx(c_enc, abs=1e-14)
                    assert stack.preview_rest(c_enc, rho_now) == pytest.approx(step["expected_rest_mm"], abs=1e-11)
                    assert stack.length_mm == pytest.approx(step["expected_enc_mm"], abs=1e-11)
                    assert stack.material_mm == pytest.approx(step["expected_rest_mm"], abs=1e-11)
                else:
                    assert p_enc == pytest.approx(step["expected_enc_mm"], abs=1e-11)
            else:
                p_rest = stack.preview_rest(step["target_mm"], rho_now)
                assert (stack.length_mm, stack.material_mm, stack.coils) == snap
                if step["commit"]:
                    stack.move(step["target_mm"], rho_now)
                    assert p_rest == pytest.approx(stack.material_mm, abs=1e-14)
                    assert stack.length_mm == pytest.approx(step["expected_enc_mm"], abs=1e-11)
                    assert stack.material_mm == pytest.approx(step["expected_rest_mm"], abs=1e-11)
                else:
                    assert p_rest == pytest.approx(step["expected_rest_mm"], abs=1e-11)
            assert len(stack.coils) == step["expected_coil_count"]


def test_spool_stack_ignores_nonfinite_inputs_without_mutation():
    init_nan = SpoolStack(rho_init=float("nan"))
    assert init_nan.rho_init == pytest.approx(1.0)
    stack = SpoolStack(rho_init=0.995)
    stack.move(-50.0, 0.99)
    snap = (stack.length_mm, stack.material_mm, [list(c) for c in stack.coils])
    for bad in (float("nan"), float("inf"), float("-inf")):
        assert np.isnan(stack.preview_enc(bad, 0.99))
        assert np.isnan(stack.preview_enc(-10.0, bad))
        assert np.isnan(stack.preview_rest(bad, 0.99))
        assert np.isnan(stack.preview_rest(-10.0, bad))
        assert np.isnan(stack.commit_rest(bad, 0.99))
        assert np.isnan(stack.commit_rest(-10.0, bad))
        stack.move(bad, 0.99)
        stack.move(-20.0, bad)
        assert (stack.length_mm, stack.material_mm, stack.coils) == snap


def test_spool_rho_and_trace_reject_nan_tension_when_winding():
    from autocal.pose_fit import trace_direction_forces_with_sources

    model = FlexModel.from_m666({"S": 20000.0, "U": [1.0, 1.0], "N": [1.0, 1.0], "R": [30.0, 30.0], "K": 0.015, "V": 1},
                                num_axes=2)
    rho_vec = model.spool_rho(np.array([10.0, np.nan]), axis=0)
    assert np.isfinite(rho_vec[0]) and np.isnan(rho_vec[1])
    rho_mat = model.spool_rho_matrix(np.array([[10.0, np.nan], [np.inf, 20.0]]))
    assert np.isfinite(rho_mat[0, 0]) and np.isnan(rho_mat[0, 1])
    assert np.isnan(rho_mat[1, 0]) and np.isfinite(rho_mat[1, 1])

    # Stationary (de == 0) and pure unwind (de > 0) do not use rho_now, so NaN tension is accepted.
    lengths_ok = np.array([[0.0, 0.0], [15.0, 10.0]])
    tensions_ok = np.array([[np.nan, np.nan], [np.nan, 10.0]])
    corr_ok = spool_trace_corrections(model, lengths_ok, tensions_ok, np.array([2]), force_station="direction_force")
    assert corr_ok.shape == (1, 2)

    # Winding (de < 0) with NaN tension MUST raise ValueError rather than silently zero-substituting.
    lengths_wind = np.array([[0.0, 0.0], [-25.0, 0.0]])
    tensions_wind = np.array([[np.nan, 10.0], [np.nan, 10.0]])
    with pytest.raises(ValueError, match="Missing/non-finite spool tension"):
        spool_trace_corrections(model, lengths_wind, tensions_wind, np.array([2]), force_station="direction_force")

    # trace_direction_forces_with_sources keeps proxy and observation labels and leading NaNs as missing.
    raw_f = np.array([[np.nan, np.nan], [5.0, np.nan], [np.nan, 8.0], [np.nan, np.nan]])
    solved_cmd, src_cmd = trace_direction_forces_with_sources(np.zeros_like(raw_f), raw_f, None, None, 0.0)
    assert np.isnan(solved_cmd[0, 0]) and np.isnan(solved_cmd[0, 1])
    assert np.isnan(solved_cmd[1, 1])
    assert list(src_cmd[:, 0]) == ["missing", "proxy:command_assumed", "carried", "carried"]
    assert list(src_cmd[:, 1]) == ["missing", "missing", "proxy:command_assumed", "carried"]

    _, src_obs = trace_direction_forces_with_sources(
        np.zeros_like(raw_f), raw_f, None, None, 0.0, input_source="observed:sensor",
    )
    assert list(src_obs[:, 0]) == ["missing", "observed:sensor", "carried", "carried"]

    mixed_src = np.array([
        ["missing", "missing"],
        ["proxy:nominal:firmware", "missing"],
        ["missing", "proxy:command_reported"],
        ["missing", "missing"],
    ])
    _, src_mixed = trace_direction_forces_with_sources(
        np.zeros_like(raw_f), raw_f, None, None, 0.0, input_sources=mixed_src,
    )
    assert list(src_mixed[:, 0]) == ["missing", "proxy:nominal:firmware", "carried", "carried"]
    assert list(src_mixed[:, 1]) == ["missing", "missing", "proxy:command_reported", "carried"]
    with pytest.raises(ValueError, match="observed: or proxy:"):
        trace_direction_forces_with_sources(np.zeros_like(raw_f), raw_f, None, None, 0.0, input_source="measured")


def test_home_tension_and_initial_storage_tension_are_independent():
    base = {"S": 20000.0, "U": [2.0, 2.0], "N": [2.0, 2.0], "R": [30.0, 30.0], "Y": [200.0, 200.0], "K": 0.05, "V": 1}
    m_default_z = FlexModel.from_m666({**base, "T": [40.0, 20.0]}, num_axes=2)
    assert m_default_z is not None and m_default_z.has_home_tension and not m_default_z.has_initial_storage_tension
    # Default S6=0 -> rho_init == 1.0 despite nonzero G5 T!
    np.testing.assert_allclose(m_default_z._arrays_for(2)["rho_init"], [1.0, 1.0], atol=1e-12)
    assert m_default_z.home_flex_mm(2000.0, axis=0) > 0.5

    # Explicit Z sets rho_init without affecting home_flex_mm, and T never leaks into spool_trace_corrections.
    m_z = FlexModel.from_m666({**base, "T": [40.0, 20.0], "Z": [24.0, 12.0]}, num_axes=2)
    m_z_diff_t = FlexModel.from_m666({**base, "T": [0.0, 80.0], "Z": [24.0, 12.0]}, num_axes=2)
    assert m_z is not None and m_z.has_initial_storage_tension
    assert m_z_diff_t is not None
    assert m_z.home_flex_mm(2000.0, axis=0) == pytest.approx(m_default_z.home_flex_mm(2000.0, axis=0))
    np.testing.assert_allclose(
        m_z.with_spring_k_multiplier(0.9)._arrays_for(2)["t_initial_storage"],
        [24.0, 12.0],
    )
    # Unwind (positive length) uses rho_init(Z), independent of T.
    lengths = np.array([[0.0, 0.0], [100.0, 80.0]])
    tensions = np.array([[10.0, 10.0], [10.0, 10.0]])
    corr_default = spool_trace_corrections(m_default_z, lengths, tensions, np.array([2]), force_station="direction_force")
    corr_z = spool_trace_corrections(m_z, lengths, tensions, np.array([2]), force_station="direction_force")
    corr_z_diff_t = spool_trace_corrections(m_z_diff_t, lengths, tensions, np.array([2]), force_station="direction_force")
    np.testing.assert_allclose(corr_default, 0.0, atol=1e-12)
    np.testing.assert_allclose(corr_z, corr_z_diff_t, atol=1e-12)
    assert np.all(corr_z[0] < -1e-3)


def test_spool_rho_uses_intrinsic_rope_stiffness_not_effective_multiplier_or_structural_compliance():
    """Flexible anchors + nearly inextensible rope: L3 and spring_k_multiplier never wind onto a spool."""
    ea_rope = 1_000_000.0
    c_struct = [0.25, 0.10]
    m666 = {
        "S": ea_rope,
        "U": [2.0, 1.0],
        "N": [2.0, 1.0],
        "Y": [200.0, 150.0],
        "R": [50.0, 50.0],
        "K": 0.0,
        "V": 1,
        "T": [40.0, 20.0],
        "Z": [40.0, 20.0],
        "structural_compliance": c_struct,
    }
    base = FlexModel.from_m666(m666, num_axes=2)
    assert base is not None and base.has_structural_compliance
    # Simulate a very low fitted effective span stiffness multiplier (e.g. 0.02x -> 20 kN effective).
    soft_effective = base.with_spring_k_multiplier(0.02)
    assert soft_effective.rope_stiffness_n(0) == pytest.approx(ea_rope)
    assert soft_effective.effective_stiffness_n(0) == pytest.approx(0.02 * ea_rope)

    t = np.array([0.0, 40.0, 80.0])
    # S4 spool_rho, spool_rho_matrix, and rho_init MUST depend strictly on intrinsic rope EA (1e6 N),
    # identical whether spring_k_multiplier is 1.0 or 0.02 and whether structural_compliance is 0 or 0.25.
    no_struct = FlexModel.from_m666({**m666, "structural_compliance": [0.0, 0.0]}, num_axes=2)
    assert no_struct is not None
    t_strand_0 = t / 4.0
    expected_rho_0 = 1.0 / (1.0 + t_strand_0 / ea_rope)
    np.testing.assert_allclose(base.spool_rho(t, axis=0), expected_rho_0, atol=1e-14)
    np.testing.assert_allclose(soft_effective.spool_rho(t, axis=0), expected_rho_0, atol=1e-14)
    np.testing.assert_allclose(no_struct.spool_rho(t, axis=0), expected_rho_0, atol=1e-14)

    t_mat = np.column_stack([t, 0.5 * t])
    np.testing.assert_allclose(soft_effective.spool_rho_matrix(t_mat), base.spool_rho_matrix(t_mat), atol=1e-14)
    np.testing.assert_allclose(
        soft_effective._arrays_for(2)["rho_init"],
        no_struct._arrays_for(2)["rho_init"],
        atol=1e-14,
    )

    # Winding 200 mm onto the drum at 40 N stores ~0.002 mm of rope strain (NOT 0.1 mm from 0.02*EA!).
    lengths = np.array([[0.0, 0.0], [-200.0, -200.0]])
    tensions = np.array([[40.0, 20.0], [40.0, 20.0]])
    corr_base = spool_trace_corrections(base, lengths, tensions, np.array([2]), force_station="direction_force")
    corr_soft = spool_trace_corrections(soft_effective, lengths, tensions, np.array([2]), force_station="direction_force")
    np.testing.assert_allclose(corr_soft, corr_base, atol=1e-14)
    assert abs(corr_soft[0, 0]) < 0.005

    # Span transforms (home_flex_mm, corrected_distance_mm, corrected_distance_matrix) DO include L3!
    d_home = np.array([2000.0, 1800.0])
    d_true = np.array([[1600.0, 1500.0], [2400.0, 2200.0]])
    f_mat = np.array([[60.0, 30.0], [10.0, 50.0]])
    expected_hf_0 = 40.0 * ((2000.0 * 2.0 + 200.0) / (ea_rope * 4.0 * 2.0) + 0.25)
    assert base.home_flex_mm(2000.0, axis=0) == pytest.approx(expected_hf_0, rel=1e-12)
    # Forward l_meas = d + home_flex - F * ((U*d + Y)/(EA*U^2*N) + C_struct)
    hf = np.array([base.home_flex_mm(float(d_home[a]), axis=a) for a in range(2)])
    c_span = np.column_stack([
        base.total_span_compliance_mm_per_n(d_true[:, a], axis=a) for a in range(2)
    ])
    l_meas = d_true + hf[None, :] - f_mat * c_span
    np.testing.assert_allclose(
        base.corrected_distance_matrix(l_meas, f_mat, home_distance_mm=d_home),
        d_true,
        atol=1e-10,
    )
    for a in range(2):
        np.testing.assert_allclose(
            base.corrected_distance_mm(l_meas[:, a], f_mat[:, a], axis=a, home_distance_mm=float(d_home[a])),
            d_true[:, a],
            atol=1e-10,
        )

    # Reject negative or non-finite structural compliance.
    with pytest.raises(ValueError, match="structural_compliance"):
        FlexModel.from_m666({**m666, "structural_compliance": [-0.01, 0.0]}, num_axes=2)
    with pytest.raises(ValueError, match="structural_compliance"):
        FlexModel.from_m666({**m666, "structural_compliance": [float("nan"), 0.0]}, num_axes=2)


def test_spool_trace_corrections_require_a_force_station():
    """A3: a proximal strand tension winds as is; a direction force passes the ideal F/(U*N) projection."""
    model = FlexModel.from_m666({"S": 1000.0, "U": [2.0], "N": [2.0], "R": [50.0], "V": 1}, num_axes=1)
    lengths, ends = np.array([[0.0], [-1000.0]]), np.array([2])
    direction = spool_trace_corrections(model, lengths, np.full((2, 1), 80.0), ends, force_station="direction_force")
    proximal = spool_trace_corrections(model, lengths, np.full((2, 1), 20.0), ends, force_station="proximal_strand")
    np.testing.assert_allclose(direction, proximal, rtol=1e-12)
    np.testing.assert_allclose(proximal, [[1000.0 * (1.0 - 1.0 / 1.02)]], rtol=1e-12)
    np.testing.assert_allclose(model.proximal_strand_tension_matrix(np.array([[80.0]])), [[20.0]])
    with pytest.raises(TypeError):
        spool_trace_corrections(model, lengths, np.full((2, 1), 20.0), ends)
    with pytest.raises(ValueError, match="force_station"):
        spool_trace_corrections(model, lengths, np.full((2, 1), 20.0), ends, force_station="spool_side")
