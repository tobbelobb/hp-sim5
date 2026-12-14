from typing import Sequence

import numpy as np
import pytest

from autocal import autocal as ac
from autocal._autocal_common import _m666_1_from_plan, _m666_from_plan
from autocal.compliance import (
    _probe_material_lengths,
    assess_compliance_probe_sufficiency,
    estimate_compliance_scale,
    has_compliance_probes,
    resolve_measured_stiffness,
)
from autocal.compliance_diagnostics import estimate_compliance_diagnostics
from autocal.flex import FlexModel
from autocal.headless_sim import HeadlessSimulation
from autocal.swivel_pulley import home_line_lengths, line_geometry, swivel_geometry_from_m669

HP3_ANCHORS = np.array([
    [0.0, -1900.0, -280.0],
    [1645.45, 950.0, -280.0],
    [-1645.45, 950.0, -280.0],
    [0.0, 0.0, 2400.0],
])


def _synthetic_probe_dataset(
    anchors,
    *,
    ea_cfg=20000.0,
    ea_true=16000.0,
    ma=None,
    strands=None,
    guy=None,
    m669=None,
    outlier_step=False,
    hysteretic_fraction=0.0,
):
    anchors = np.asarray(anchors, dtype=float)
    n, d = anchors.shape
    ma_arr = np.ones(n) if ma is None else np.asarray(ma, dtype=float)
    strands_arr = np.ones(n) if strands is None else np.asarray(strands, dtype=float)
    guy_arr = np.zeros(n) if guy is None else np.asarray(guy, dtype=float)
    swivel = swivel_geometry_from_m669(m669, n)
    home = home_line_lengths(anchors, swivel=swivel)
    mm_per_deg = np.full(n, 0.5)

    def solve_probe_pose(held, sensor, pos_base, f_base, force_levels, corrupt=False):
        dist0, dir0 = line_geometry(anchors, pos_base[None, :], swivel=swivel)
        dist0 = dist0[0]
        unit = dir0[0]
        c_true = (ma_arr * dist0 + guy_arr) / (ea_true * (ma_arr ** 2) * strands_arr)
        l0 = dist0 - home
        levels = []
        for idx, f in enumerate(force_levels):
            df = float(f - f_base)
            retained_force = max(force_levels[:idx + 1]) - f_base
            compliance_equivalent_df = df + hysteretic_fraction * retained_force
            d_t = np.zeros(n)
            d_t[held] = np.linalg.lstsq(unit[held].T, -compliance_equivalent_df * unit[sensor], rcond=None)[0]
            d_t[sensor] = compliance_equivalent_df
            # Held lines keep constant encoder length dm_held = 0 -> u_h . dp = -c_h * dT_h
            dp = np.linalg.lstsq(unit[held], -c_true[held] * d_t[held], rcond=None)[0]
            # Sensor encoder change: dm_s = -u_s . dp - c_s * dF
            dl = np.zeros(n)
            dl[sensor] = float(-unit[sensor] @ dp - c_true[sensor] * compliance_equivalent_df)
            for j in range(n):
                if j not in held and j != sensor:
                    dl[j] = float(-unit[j] @ dp)
            if corrupt and idx == 2:
                dl[sensor] += 15.0
            levels.append({
                "force_n": float(f),
                "mu_deg": ((l0 + dl) / mm_per_deg).tolist(),
            })
        return levels

    poses = [
        (np.array([150.0, -120.0, 200.0]), [0, 3], 1, 2),
        (np.array([-180.0, 140.0, 350.0]), [1, 3], 2, 0),
        (np.array([90.0, 210.0, 100.0]), [2, 3], 0, 1),
    ]
    sweeps = []
    for k, (pos, fixed, drive, sensor) in enumerate(poses):
        held = sorted(set(fixed) | {drive})
        levels = solve_probe_pose(held, sensor, pos, 2.0, [2.0, 4.0, 6.0, 2.0], corrupt=(outlier_step and k == 0))
        sweeps.append({
            "id": f"sweep_{k + 1:03d}",
            "fixed_anchors": fixed,
            "fixed_lengths": [0.0] * len(fixed),
            "drive_anchor": drive,
            "sensor_anchor": sensor,
            "metadata": {
                "compliance_probes": [{
                    "direction": 0,
                    "drive_anchor": drive,
                    "sensor_anchor": sensor,
                    "levels": levels,
                }]
            },
            "data_points": [],
        })
    return {
        "machine_type": "hangprinter_3" if n == 4 else "cubecorners",
        "num_anchors": n,
        "dimensions": d,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "m666_before_data_collection": {
                "S": ea_cfg,
                "U": ma_arr.tolist(),
                "N": strands_arr.tolist(),
                "Y": guy_arr.tolist(),
            },
            **({"m669": m669} if m669 is not None else {}),
        },
        "sweeps": sweeps,
    }


@pytest.mark.parametrize("ea_true", [16000.0, 20000.0, 25000.0, 40000.0])
def test_estimate_compliance_scale_recovers_true_stiffness(ea_true):
    ds = _synthetic_probe_dataset(
        HP3_ANCHORS,
        ea_cfg=20000.0,
        ea_true=ea_true,
        ma=[2.0, 2.0, 2.0, 4.0],
        strands=[2.0, 2.0, 2.0, 4.0],
        guy=[300.0, 300.0, 300.0, 150.0],
    )
    assert has_compliance_probes(ds)
    est = estimate_compliance_scale(ds, HP3_ANCHORS)
    assert est is not None
    assert est["source"] == "compliance_probe"
    assert est["stiffness_n"] == pytest.approx(ea_true, rel=1e-3)
    assert est["k_hat"] == pytest.approx(20000.0 / ea_true, rel=1e-3)
    assert est["spring_k_multiplier"] == pytest.approx(ea_true / 20000.0, rel=1e-3)
    assert est["num_steps"] == 6


def test_estimate_compliance_scale_resists_outlier_probe_step():
    ds = _synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=20000.0, ea_true=16000.0, outlier_step=True)
    est = estimate_compliance_scale(ds, HP3_ANCHORS)
    assert est is not None
    assert est["stiffness_n"] == pytest.approx(16000.0, rel=0.05)


def test_resolve_measured_stiffness_prefers_probe_and_falls_back_to_varpro():
    ds = _synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=20000.0, ea_true=16000.0)
    vp = {"k_grav_identifiable": True, "k_grav_hat": 1.0, "ea_estimated_n": 20000.0, "ea_cfg_n": 20000.0}
    resolved = resolve_measured_stiffness(ds, HP3_ANCHORS, varpro=vp)
    assert resolved is not None and resolved["source"] == "compliance_probe"
    assert resolved["stiffness_n"] == pytest.approx(16000.0, rel=1e-3)
    assert resolved["effective_span_stiffness_n"] == pytest.approx(16000.0, rel=1e-3)
    # Uniform-workspace probes do not separate L1 from L3 -> never auto-export to M666 S.
    assert resolved["interpretation"] == "effective_span_stiffness"
    assert resolved["export_m666_s"] is False
    assert resolved["export_blocked_reason"] == "l1_l3_not_separated"
    assert resolved["configured_stiffness_provenance"] == "unverified"

    # Without probes, falls back to gravity-separated VarPro estimate (still effective, not L1/L3 separated).
    ds_no_probe = {**ds, "sweeps": [{**s, "metadata": {}} for s in ds["sweeps"]]}
    assert not has_compliance_probes(ds_no_probe)
    vp_good = {"k_grav_identifiable": True, "k_grav_hat": 1.25, "ea_estimated_n": 16000.0, "ea_cfg_n": 20000.0}
    resolved_vp = resolve_measured_stiffness(ds_no_probe, HP3_ANCHORS, varpro=vp_good)
    assert resolved_vp is not None and resolved_vp["source"] == "varpro"
    assert resolved_vp["stiffness_n"] == pytest.approx(16000.0)
    assert resolved_vp["interpretation"] == "effective_span_stiffness"
    assert resolved_vp["export_m666_s"] is False
    assert resolved_vp["export_blocked_reason"] == "varpro_does_not_separate_l1_l3"

    # Unidentifiable VarPro returns None.
    assert resolve_measured_stiffness(ds_no_probe, HP3_ANCHORS, varpro={**vp_good, "k_grav_identifiable": False}) is None


def test_m666_from_plan_emits_measured_stiffness_standalone_and_combined():
    # Fail-closed: an effective-span stiffness without export_m666_s=True must NOT emit M666 S.
    assert _m666_from_plan({"measured_stiffness": {"stiffness_n": 16123.45}}) is None
    assert _m666_from_plan({"measured_stiffness": {"stiffness_n": 16123.45, "export_m666_s": False}}) is None

    # Structural fail-closed guard: export_m666_s=True requires BOTH an exportable intrinsic
    # provenance AND a positive finite intrinsic_rope_stiffness_n (no ambiguous fallbacks).
    for bad in (
        {"stiffness_n": 16123.45, "export_m666_s": True},
        {"intrinsic_rope_stiffness_n": 16123.45, "export_m666_s": True},
        {"stiffness_n": 16123.45, "export_m666_s": True, "stiffness_provenance": "joint_identified"},
        {"stiffness_n": 16123.45, "intrinsic_rope_stiffness_n": 0.0, "export_m666_s": True, "stiffness_provenance": "joint_identified"},
        {"stiffness_n": 16123.45, "intrinsic_rope_stiffness_n": float("nan"), "export_m666_s": True, "stiffness_provenance": "intrinsic_known"},
        {"stiffness_n": 16123.45, "intrinsic_rope_stiffness_n": 16123.45, "export_m666_s": True, "stiffness_provenance": "effective_unseparated"},
        {"stiffness_n": 16123.45, "intrinsic_rope_stiffness_n": 16123.45, "export_m666_s": True, "stiffness_provenance": "unverified"},
        {"stiffness_n": 16123.45, "intrinsic_rope_stiffness_n": 16123.45, "export_m666_s": True, "stiffness_provenance": "legacy_effective"},
    ):
        with pytest.raises(ValueError, match="M666 S"):
            _m666_from_plan({"measured_stiffness": bad})

    # Only an explicitly supported intrinsic rope EA with verified provenance emits M666 S.
    standalone = _m666_from_plan({
        "measured_stiffness": {
            "stiffness_n": 16123.45,
            "intrinsic_rope_stiffness_n": 16123.45,
            "stiffness_provenance": "joint_identified",
            "export_m666_s": True,
        }
    })
    assert standalone == "M666 S16123.5"

    combined = _m666_from_plan({
        "length_model": {
            "find_radii_mode": "global",
            "find_buildup_mode": "off",
            "effective_radii_mm": [30.123, 30.123, 30.123],
            "modeled_buildup_factor": [0.0, 0.0, 0.0],
        },
        "measured_stiffness": {
            "stiffness_n": 16123.45,
            "intrinsic_rope_stiffness_n": 16123.45,
            "stiffness_provenance": "intrinsic_known",
            "export_m666_s": True,
        },
    })
    assert combined == "M666 R30.12:30.12:30.12 Q0 S16123.5"

    # M666.1 C formatting for identified L3 structural compliance.
    assert _m666_1_from_plan({"measured_stiffness": {"structural_compliance_mm_per_n": [0.08, 0.08, 0.08]}}) is None
    assert _m666_1_from_plan({
        "measured_stiffness": {
            "export_m666_1_c": True,
            "structural_compliance_mm_per_n": [0.08, 0.08, 0.08],
        }
    }) == "M666.1 C0.080000:0.080000:0.080000"


def test_headless_apply_parameters_verifies_before_m500_and_fails_on_m500_error():
    service = HeadlessSimulation.__new__(HeadlessSimulation)
    service.manifest = {}
    sent = []
    replies = {
        "M669": "A:0.00, -1900.00, -280.00",
        "M666": "M666 A1 S16000.0 Q0.0000 K0.0150 V1",
        "M500": "Parameters saved",
    }

    def fake_request(kind, line):
        sent.append((kind, line))
        return {"result": {"reply": replies.get(line, "")}}

    service.request = fake_request
    service.apply_parameters(["M669 A0:-1900:-280", "M666 S16000.0"])
    lines = [line for _, line in sent]
    assert lines.index("M666") < lines.index("M500")
    assert lines.index("M669") < lines.index("M500")
    assert service.manifest["saved_parameters_permanent"] is True

    # If firmware ignores M666 S..., apply_parameters must fail loudly BEFORE calling M500.
    sent.clear()
    with pytest.raises(RuntimeError, match="did not accept M666 S24000.0"):
        service.apply_parameters(["M666 S24000.0"])
    assert ("gcode", "M500") not in sent

    # If firmware rejects M669 directly with an error reply, fail loudly BEFORE M500.
    sent.clear()
    replies["M669 A0:-1900:-280"] = "Error: invalid anchor"
    with pytest.raises(RuntimeError, match="Firmware rejected M669"):
        service.apply_parameters(["M669 A0:-1900:-280"])
    assert ("gcode", "M500") not in sent
    replies.pop("M669 A0:-1900:-280")

    # If M500 returns an error reply, apply_parameters must raise.
    sent.clear()
    replies["M500"] = "Error: failed to write config-override.g"
    with pytest.raises(RuntimeError, match="failed to persist parameters with M500"):
        service.apply_parameters(["M666 S16000.0"])
    assert service.manifest["saved_parameters_permanent"] is False


@pytest.mark.parametrize(("fit_args", "collector_args"), [
    (["--base-radii", "30"], []),
    (["--buildup-factor", "0"], []),
    ([], ["--forceBaseRadii", "30"]),
    ([], ["--force-buildup-factor=0.5"]),
])
def test_external_continued_collection_rejects_spool_writes_before_probe(
    tmp_path, monkeypatch, capsys, fit_args, collector_args,
):
    def unexpected_collection(*args, **kwargs):
        pytest.fail("Started the collector with an external spool override")

    monkeypatch.setattr(ac.subprocess, "Popen", unexpected_collection)
    rc = ac.main([
        "--machine-type", "slideprinter", "--dataset", str(tmp_path / "sweeps.json"),
        "--compliance-estimator", "continued", *fit_args,
        "--collector-args", "--server", "http://127.0.0.1:12345", *collector_args,
    ])
    assert rc == 2
    assert "write M666 before measurement" in capsys.readouterr().out


def test_full_auto_prints_and_persists_measured_stiffness_with_m500(tmp_path, monkeypatch, capsys):
    dataset = tmp_path / "sweeps.json"
    dataset.write_text(
        '{"version":"1.0","machine_type":"slideprinter","num_anchors":3,"dimensions":2,'
        '"sweeps":[{"id":"s1","fixed_anchors":[0],"fixed_lengths":[10],"drive_anchor":1,"sensor_anchor":2,'
        '"data_points":[{"l_drive":1,"l_sensor":2}]}]}'
    )
    sent = []

    def fake_plan(path, **_kwargs):
        return {
            "anchors": np.asarray([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]], dtype=float),
            "machine_type": "slideprinter",
            "cost": 1.0,
            "cost_noise_normalized": 1.0,
            "covariance_scaled": np.eye(6, dtype=float),
            "dataset": ac._load_json(path),
            "measured_stiffness": {
                "source": "compliance_probe_joint_l1_l3",
                "interpretation": "intrinsic_rope_ea",
                "stiffness_provenance": "joint_identified",
                "configured_stiffness_provenance": "unverified",
                "export_m666_s": True,
                "stiffness_n": 16250.0,
                "intrinsic_rope_stiffness_n": 16250.0,
                "k_hat": 20000.0 / 16250.0,
                "num_steps": 6,
            },
        }

    replies = {
        "M669": "A:0.00, 0.00, 0.00\nB:1.00, 0.00, 0.00\nC:0.00, 1.00, 0.00",
        "M666": "M666 S16250.00 Q0.0000",
        "M500": "Parameters saved",
    }

    def fake_send(self, srv, cmd):
        sent.append(cmd)
        return replies.get(cmd, "")

    from autocal.stopping import StopDecision
    monkeypatch.setattr(ac, "fit_for_planning", fake_plan)
    monkeypatch.setattr(ac, "_print_ellipse_plan", lambda *a, **kw: None)
    monkeypatch.setattr(ac, "_plan_hits_underconstrained_penalty", lambda *a: False)
    monkeypatch.setattr(ac.StoppingPolicy, "update", lambda *a, **kw: StopDecision(1, True, False, None, "accept"))
    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", fake_send)

    rc = ac.main([
        "--sim", "--no-collect", "--machine-type", "slideprinter", "--dataset", str(dataset),
        "--max-steps", "2", "--collector-args", "--server", "http://127.0.0.1:12345",
    ])
    assert rc == 0
    assert sent == [
        "M669",
        "M666",
        "M669 A0.00:0.00:0.00 B1.00:0.00:0.00 C0.00:1.00:0.00",
        "M666 S16250.0",
        "M669",
        "M666",
        "M500",
    ]
    out = capsys.readouterr().out
    assert "Line model (M666): M666 S16250.0" in out
    assert "Intrinsic rope stiffness (M666 S): S16250.0 N (source=compliance_probe_joint_l1_l3" in out

    sent.clear()
    rc = ac.main([
        "--sim", "--no-collect", "--machine-type", "slideprinter", "--dataset", str(dataset),
        "--compliance-estimator", "continued", "--max-steps", "2",
        "--collector-args", "--server", "http://127.0.0.1:12345",
    ])
    assert rc == 0
    out = capsys.readouterr().out
    assert "continued-loading calibration is report-only" in out
    assert "Line model (M666): M666 S16250.0" in out
    assert sent == []

    # A headless physics service can be attached to a separately owned RRF.
    from contextlib import nullcontext
    from unittest.mock import Mock
    service = Mock(directory=tmp_path)
    service.simulated_seconds.return_value = 0.
    monkeypatch.setattr("autocal.headless_sim.HeadlessSimulation", lambda *_: nullcontext(service))
    import json
    recorded = json.loads(dataset.read_text())
    recorded["spool_trace"] = []
    dataset.write_text(json.dumps(recorded))
    for owned in (False, True):
        service.manifest = {"owned_rrf": owned}
        assert ac.main([
            "--headless-sim", "--machine-type", "slideprinter", "--dataset", str(dataset),
            "--compliance-estimator", "continued", "--max-steps", "2",
            "--collector-args", "--server", "http://127.0.0.1:12345", "--preserve-buildup-factor",
        ]) == 0
        service.apply_parameters.assert_not_called()
        assert sent == []

    # Live RRF path must fail non-zero and skip M500 when firmware ignores M666 S...
    sent.clear()
    replies["M666"] = "M666 S20000.00 Q0.0000"
    rc_bad_m666 = ac.main([
        "--sim", "--no-collect", "--machine-type", "slideprinter", "--dataset", str(dataset),
        "--max-steps", "2", "--collector-args", "--server", "http://127.0.0.1:12345",
    ])
    assert rc_bad_m666 == 1
    assert "M500" not in sent

    # Live RRF path must fail non-zero when M500 returns an error.
    sent.clear()
    replies["M666"] = "M666 S16250.00 Q0.0000"
    replies["M500"] = "Error: SD card not mounted"
    rc_bad_m500 = ac.main([
        "--sim", "--no-collect", "--machine-type", "slideprinter", "--dataset", str(dataset),
        "--max-steps", "2", "--collector-args", "--server", "http://127.0.0.1:12345",
    ])
    assert rc_bad_m500 == 1
    assert "M500" in sent


def test_estimate_compliance_scale_uses_exact_elastic_compatibility_for_redundant_held_lines():
    # 5-anchor 3D machine with 4 held lines (redundant: len(held)=4 > dims=3) and unequal compliances.
    anchors = np.array([
        [0.0, -1900.0, -280.0],
        [1900.0, 0.0, -280.0],
        [0.0, 1900.0, -280.0],
        [-1900.0, 0.0, -280.0],
        [0.0, 0.0, 1900.0],
    ])
    ea_cfg, ea_true = 20000.0, 15000.0
    ma = np.array([1.0, 2.0, 1.0, 2.0, 4.0])
    strands = np.array([1.0, 2.0, 1.0, 2.0, 4.0])
    guy = np.array([500.0, 500.0, 500.0, 500.0, 350.0])
    mm_per_deg = np.full(5, 0.5)
    home = home_line_lengths(anchors)

    # Exact elastic physics for 4 held lines [0, 1, 3, 4] and sensor 2 at two poses.
    sweeps = []
    for k, pos in enumerate([np.array([150.0, -200.0, 250.0]), np.array([-180.0, 120.0, 400.0])]):
        dist0, dir0 = line_geometry(anchors, pos[None, :])
        dist0, unit = dist0[0], dir0[0]
        c_true = (ma * dist0 + guy) / (ea_true * (ma ** 2) * strands)
        l0 = dist0 - home
        held = [0, 1, 3, 4]
        sensor = 2
        k_sys = (unit[held].T * (1.0 / c_true[held])[None, :]) @ unit[held]
        levels = []
        for f in (2.0, 4.0, 6.0):
            df = f - 2.0
            dp = np.linalg.solve(k_sys, df * unit[sensor])
            dl = np.zeros(5)
            dl[sensor] = float(-unit[sensor] @ dp - c_true[sensor] * df)
            levels.append({"force_n": f, "mu_deg": ((l0 + dl) / mm_per_deg).tolist()})
        sweeps.append({
            "id": f"sweep_{k + 1:03d}",
            "fixed_anchors": [0, 4],
            "fixed_lengths": [0.0, 0.0],
            "drive_anchor": 1,
            "sensor_anchor": sensor,
            "metadata": {
                "compliance_probes": [{
                    "direction": 0,
                    "drive_anchor": 1,
                    "sensor_anchor": sensor,
                    "held_anchors": held,
                    "levels": levels,
                }]
            },
            "data_points": [],
        })
    ds = {
        "machine_type": "hangprinter_5",
        "num_anchors": 5,
        "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "m666_before_data_collection": {"S": ea_cfg, "U": ma.tolist(), "N": strands.tolist(), "Y": guy.tolist()},
        },
        "sweeps": sweeps,
    }
    est = estimate_compliance_scale(ds, anchors)
    assert est is not None
    assert est["stiffness_n"] == pytest.approx(ea_true, rel=1e-3)


def test_estimate_compliance_scale_rejects_ill_conditioned_and_noisy_probes():
    # Coplanar held anchors make K_sys singular/ill-conditioned -> must return None.
    coplanar = np.array([
        [0.0, -1900.0, 0.0],
        [1645.45, 950.0, 0.0],
        [-1645.45, 950.0, 0.0],
        [0.0, 500.0, 0.0],
    ])
    ds_singular = _synthetic_probe_dataset(coplanar, ea_cfg=20000.0, ea_true=16000.0)
    assert estimate_compliance_scale(ds_singular, coplanar) is None

    # Wildly inconsistent step estimates (no consensus across probes) -> must return None.
    ds_noisy = _synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=20000.0, ea_true=16000.0)
    scales = (0.3, 1.4, 3.8)
    for idx, sw in enumerate(ds_noisy["sweeps"]):
        probe = sw["metadata"]["compliance_probes"][0]
        s = probe["sensor_anchor"]
        scale = scales[idx % len(scales)]
        base = probe["levels"][0]["mu_deg"][s]
        for lvl in probe["levels"][1:]:
            lvl["mu_deg"][s] = base + (lvl["mu_deg"][s] - base) * scale
    assert estimate_compliance_scale(ds_noisy, HP3_ANCHORS) is None


def test_estimate_compliance_scale_explicitly_pairs_verified_antiphase_probes_before_irls():
    # Construct paired primary/antiphase probes where strong opposite-signed cogging bias
    # (+45% on primary, -45% on antiphase) would otherwise distort or get split by Cauchy IRLS,
    # PLUS one corrupted antiphase pair that IRLS should downweight cleanly as a unit.
    ds = _synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=20000.0, ea_true=16000.0)
    # Duplicate sweeps so we have 4 clean verified pairs + 1 corrupted pair (5 pairs, 10 paired steps).
    base_sweeps = list(ds["sweeps"])
    paired_sweeps = []
    for k in range(5):
        src = base_sweeps[k % len(base_sweeps)]
        p0 = src["metadata"]["compliance_probes"][0]
        s = p0["sensor_anchor"]
        base_mu = p0["levels"][0]["mu_deg"][s]

        def _make_half(role, cog_bias, corrupt=False):
            levels = []
            for lvl_idx, lvl in enumerate(p0["levels"]):
                mu = list(lvl["mu_deg"])
                if lvl_idx > 0 and abs(lvl["force_n"] - p0["levels"][0]["force_n"]) > 0.1:
                    dm = mu[s] - base_mu
                    mu[s] = base_mu + dm * (1.0 + cog_bias) + (25.0 if corrupt and lvl_idx == 2 else 0.0)
                levels.append({"force_n": lvl["force_n"], "mu_deg": mu})
            return {
                "direction": 0,
                "drive_anchor": p0["drive_anchor"],
                "sensor_anchor": s,
                "pair_id": f"pair_{k}",
                "phase_role": role,
                "antiphase_verified": True,
                "levels": levels,
            }

        paired_sweeps.append({
            **src,
            "id": f"sweep_{k + 1:03d}",
            "metadata": {
                "compliance_probes": [
                    _make_half("primary", +0.45, corrupt=(k == 4)),
                    _make_half("antiphase", -0.45, corrupt=False),
                ]
            },
        })
    ds_paired = {**ds, "sweeps": paired_sweeps}
    est = estimate_compliance_scale(ds_paired, HP3_ANCHORS)
    assert est is not None
    assert est["num_antiphase_pairs"] == 10
    assert est["num_steps"] == 10
    assert est["stiffness_n"] == pytest.approx(16000.0, rel=1e-2)

    for sw in ds_paired["sweeps"]:
        for pr in sw["metadata"]["compliance_probes"]:
            pr["phase_levels"] = [
                {"primary_level": i, "companion_level": i, "verified": i in (0, 1)}
                for i in range(len(pr["levels"]))
            ]
    partial = estimate_compliance_scale(ds_paired, HP3_ANCHORS)
    assert partial["num_antiphase_pairs"] == 5
    assert partial["num_steps"] == 10  # primary evidence at high force survives

    # If antiphase_verified is False, probes must NOT be reported as verified antiphase pairs.
    for sw in ds_paired["sweeps"]:
        for pr in sw["metadata"]["compliance_probes"]:
            pr["antiphase_verified"] = False
            pr.pop("phase_levels")
    est_unverified = estimate_compliance_scale(ds_paired, HP3_ANCHORS)
    assert est_unverified is None or est_unverified["num_antiphase_pairs"] == 0


@pytest.mark.parametrize("ea, fraction", [(16000, 0), (18000, 0.35), (25000, 0.15)])
def test_branch_diagnostics_report_the_conditional_material_model(ea, fraction):
    dataset = _synthetic_probe_dataset(HP3_ANCHORS, ea_true=ea, hysteretic_fraction=fraction)
    diagnostics = estimate_compliance_diagnostics(dataset, HP3_ANCHORS)
    assert diagnostics["loading"]["stiffness_n"] == pytest.approx(ea / (1 + fraction), rel=0.002)
    assert diagnostics["unloading"]["stiffness_n"] == pytest.approx(ea, rel=0.01)
    proxies = diagnostics["conditional_material_estimates"]
    assert proxies["hysteretic_fraction_across_probes"]["median"] == pytest.approx(fraction, abs=0.01)
    assert not diagnostics["material_parameters_identifiable"]
    assert diagnostics["primary_cycles"] == 3
    assert all(cycle["return_residual_mm"] is not None for cycle in diagnostics["cycles"])


def test_probe_winding_rewinds_newest_wraps_before_old_material():
    model = FlexModel.from_m666({"S": 100, "V": 1}, num_axes=2)
    rho = [model.spool_rho(np.array([force]), axis=1)[0] for force in (15, 25)]
    lengths, unknown = _probe_material_lengths([0, -2, -3, 1], [10, 20, 30, 10], 1, model)
    assert lengths == pytest.approx([0, -2 * rho[0], -2 * rho[0] - rho[1], 1.0])
    assert unknown == pytest.approx([0, 0, 0, 1.0])


def test_experimental_bootstrap_cadence_rejects_disabled_probes(tmp_path):
    with pytest.raises(SystemExit) as error:
        ac.main(["--sim", "--machine-type", "hangprinter_5_pulley_reduced",
                 "--dataset", str(tmp_path / "sweeps.json"),
                 "--compliance-bootstrap-sweeps", "2", "--no-compliance-probe"])
    assert error.value.code == 2
    assert not (tmp_path / "sweeps.json").exists()


def test_ellipsoid_point_fit_rejects_continued_probe(capsys):
    with pytest.raises(SystemExit) as error:
        ac.main(["--machine-type", "hangprinter_3", "--ellipsoid-shape", "--point-fit", "--compliance-estimator", "continued"])
    assert error.value.code == 2
    assert "--compliance-estimator continued requires --ellipse-shape" in capsys.readouterr().err


def test_python_cli_compliance_probe_flag_forwarding(tmp_path, monkeypatch):
    dataset = tmp_path / "sweeps.json"
    dataset.write_text(
        '{"version":"1.0","machine_type":"hangprinter_3","num_anchors":4,"dimensions":3,"sweeps":[]}'
    )
    seen_collector_args = []

    def fake_run_full_auto(args, spool_opts, machine_type, full_auto_runs, collector_args, headless):
        seen_collector_args.append((args.compliance_probe, list(collector_args)))
        return 0

    monkeypatch.setattr(ac, "_run_full_auto", fake_run_full_auto)
    for extra, expected_state, expected_flag in (
        ([], None, None),
        (["--compliance-estimator", "continued"], None, ["--redistribute-probe-forces"]),
        (["--compliance-probe"], True, ["--compliance-probe", "2,3,1"]),
        (["--no-compliance-probe"], False, ["--no-compliance-probe"]),
    ):
        rc = ac.main(["--no-collect", "--machine-type", "hangprinter_3", "--dataset", str(dataset), *extra])
        assert rc == 0
        state, forwarded = seen_collector_args[-1]
        assert state is expected_state
        assert ("--redistribute-probe-forces" in forwarded) == ("continued" in extra)
        if expected_flag is None:
            assert "--compliance-probe" not in forwarded
            assert "--no-compliance-probe" not in forwarded
        else:
            for tok in expected_flag:
                assert tok in forwarded


def test_fit_step_transient_identifies_sls_and_rejects_inertial_or_ringing_artifacts():
    from autocal.compliance_sysid import fit_step_transient

    t_s = np.concatenate([[0.0], np.arange(0.025, 0.301, 0.025), np.arange(0.35, 1.801, 0.05)])

    # 1. Pure elastic step (h=0) -> no creep detected.
    k_elastic = np.where(t_s > 0.0, 1.15, 0.0)
    fit_el = fit_step_transient(t_s, k_elastic, d_force=8.5, k_settled=1.15)
    assert not fit_el["creep_detected"]
    assert fit_el["k_el"] == pytest.approx(1.15, rel=1e-4)
    assert fit_el["h_step"] == 0.0

    # 2. Viscoelastic SLS creep (k_el=1.1, h=0.35, tau=0.25s) -> accurate recovery.
    k_sls = np.where(t_s > 0.0, 1.1 + (1.1 * 0.35) * (1.0 - np.exp(-t_s / 0.25)), 0.0)
    fit_sls = fit_step_transient(t_s, k_sls, d_force=8.5, k_settled=float(k_sls[-1]))
    assert fit_sls["creep_detected"]
    assert fit_sls["k_el"] == pytest.approx(1.1, rel=0.02)
    assert fit_sls["h_step"] == pytest.approx(0.35, abs=0.02)
    assert fit_sls["tau_load_s"] == pytest.approx(0.25, rel=0.05)

    # 3. SLS creep with stick-slip breakaway delay (t_delay=0.075s).
    k_delay = np.where(t_s > 0.0, 1.0 + 0.30 * (1.0 - np.exp(-np.maximum(0.0, t_s - 0.075) / 0.25)), 0.0)
    fit_delay = fit_step_transient(t_s, k_delay, d_force=8.5, k_settled=float(k_delay[-1]))
    assert fit_delay["creep_detected"]
    assert fit_delay["breakaway_delay_s"] >= 0.05
    assert fit_delay["k_el"] == pytest.approx(1.0, rel=0.03)
    assert fit_delay["tau_load_s"] == pytest.approx(0.25, rel=0.12)

    # 4. Real-hardware guard: 50ms inertial ramp on purely elastic cable must NOT trigger creep.
    k_ramp = np.where(t_s == 0.0, 0.0, np.where(t_s < 0.04, 0.65, 1.0))
    fit_ramp = fit_step_transient(t_s, k_ramp, d_force=8.5, k_settled=1.0)
    assert not fit_ramp["creep_detected"]
    assert fit_ramp["k_el"] == pytest.approx(1.0, rel=1e-4)

    # 5. Real-hardware guard: underdamped 12 Hz mechanical ringing must NOT trigger creep.
    k_ring = np.where(t_s > 0.0, 1.0 + 0.18 * np.exp(-t_s / 0.12) * np.sin(2.0 * np.pi * 12.0 * t_s), 0.0)
    fit_ring = fit_step_transient(t_s, k_ring, d_force=8.5, k_settled=1.0)
    assert not fit_ring["creep_detected"]


def test_timeseries_compliance_recovers_elastic_stiffness_hysteresis_and_recovery():
    from autocal.compliance_sysid import identify_compliance_system

    ea_cfg, ea_true, h_true, tau_load = 20000.0, 18000.0, 0.35, 0.25
    ds = _synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=ea_cfg, ea_true=ea_true, hysteretic_fraction=0.0)
    t_ms = [0.0, *np.arange(25.0, 301.0, 25.0).tolist(), *np.arange(350.0, 1801.0, 50.0).tolist()]
    t_s = np.asarray(t_ms, dtype=float) / 1000.0
    period_deg = 7.2

    def _build_traced_pair(src_sweep, *, cog_frac, comp_h, dt_pair_s, t0_s):
        p0 = src_sweep["metadata"]["compliance_probes"][0]
        sensor = p0["sensor_anchor"]
        base_mu = np.asarray(p0["levels"][0]["mu_deg"], dtype=float)
        # Pure elastic deltas from _synthetic_probe_dataset(h=0)
        el_deltas = [np.asarray(lv["mu_deg"], dtype=float) - base_mu for lv in p0["levels"]]
        forces = [float(lv["force_n"]) for lv in p0["levels"]]

        def _make_cycle(role, phase_offset_deg, cog_sign, h_cycle, start_s):
            levels = []
            cur_mu = base_mu.copy()
            cur_mu[sensor] += phase_offset_deg
            levels.append({
                "force_n": forces[0],
                "mu_deg": cur_mu.tolist(),
                "clock_ms": start_s * 1000.0,
                "direction": "baseline",
            })
            cum_creep_deg = 0.0
            for idx in range(1, len(forces)):
                df = forces[idx] - forces[idx - 1]
                el_step_all = (el_deltas[idx] - el_deltas[idx - 1]).copy()
                # Cogging perturbs sensor displacement oppositely on primary vs antiphase.
                el_step_s = float(el_step_all[sensor]) * (1.0 + cog_sign * cog_frac)
                el_step_all[sensor] = el_step_s
                if df > 0.0:
                    creep_step_s = el_step_s * h_cycle
                    cum_creep_deg += creep_step_s
                    angles_trace = []
                    for ts in t_s:
                        row = cur_mu.copy()
                        if ts > 0.0:
                            row = cur_mu + el_step_all
                            row[sensor] = cur_mu[sensor] + el_step_s + creep_step_s * (1.0 - np.exp(-ts / tau_load))
                        angles_trace.append(row.tolist())
                    next_mu = cur_mu + el_step_all
                    next_mu[sensor] = cur_mu[sensor] + el_step_s + creep_step_s
                else:
                    # Unloading reverses friction by ~5% and keeps retained creep.
                    unload_all = el_step_all.copy()
                    unload_all[sensor] = float(el_deltas[idx][sensor] - el_deltas[idx - 1][sensor]) * 0.94
                    angles_trace = []
                    for ts in t_s:
                        row = cur_mu.copy() if ts == 0.0 else (cur_mu + unload_all)
                        angles_trace.append(row.tolist())
                    next_mu = cur_mu + unload_all
                levels.append({
                    "force_n": forces[idx],
                    "mu_deg": next_mu.tolist(),
                    "clock_ms": (start_s + idx * 1.8) * 1000.0,
                    "force_command_clock_ms": (start_s + (idx - 1) * 1.8) * 1000.0,
                    "direction": "loading" if df > 0 else "unloading",
                    "trace": {"t_ms": t_ms, "angles_deg": angles_trace},
                })
                cur_mu = next_mu
            return {
                "direction": 0,
                "drive_anchor": p0["drive_anchor"],
                "sensor_anchor": sensor,
                "pair_id": f"pair_{src_sweep['id']}",
                "phase_role": role,
                "antiphase_verified": False,
                "antiphase_positioning": {"period_deg": period_deg},
                "levels": levels,
            }

        prim = _make_cycle("primary", 0.0, +1.0, h_true, t0_s)
        comp = _make_cycle("antiphase", 0.5 * period_deg, -1.0, comp_h, t0_s + 5.4 + dt_pair_s)
        # Simulate settled phase_levels failing on levels 1 and 2 due to primary creep.
        phase_levels = [
            {"primary_level": i, "companion_level": i, "verified": (i == 0)}
            for i in range(len(forces))
        ]
        prim["phase_levels"] = phase_levels
        comp["phase_levels"] = phase_levels
        return {**src_sweep, "metadata": {"compliance_probes": [prim, comp]}}

    # Slow recovery (tau_rec=90s -> companion retains >90% -> comp_h ≈ 0)
    sweeps_slow = [
        _build_traced_pair(sw, cog_frac=0.18, comp_h=0.0, dt_pair_s=6.0, t0_s=100.0 * k)
        for k, sw in enumerate(ds["sweeps"])
    ]
    ds_slow = {**ds, "sweeps": sweeps_slow}
    # Default estimator MUST remain settled (never implicitly switching to transient).
    default_est = estimate_compliance_scale(ds_slow, HP3_ANCHORS)
    settled = estimate_compliance_scale(ds_slow, HP3_ANCHORS, estimator="settled")
    elastic = estimate_compliance_scale(ds_slow, HP3_ANCHORS, estimator="transient")
    assert default_est["estimator"] == "settled"
    assert default_est["stiffness_n"] == pytest.approx(settled["stiffness_n"], rel=1e-12)
    assert settled["stiffness_n"] < 15000.0  # biased strongly downward by 35% hysteresis
    assert elastic["estimator"] == "transient"
    assert elastic["stiffness_n"] == pytest.approx(ea_true, rel=0.02)
    assert elastic["num_elastic_antiphase_pairs"] >= 4

    sysid = identify_compliance_system(ds_slow, HP3_ANCHORS)
    assert sysid is not None
    assert sysid["elastic_stiffness_n"] == pytest.approx(ea_true, rel=0.02)
    assert sysid["apparent_transient_compliance"]["apparent_transient_fraction"] == pytest.approx(h_true, abs=0.03)
    assert sysid["apparent_transient_compliance"]["apparent_transient_tau_s"] == pytest.approx(tau_load, rel=0.1)
    assert sysid["hysteretic_fraction"]["estimate"] == pytest.approx(h_true, abs=0.03)
    assert sysid["hysteretic_fraction"]["attribution"] == "apparent_transient_unattributed"
    assert sysid["friction_and_stick_slip"]["reversal_friction_n"] > 0.0
    # Single-step traces cannot separate cable hysteresis from bearing/motor dynamics or identify recovery.
    assert sysid["identifiability"]["cable_hysteresis"] == "unidentified"
    assert sysid["identifiability"]["hysteretic_fraction"] == "unidentified"
    assert sysid["identifiability"]["recovery_time_constant"] == "unidentified"
    assert sysid["slow_recovery"]["tau_rec_s"] is None
    assert sysid["slow_recovery"]["apparent_lower_bound_s"] > 30.0

    diag = estimate_compliance_diagnostics(ds_slow, HP3_ANCHORS)
    assert diag["material_parameters_identifiable"] is False
    assert diag["system_identification"]["elastic_stiffness_n"] == pytest.approx(ea_true, rel=0.02)

    # Even when successive probe ratios drop (fast apparent recovery), recovery remains unidentified.
    sweeps_fast = [
        _build_traced_pair(sw, cog_frac=0.18, comp_h=h_true * (1.0 - np.exp(-6.0 / 10.0)), dt_pair_s=6.0, t0_s=100.0 * k)
        for k, sw in enumerate(ds["sweeps"])
    ]
    sysid_fast = identify_compliance_system({**ds, "sweeps": sweeps_fast}, HP3_ANCHORS)
    assert sysid_fast["identifiability"]["recovery_time_constant"] == "unidentified"
    assert sysid_fast["slow_recovery"]["tau_rec_s"] is None
    assert sysid_fast["slow_recovery"]["companion_retention_ratio"] is not None


def test_friction_reversal_filter_switches_to_continuation_steps_under_companion_deadband():
    from autocal.compliance_sysid import identify_compliance_system

    ea_cfg, ea_true = 20000.0, 18000.0
    ds = _synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=ea_cfg, ea_true=ea_true, hysteretic_fraction=0.0)
    t_ms = [0.0, *np.arange(25.0, 301.0, 25.0).tolist(), *np.arange(350.0, 1201.0, 50.0).tolist()]
    period_deg = 7.2

    sweeps = []
    for k, sw in enumerate(ds["sweeps"]):
        p0 = sw["metadata"]["compliance_probes"][0]
        sensor = p0["sensor_anchor"]
        base_mu = np.asarray(p0["levels"][0]["mu_deg"], dtype=float)
        el_deltas = [np.asarray(lv["mu_deg"], dtype=float) - base_mu for lv in p0["levels"]]
        forces = [float(lv["force_n"]) for lv in p0["levels"]]

        def _make_half(role, offset_deg, rev_scale):
            cur = base_mu.copy()
            cur[sensor] += offset_deg
            levels = [{"force_n": forces[0], "mu_deg": cur.tolist(), "clock_ms": 0.0, "direction": "baseline"}]
            for idx in range(1, len(forces)):
                step = (el_deltas[idx] - el_deltas[idx - 1]).copy()
                if idx == 1:
                    step[sensor] *= rev_scale
                nxt = cur + step
                trace_angles = [cur.tolist()] + [nxt.tolist()] * (len(t_ms) - 1)
                levels.append({
                    "force_n": forces[idx],
                    "mu_deg": nxt.tolist(),
                    "clock_ms": idx * 1200.0,
                    "force_command_clock_ms": (idx - 1) * 1200.0,
                    "direction": "loading" if forces[idx] > forces[idx - 1] else "unloading",
                    "trace": {"t_ms": t_ms, "angles_deg": trace_angles},
                })
                cur = nxt
            return {
                "direction": 0,
                "drive_anchor": p0["drive_anchor"],
                "sensor_anchor": sensor,
                "pair_id": f"pair_{k}",
                "phase_role": role,
                "antiphase_verified": True,
                "antiphase_positioning": {"period_deg": period_deg},
                "levels": levels,
            }

        # Companion step 0->1 loses 30% to friction reversal; step 1->2 is unbiased.
        prim = _make_half("primary", 0.0, 1.0)
        comp = _make_half("antiphase", 0.5 * period_deg, 0.70)
        sweeps.append({**sw, "metadata": {"compliance_probes": [prim, comp]}})

    ds_rev = {**ds, "sweeps": sweeps}
    est = estimate_compliance_scale(ds_rev, HP3_ANCHORS, use_transient_elastic=True)
    assert est is not None
    assert est["friction_reversal_filtered"] is True
    assert est["stiffness_n"] == pytest.approx(ea_true, rel=0.01)

    sysid = identify_compliance_system(ds_rev, HP3_ANCHORS)
    assert sysid["friction_and_stick_slip"]["friction_reversal_filtered"] is True
    assert sysid["friction_and_stick_slip"]["companion_reversal_friction_n"] == pytest.approx(0.30, abs=0.05)
    assert sysid["force_dependent_stiffness"]["status"] == "linear_within_uncertainty"
    assert sysid["force_dependent_stiffness"]["ea_high_to_low_ratio"] == pytest.approx(1.0, abs=0.02)
    assert sysid["force_dependent_stiffness"]["companion_ea_high_to_low_ratio"] == pytest.approx(0.70, abs=0.02)


def test_force_dependent_stiffness_detects_load_stiffening():
    """Braided-rope load stiffening (EA_high > EA_low) is detected from 1x->2x vs 2x->3x elastic steps."""
    from autocal.compliance_sysid import identify_compliance_system

    ea_nom = 20000.0
    ea_low = 16000.0
    ea_high = 22400.0  # +40% stiffer at higher load (ratio = 1.40)
    ds = _synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=ea_nom, ea_true=ea_nom, hysteretic_fraction=0.0)
    t_ms = [0.0, 25.0, 50.0, 100.0, 200.0, 400.0, 700.0, 1000.0]

    sweeps = []
    for sw in ds["sweeps"]:
        p0 = sw["metadata"]["compliance_probes"][0]
        sensor = p0["sensor_anchor"]
        base_mu = np.asarray(p0["levels"][0]["mu_deg"], dtype=float)
        el_deltas = [np.asarray(lv["mu_deg"], dtype=float) - base_mu for lv in p0["levels"]]
        forces = [float(lv["force_n"]) for lv in p0["levels"]]
        cur = base_mu.copy()
        levels = [{"force_n": forces[0], "mu_deg": cur.tolist(), "clock_ms": 0.0, "direction": "baseline"}]
        for idx in range(1, len(forces)):
            step = (el_deltas[idx] - el_deltas[idx - 1]).copy()
            if idx == 1:
                step *= ea_nom / ea_low
            elif idx == 2:
                step *= ea_nom / ea_high
            else:
                step *= ea_nom / (0.5 * (ea_low + ea_high))
            nxt = cur + step
            trace_angles = [cur.tolist()] + [nxt.tolist()] * (len(t_ms) - 1)
            levels.append({
                "force_n": forces[idx],
                "mu_deg": nxt.tolist(),
                "clock_ms": idx * 1200.0,
                "force_command_clock_ms": (idx - 1) * 1200.0,
                "direction": "loading" if forces[idx] > forces[idx - 1] else "unloading",
                "trace": {"t_ms": t_ms, "angles_deg": trace_angles},
            })
            cur = nxt
        sweeps.append({**sw, "metadata": {"compliance_probes": [{**p0, "levels": levels}]}})

    sysid = identify_compliance_system({**ds, "sweeps": sweeps}, HP3_ANCHORS)
    assert sysid is not None
    fds = sysid["force_dependent_stiffness"]
    assert fds["status"] == "detected_stiffening"
    assert fds["ea_low_n"] == pytest.approx(ea_low, rel=0.02)
    assert fds["ea_high_n"] == pytest.approx(ea_high, rel=0.02)
    assert fds["ea_high_to_low_ratio"] == pytest.approx(ea_high / ea_low, rel=0.02)
    assert fds["d_ea_per_n"] == pytest.approx((ea_high - ea_low) / 2.0, rel=0.05)
    assert sysid["identifiability"]["force_dependent_stiffness"] == "detected_stiffening"


def _two_direction_probe_sweeps(anchors, *, ea_cfg=20000.0, ea_true=16000.0):
    """Build realistic bidirectional sweeps (2 sensors, 4 loading steps per sweep)."""
    base = _synthetic_probe_dataset(anchors, ea_cfg=ea_cfg, ea_true=ea_true)
    p0 = {**base["sweeps"][0]["metadata"]["compliance_probes"][0], "held_anchors": [0, 1, 3]}
    p1 = {**base["sweeps"][1]["metadata"]["compliance_probes"][0], "held_anchors": [1, 2, 3]}
    p2 = {**base["sweeps"][2]["metadata"]["compliance_probes"][0], "held_anchors": [0, 2, 3]}
    sweep1 = {
        **base["sweeps"][0],
        "id": "sweep_001",
        "data_points": [{"l_drive": 1.0, "l_sensor": 2.0}],
        "metadata": {"compliance_probes": [{**p0, "direction": 0}, {**p1, "direction": 1}]},
    }
    sweep2 = {
        **base["sweeps"][2],
        "id": "sweep_002",
        "data_points": [{"l_drive": 1.0, "l_sensor": 2.0}],
        "metadata": {"compliance_probes": [{**p2, "direction": 0}, {**p0, "direction": 1}]},
    }
    return {"version": "1.0", **base, "sweeps": [sweep1, sweep2]}


def test_assess_compliance_probe_sufficiency_gating_and_failure_modes():
    ds = _two_direction_probe_sweeps(HP3_ANCHORS, ea_true=16000.0)

    no_anc = assess_compliance_probe_sufficiency(ds, None)
    assert no_anc["should_probe"] is True and no_anc["reason"] == "no_anchors"

    empty_ds = {**ds, "sweeps": []}
    no_est = assess_compliance_probe_sufficiency(empty_ds, HP3_ANCHORS)
    assert no_est["should_probe"] is True and no_est["reason"] == "no_valid_estimate"

    one_sweep = {**ds, "sweeps": ds["sweeps"][:1]}
    d1 = assess_compliance_probe_sufficiency(one_sweep, HP3_ANCHORS)
    assert d1["should_probe"] is True
    assert "probed_sweeps=1<2" in d1["reason"]
    assert "steps=4<8" in d1["reason"]
    assert "sensors=2<3" in d1["reason"]

    d2 = assess_compliance_probe_sufficiency(ds, HP3_ANCHORS)
    assert d2["sufficient"] is True
    assert d2["should_probe"] is False
    assert d2["reason"] == "sufficient"
    assert d2["estimate"]["sensor_anchors"] == [0, 1, 2]
    assert d2["estimate"]["num_probed_sweeps"] == 2
    assert d2["estimate"]["num_steps"] == 8
    assert d2["estimate"]["effective_steps"] == pytest.approx(8.0, abs=0.2)

    same_two_sensors = {**ds, "sweeps": [ds["sweeps"][0], {**ds["sweeps"][0], "id": "sweep_002"}]}
    d_narrow = assess_compliance_probe_sufficiency(same_two_sensors, HP3_ANCHORS)
    assert d_narrow["should_probe"] is True
    assert "sensors=2<3" in d_narrow["reason"]

    noisy = _two_direction_probe_sweeps(HP3_ANCHORS, ea_true=16000.0)
    step_scales = iter((0.75, 1.25, 0.82, 1.18, 0.80, 1.22, 0.78, 1.20))
    for sw in noisy["sweeps"]:
        for pr in sw["metadata"]["compliance_probes"]:
            s = pr["sensor_anchor"]
            base_mu = pr["levels"][0]["mu_deg"][s]
            base_f = pr["levels"][0]["force_n"]
            for lvl in pr["levels"][1:]:
                if abs(lvl["force_n"] - base_f) >= 0.1:
                    lvl["mu_deg"][s] = base_mu + (lvl["mu_deg"][s] - base_mu) * next(step_scales)
    d_noisy = assess_compliance_probe_sufficiency(noisy, HP3_ANCHORS)
    assert d_noisy["should_probe"] is True
    assert d_noisy["estimate"] is not None
    assert "rel_k_std=" in d_noisy["reason"]

    corrupt_third = _two_direction_probe_sweeps(HP3_ANCHORS, ea_true=16000.0)
    pr_sensor1 = corrupt_third["sweeps"][1]["metadata"]["compliance_probes"][0]
    assert pr_sensor1["sensor_anchor"] == 1
    for lvl in pr_sensor1["levels"][1:]:
        lvl["mu_deg"][1] += 25.0
    d_corrupt = assess_compliance_probe_sufficiency(corrupt_third, HP3_ANCHORS)
    assert d_corrupt["should_probe"] is True
    if d_corrupt["estimate"] is not None:
        assert 1 not in d_corrupt["estimate"]["sensor_anchors"]


def test_with_compliance_probe_helper_and_cli_validation(tmp_path, monkeypatch):
    assert ac._with_compliance_probe(["--foo", "--compliance-probe", "2,3,1", "--bar"], enabled=True) == [
        "--foo", "--compliance-probe", "2,3,1", "--bar"
    ]
    assert ac._with_compliance_probe(["--foo", "--compliance-probe", "2,3,1", "--bar"], enabled=False) == [
        "--foo", "--bar", "--no-compliance-probe"
    ]
    assert ac._with_compliance_probe(["--compliance-probe=2,3,1", "--no-compliance-probe"], enabled=False) == [
        "--no-compliance-probe"
    ]

    dataset = tmp_path / "sweeps.json"
    dataset.write_text('{"version":"1.0","machine_type":"hangprinter_3","num_anchors":4,"dimensions":3,"sweeps":[]}')
    captured = []
    monkeypatch.setattr(ac, "full_auto_loop", lambda **kw: captured.append(kw) or 0)

    assert ac.main(["--no-collect", "--machine-type", "hangprinter_3", "--dataset", str(dataset)]) == 0
    assert captured[-1]["compliance_probe_schedule"] == "all"
    assert captured[-1]["compliance_estimator"] == "settled"

    assert ac.main([
        "--no-collect", "--machine-type", "hangprinter_3", "--dataset", str(dataset),
        "--compliance-probe-schedule", "adaptive",
        "--compliance-probe-placement", "sweep-end",
        "--compliance-estimator", "transient",
    ]) == 0
    assert captured[-1]["compliance_probe_schedule"] == "adaptive"
    assert captured[-1]["compliance_estimator"] == "transient"
    assert "--compliance-probe-placement" in captured[-1]["collector_args"]
    assert "sweep-end" in captured[-1]["collector_args"]

    assert ac.main([
        "--no-collect", "--machine-type", "hangprinter_3", "--dataset", str(dataset),
        "--compliance-probe-schedule", "adaptive", "--no-compliance-probe",
    ]) == 0
    assert "--no-compliance-probe" in captured[-1]["collector_args"]

    fresh = tmp_path / "fresh.json"
    with pytest.raises(SystemExit) as err:
        ac.main([
            "--sim", "--machine-type", "hangprinter_5_pulley_reduced", "--dataset", str(fresh),
            "--compliance-bootstrap-sweeps", "2", "--compliance-probe-schedule", "adaptive",
        ])
    assert err.value.code == 2


def test_adaptive_probe_schedule_skips_after_sufficiency_and_recovers_on_missing_probes(tmp_path, monkeypatch):
    import json
    from autocal.stopping import StopDecision

    full_ds = _two_direction_probe_sweeps(HP3_ANCHORS, ea_true=16000.0)
    sweep1, sweep2 = full_ds["sweeps"]
    sweep_no_probe = {**sweep1, "id": "sweep_noprobe", "metadata": {}}

    def _run_scenario(initial_sweeps, collected_sequence):
        dataset_path = tmp_path / f"ds_{len(initial_sweeps)}_{len(collected_sequence)}.json"
        init_ds = {**full_ds, "sweeps": list(initial_sweeps), "spool_trace": []}
        dataset_path.write_text(json.dumps(init_ds))
        collected_cmds = []
        seq = iter(collected_sequence)

        def fake_plan(path, **kwargs):
            ds_now = ac._load_json(path)
            return {
                "anchors": HP3_ANCHORS.copy(),
                "home_offsets_mm": np.zeros(4),
                "machine_type": "hangprinter_3",
                "cost": 1.0,
                "cost_noise_normalized": 1.0,
                "covariance_scaled": np.eye(12, dtype=float),
                "dataset": ds_now,
            }

        def plan_collection(fit, path, **options):
            return {**fit, "collect_command": [
                "node", "autocal/control/cli/collect_sweep_data.mjs",
                "--output-file", str(options["collector_output"]), "--compliance-probe", "2,3,1",
            ]}

        monkeypatch.setattr(ac, "plan_ellipse_sweep", plan_collection)

        def fake_popen(cmd, **_kwargs):
            collected_cmds.append(list(cmd))
            out_idx = cmd.index("--output-file") + 1
            out_file = ac.Path(cmd[out_idx])
            next_sw = next(seq)
            out_file.write_text(json.dumps({**full_ds, "sweeps": [next_sw]}))

            class _Proc:
                def __init__(self):
                    import io
                    self.stdout = io.BytesIO(b"")

                def wait(self, timeout=None):
                    return 0

                def poll(self):
                    return 0

            return _Proc()

        decisions = iter([
            StopDecision(1, True, False, None, "collect"),
            StopDecision(1, True, False, None, "collect"),
            StopDecision(1, True, False, None, "accept"),
        ])
        monkeypatch.setattr(ac, "fit_for_planning", fake_plan)
        monkeypatch.setattr(ac, "_print_ellipse_plan", lambda *a, **kw: None)
        monkeypatch.setattr(ac, "_plan_hits_underconstrained_penalty", lambda *a: False)
        monkeypatch.setattr(ac, "plan_anchor_uncertainty_details", lambda *a, **kw: {"uncertainty_mm": 0.5, "single_unit_coordinates": [], "uncertainty_scope": "fixed_stiffness"})
        monkeypatch.setattr(ac.StoppingPolicy, "update", lambda *a, **kw: next(decisions))
        monkeypatch.setattr(ac.subprocess, "Popen", fake_popen)
        monkeypatch.setattr(ac, "_collector_output_lines", lambda _stream: iter(()))
        monkeypatch.setattr(ac, "_stop_process", lambda _p: None)
        monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", lambda *a, **kw: "")
        monkeypatch.setattr(ac, "apply_calibration", lambda *a, **kw: None)

        rc = ac.main([
            "--machine-type", "hangprinter_3", "--dataset", str(dataset_path),
            "--max-steps", "5", "--compliance-probe", "--compliance-probe-schedule", "adaptive",
        ])
        assert rc == 0
        return collected_cmds

    cmds = _run_scenario([sweep1], [sweep2, {**sweep_no_probe, "id": "sweep_003"}])
    assert len(cmds) == 2
    assert "--no-compliance-probe" not in cmds[0]
    assert "--compliance-probe" in cmds[0]
    assert "--no-compliance-probe" in cmds[1]
    assert "--compliance-probe" not in cmds[1]

    cmds_recover = _run_scenario([sweep_no_probe], [sweep_no_probe, sweep1])
    assert len(cmds_recover) == 2
    assert "--no-compliance-probe" not in cmds_recover[0]
    assert "--no-compliance-probe" not in cmds_recover[1]


def test_adaptive_probe_schedule_during_checked_bootstrap(tmp_path, monkeypatch):
    import json
    from autocal.stopping import StopDecision

    full_ds = _two_direction_probe_sweeps(HP3_ANCHORS, ea_true=16000.0)
    sweep1, sweep2 = full_ds["sweeps"]
    sweep3_clean = {**sweep1, "id": "sweep_003", "metadata": {"sensor_force_profile": {"points": [1]}}}
    profiled_s1 = {**sweep1, "metadata": {**sweep1["metadata"], "sensor_force_profile": {"points": [1]}}}
    profiled_s2 = {**sweep2, "metadata": {**sweep2["metadata"], "sensor_force_profile": {"points": [1]}}}
    profiled_empty = {**sweep1, "id": "sweep_001", "metadata": {"sensor_force_profile": {"points": [1]}}}

    def _run_bootstrap(remeasure_outputs, name):
        dataset_path = tmp_path / f"{name}.json"
        rough_ds = {
            **full_ds,
            "sweeps": [
                {**sweep1, "id": "r1", "metadata": {}},
                {**sweep2, "id": "r2", "metadata": {}},
                {**sweep1, "id": "r3", "fixed_anchors": [2, 3], "drive_anchor": 0, "sensor_anchor": 1, "metadata": {}},
            ],
        }
        cmds = []
        seq = iter(remeasure_outputs)

        def fake_popen(cmd, **_kwargs):
            cmds.append(list(cmd))
            out_file = ac.Path(cmd[cmd.index("--output-file") + 1])
            if len(cmds) == 1:
                out_file.write_text(json.dumps(rough_ds))
            else:
                out_file.write_text(json.dumps({**full_ds, "sweeps": [next(seq)]}))

            class _Proc:
                def __init__(self):
                    import io
                    self.stdout = io.BytesIO(b"")

                def wait(self, timeout=None):
                    return 0

                def poll(self):
                    return 0

            return _Proc()

        monkeypatch.setattr(ac, "assess_rough_geometry", lambda *_a, **_kw: ({"anchors": HP3_ANCHORS.copy()}, {"ready": True}))
        monkeypatch.setattr(ac, "write_sensor_force_profile", lambda p, *_a, **_kw: (p.write_text("{}") or True))
        monkeypatch.setattr(ac, "write_bootstrap_state", lambda *_a, **_kw: None)
        monkeypatch.setattr(ac, "fit_for_planning", lambda path, **_kw: {
            "anchors": HP3_ANCHORS.copy(),
            "home_offsets_mm": np.zeros(4),
            "machine_type": "hangprinter_3",
            "cost": 1.0,
            "cost_noise_normalized": 1.0,
            "covariance_scaled": np.eye(12, dtype=float),
            "dataset": ac._load_json(path),
        })
        monkeypatch.setattr(ac, "_print_ellipse_plan", lambda *a, **kw: None)
        monkeypatch.setattr(ac, "_plan_hits_underconstrained_penalty", lambda *a: False)
        monkeypatch.setattr(ac, "plan_anchor_uncertainty_details", lambda *a, **kw: {"uncertainty_mm": 0.5, "single_unit_coordinates": [], "uncertainty_scope": "fixed_stiffness"})
        monkeypatch.setattr(ac.StoppingPolicy, "update", lambda *a, **kw: StopDecision(1, True, False, None, "accept"))
        monkeypatch.setattr(ac.subprocess, "Popen", fake_popen)
        monkeypatch.setattr(ac, "_collector_output_lines", lambda _stream: iter(()))
        monkeypatch.setattr(ac, "_stop_process", lambda _p: None)
        monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", lambda *a, **kw: "")
        monkeypatch.setattr(ac, "apply_calibration", lambda *a, **kw: None)

        rc = ac.main([
            "--machine-type", "hangprinter_3", "--dataset", str(dataset_path),
            "--no-stretch-varpro", "--max-steps", "2", "--compliance-probe", "--compliance-probe-schedule", "adaptive",
        ])
        assert rc == 0
        return cmds

    cmds_ok = _run_bootstrap([profiled_s1, profiled_s2, sweep3_clean], "boot_ok")
    assert len(cmds_ok) == 4
    assert "--no-compliance-probe" in cmds_ok[0]
    assert "--no-compliance-probe" not in cmds_ok[1]
    assert "--no-compliance-probe" not in cmds_ok[2]
    assert "--no-compliance-probe" in cmds_ok[3]

    cmds_miss = _run_bootstrap([profiled_empty, profiled_s2, profiled_s1], "boot_miss")
    assert len(cmds_miss) == 4
    assert "--no-compliance-probe" in cmds_miss[0]
    assert "--no-compliance-probe" not in cmds_miss[1]
    assert "--no-compliance-probe" not in cmds_miss[2]
    assert "--no-compliance-probe" not in cmds_miss[3]


def test_adaptive_scheduler_rejects_between_cycle_systematic_disagreement():
    """Between-cycle/sensor bias must prevent premature stopping even if within-cycle steps agree."""
    ds = _two_direction_probe_sweeps(HP3_ANCHORS, ea_true=16000.0)
    # Apply systematic per-cycle scale offsets (+15%, -15%, +12%, -12%) while keeping steps within each
    # cycle tightly self-consistent. Pooled step SE can look tight, but between-cycle SE must catch it.
    cycle_scales = iter((1.24, 0.76, 1.22, 0.78))
    for sw in ds["sweeps"]:
        for pr in sw["metadata"]["compliance_probes"]:
            s = pr["sensor_anchor"]
            sc = next(cycle_scales)
            base_mu = pr["levels"][0]["mu_deg"][s]
            for lvl in pr["levels"][1:]:
                lvl["mu_deg"][s] = base_mu + (lvl["mu_deg"][s] - base_mu) * sc
    decision = assess_compliance_probe_sufficiency(ds, HP3_ANCHORS)
    assert decision["should_probe"] is True
    assert decision["between_cycle_rel_se"] is not None
    assert decision["between_cycle_rel_se"] > 0.05
    assert "rel_k_std=" in decision["reason"]


def test_continued_estimator_excludes_initial_bearing_takeup_and_requires_motion():
    ds = _synthetic_probe_dataset(HP3_ANCHORS)
    with pytest.raises(ValueError, match="requires the loading branch"):
        estimate_compliance_scale(ds, HP3_ANCHORS, estimator="continued", branch="unloading")
    for sw in ds["sweeps"]:
        probe, = sw["metadata"]["compliance_probes"]
        levels = probe["levels"]
        sensor = probe["sensor_anchor"]
        # A previous held drop halves the response to the first force step.
        baseline, first = [level["mu_deg"][sensor] for level in levels[:2]]
        for level in levels[1:3]:
            level["mu_deg"][sensor] += (baseline - first) / 2
    result = estimate_compliance_scale(ds, HP3_ANCHORS, estimator="continued")
    assert result["estimator"] == "continued"
    assert result["stiffness_n"] == pytest.approx(16000, rel=.02)
    for sw in ds["sweeps"]:
        probe, = sw["metadata"]["compliance_probes"]
        for level in probe["levels"]:
            level["sigma_deg"] = [1000.] * len(level["mu_deg"])
    assert estimate_compliance_scale(ds, HP3_ANCHORS, estimator="continued") is None
    for sw in ds["sweeps"]:
        probe, = sw["metadata"]["compliance_probes"]
        levels = probe["levels"]
        for level in levels:
            level.pop("sigma_deg")
        levels[1]["mu_deg"] = levels[0]["mu_deg"]
    assert estimate_compliance_scale(ds, HP3_ANCHORS, estimator="continued") is None


def test_compliance_separates_intrinsic_rope_stiffness_from_structural_compliance():
    """Joint L1/L3 identification across poses with varying span lengths, plus S4 decoupling."""
    from autocal.compliance import estimate_rope_and_structural_compliance

    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    ea_true = 80_000.0
    ea_cfg = 100_000.0
    c_struct_true = 0.15  # mm/N constant series structural compliance
    ma = np.ones(n)
    strands = np.ones(n)
    guy = np.full(n, 200.0)
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    # Poses spanning diverse distances so L1 (length-proportional) and L3 (constant) separate cleanly.
    poses = [
        (0, np.array([700.0, -700.0, 200.0])),
        (0, np.array([-700.0, 700.0, 600.0])),
        (1, np.array([-600.0, -500.0, 150.0])),
        (1, np.array([650.0, 650.0, 700.0])),
        (2, np.array([500.0, -600.0, 250.0])),
        (2, np.array([-550.0, 600.0, 750.0])),
    ]
    sweeps = []
    for sw_idx, (sensor, pos) in enumerate(poses):
        held = [a for a in range(n) if a != sensor]
        dist = np.linalg.norm(anchors - pos[None, :], axis=1)
        unit = (anchors - pos[None, :]) / dist[:, None]
        c_true = (ma * dist + guy) / (ea_true * (ma ** 2) * strands) + c_struct_true
        inv_c_h = 1.0 / c_true[held]
        u_h = unit[held]
        k_sys = (u_h.T * inv_c_h[None, :]) @ u_h

        base_len = dist - home_dist
        levels = []
        f0 = 2.0
        for f_val in (f0, 12.0, 22.0):
            df = f_val - f0
            dp = np.linalg.solve(k_sys, df * unit[sensor])
            dm_s_rest = float(-unit[sensor] @ dp - c_true[sensor] * df)
            # With V=1, winding onto the drum uses ONLY intrinsic rope EA_true (never c_struct_true!).
            f_wind = 0.5 * (f0 + f_val)
            rho_s = 1.0 / (1.0 + f_wind / ea_true)
            dm_s_enc = dm_s_rest / rho_s if dm_s_rest < 0.0 else dm_s_rest
            lens = base_len.copy()
            lens[sensor] += dm_s_enc
            levels.append({"force_n": float(f_val), "mu_deg": (lens / mm_per_deg).tolist()})
        sweeps.append({
            "fixed_anchors": held[:2],
            "drive_anchor": held[2],
            "sensor_anchor": sensor,
            "fixed_lengths": [float(base_len[h]) for h in held[:2]],
            "data_points": [],
            "metadata": {
                "compliance_probes": [{
                    "sensor_anchor": sensor,
                    "drive_anchor": held[2],
                    "held_anchors": held,
                    "levels": levels,
                }]
            },
        })

    ds_unconfigured_l3 = {
        "machine_type": "hangprinter_3",
        "num_anchors": n,
        "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "m666_before_data_collection": {
                "S": ea_cfg,
                "U": ma.tolist(),
                "N": strands.tolist(),
                "Y": guy.tolist(),
                "R": [radius] * n,
                "K": 0.0,
                "V": 1,
                "Q": 0.0,
            },
        },
        "sweeps": sweeps,
    }
    joint = estimate_rope_and_structural_compliance(ds_unconfigured_l3, anchors)
    assert joint is not None
    # On noise-free data, both parameters are recovered, yet on a uniform-reeving workspace
    # L1 and L3 remain strongly collinear (|corr| > 0.99), so the diagnostic honestly flags
    # weak joint identifiability rather than overclaiming separation from in-situ probes alone.
    assert joint["rope_stiffness_n"] == pytest.approx(ea_true, rel=1e-2)
    assert joint["structural_compliance_mm_per_n"] == pytest.approx(c_struct_true, abs=1e-3)
    assert abs(joint["corr_l1_l3"]) > 0.99
    assert joint["identifiable"] is False

    # Given an independent intrinsic rope EA (M666 S = ea_true), L3 structural compliance is
    # cleanly identified in situ (cond == 1.0, identifiable == True) without touching M666 S.
    ds_known_ea = {
        **ds_unconfigured_l3,
        "config": {
            **ds_unconfigured_l3["config"],
            "m666_before_data_collection": {
                **ds_unconfigured_l3["config"]["m666_before_data_collection"],
                "S": ea_true,
            },
        },
    }
    l3_only = estimate_rope_and_structural_compliance(ds_known_ea, anchors, fixed_rope_ea=True)
    assert l3_only is not None
    assert l3_only["identifiable"] is True
    assert l3_only["jacobian_cond"] == pytest.approx(1.0)
    assert l3_only["structural_compliance_mm_per_n"] == pytest.approx(c_struct_true, abs=1e-4)
    assert l3_only["rope_stiffness_n"] == pytest.approx(ea_true)

    # When both intrinsic L1 EA and L3 structural_compliance are configured, estimate_compliance_scale
    # confirms k_hat == 1.0 instead of misattributing L3 into M666 S.
    ds_configured = {
        **ds_unconfigured_l3,
        "config": {
            **ds_unconfigured_l3["config"],
            "m666_before_data_collection": {
                **ds_unconfigured_l3["config"]["m666_before_data_collection"],
                "S": ea_true,
                "structural_compliance": [c_struct_true] * n,
            },
        },
    }
    scale_est = estimate_compliance_scale(ds_configured, anchors)
    assert scale_est is not None
    assert scale_est["k_hat"] == pytest.approx(1.0, abs=1e-3)
    assert scale_est["stiffness_n"] == pytest.approx(ea_true, rel=1e-3)


def test_finding1_and_finding5_export_gate_preserves_intrinsic_ea_and_tracks_provenance(tmp_path, monkeypatch, capsys):
    """Finding 1 & 5: effective stiffness must not overwrite M666 S; known rope EA survives and exports M666.1 C."""
    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    ea_true = 100_000.0
    c_struct_true = 0.08  # mm/N; at ~2000 mm span, c_rope ~ 0.02, c_total ~ 0.10 -> effective EA ~ 20,000 N
    ma = np.ones(n)
    strands = np.ones(n)
    guy = np.full(n, 200.0)
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    poses = [
        (0, np.array([500.0, -500.0, 200.0])),
        (0, np.array([-500.0, 500.0, 500.0])),
        (1, np.array([-450.0, -450.0, 250.0])),
        (2, np.array([450.0, 450.0, 450.0])),
    ]
    sweeps = []
    for sensor, pos in poses:
        held = [a for a in range(n) if a != sensor]
        dist = np.linalg.norm(anchors - pos[None, :], axis=1)
        unit = (anchors - pos[None, :]) / dist[:, None]
        c_true = (ma * dist + guy) / (ea_true * (ma ** 2) * strands) + c_struct_true
        k_sys = (unit[held].T * (1.0 / c_true[held])[None, :]) @ unit[held]
        base_len = dist - home_dist
        levels = []
        f0 = 2.0
        for f_val in (f0, 12.0, 22.0):
            df = f_val - f0
            dp = np.linalg.solve(k_sys, df * unit[sensor])
            dm_s_rest = float(-unit[sensor] @ dp - c_true[sensor] * df)
            rho_s = 1.0 / (1.0 + 0.5 * (f0 + f_val) / ea_true)
            lens = base_len.copy()
            lens[sensor] += dm_s_rest / rho_s if dm_s_rest < 0.0 else dm_s_rest
            levels.append({"force_n": float(f_val), "mu_deg": (lens / mm_per_deg).tolist()})
        sweeps.append({
            "fixed_anchors": held[:2],
            "drive_anchor": held[2],
            "sensor_anchor": sensor,
            "fixed_lengths": [float(base_len[h]) for h in held[:2]],
            "data_points": [],
            "metadata": {"compliance_probes": [{
                "sensor_anchor": sensor, "drive_anchor": held[2], "held_anchors": held, "levels": levels,
            }]},
        })

    ds_base = {
        "machine_type": "hangprinter_3", "num_anchors": n, "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "m666_before_data_collection": {
                "S": ea_true, "U": ma.tolist(), "N": strands.tolist(), "Y": guy.tolist(),
                "R": [radius] * n, "K": 0.0, "V": 1, "Q": 0.0,
            },
        },
        "sweeps": sweeps,
    }

    # 1. Legacy/unverified provenance on uniform workspace: effective stiffness is ~20 kN, NOT exported to M666 S.
    res_unverified = resolve_measured_stiffness(ds_base, anchors)
    assert res_unverified is not None
    assert res_unverified["configured_stiffness_provenance"] == "unverified"
    assert res_unverified["interpretation"] == "effective_span_stiffness"
    assert res_unverified["export_m666_s"] is False
    assert res_unverified["export_m666_1_c"] is False
    assert res_unverified["effective_span_stiffness_n"] < 35_000.0
    assert _m666_from_plan({"measured_stiffness": res_unverified}) is None
    assert _m666_1_from_plan({"measured_stiffness": res_unverified}) is None

    # Explicit legacy_effective provenance is preserved and never misclaimed as known material EA.
    ds_legacy = {**ds_base, "config": {**ds_base["config"], "stiffness_provenance": "legacy_effective"}}
    res_legacy = resolve_measured_stiffness(ds_legacy, anchors)
    assert res_legacy is not None
    assert res_legacy["configured_stiffness_provenance"] == "legacy_effective"
    assert res_legacy["export_m666_s"] is False
    assert res_legacy["export_m666_1_c"] is False

    # 2. Independently supplied intrinsic rope EA survives ordinary calibration and exports M666.1 C (~0.08 mm/N).
    res_known = resolve_measured_stiffness(ds_base, anchors, stiffness_provenance="intrinsic_known")
    assert res_known is not None
    assert res_known["configured_stiffness_provenance"] == "intrinsic_known"
    assert res_known["export_m666_s"] is False
    assert res_known["export_m666_1_c"] is True
    assert res_known["structural_compliance_scalar_mm_per_n"] == pytest.approx(c_struct_true, abs=1e-4)
    assert _m666_from_plan({"measured_stiffness": res_known}) is None
    m666_1_cmd = _m666_1_from_plan({"measured_stiffness": res_known})
    assert m666_1_cmd is not None and m666_1_cmd.startswith("M666.1 C0.0800")

    # 3. End-to-end autocal CLI with --known-rope-ea sends M669 + M666.1 (NOT M666 S) and verifies M666.1 before M500.
    ds_path = tmp_path / "known_ea_sweeps.json"
    ds_path.write_text(
        '{"version":"1.0","machine_type":"hangprinter_3","num_anchors":4,"dimensions":3,'
        '"sweeps":[{"id":"s1","fixed_anchors":[0,3],"fixed_lengths":[10,10],"drive_anchor":1,"sensor_anchor":2,'
        '"data_points":[{"l_drive":1,"l_sensor":2}]}]}'
    )
    sent = []
    captured_prov = {}

    def fake_plan(path, **kwargs):
        captured_prov["val"] = kwargs.get("stiffness_provenance")
        return {
            "anchors": anchors,
            "machine_type": "hangprinter_3",
            "cost": 1.0,
            "cost_noise_normalized": 1.0,
            "covariance_scaled": np.eye(9, dtype=float),
            "dataset": ac._load_json(path),
            "measured_stiffness": res_known,
        }

    replies = {
        "M669": "\n".join(f"{ch}:{a[0]:.2f}, {a[1]:.2f}, {a[2]:.2f}" for ch, a in zip("ABCD", anchors)),
        "M666.1": m666_1_cmd,
        "M500": "Parameters saved",
    }

    def fake_send(self, srv, cmd):
        sent.append(cmd)
        return replies.get(cmd, "")

    from autocal.stopping import StopDecision
    monkeypatch.setattr(ac, "fit_for_planning", fake_plan)
    monkeypatch.setattr(ac, "_print_ellipse_plan", lambda *a, **kw: None)
    monkeypatch.setattr(ac, "_plan_hits_underconstrained_penalty", lambda *a: False)
    monkeypatch.setattr(ac.StoppingPolicy, "update", lambda *a, **kw: StopDecision(1, True, False, None, "accept"))
    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", fake_send)

    rc = ac.main([
        "--sim", "--no-collect", "--known-rope-ea", "--machine-type", "hangprinter_3",
        "--dataset", str(ds_path), "--max-steps", "2", "--collector-args", "--server", "http://127.0.0.1:12345",
    ])
    assert rc == 0
    assert captured_prov["val"] == "intrinsic_known"
    assert not any(c.startswith("M666 ") for c in sent)
    assert any(c.startswith("M666.1 C") for c in sent)
    assert "M666.1" in sent and "M500" in sent
    assert sent.index("M666.1") < sent.index("M500")
    out = capsys.readouterr().out
    assert "Structural compliance (M666.1):" in out
    assert "M666 S preserved" in out


def test_finding3_compliance_scale_does_not_scale_configured_structural_compliance():
    """Finding 3: c_total(lambda) = lambda * c_rope + c_struct; doubling rope EA halves c_rope only, leaving c_struct fixed."""
    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    ea_cfg = 40_000.0
    ea_true = 80_000.0  # k_true = 0.5 (rope stiffness doubled)
    c_struct = 0.10  # mm/N configured structural compliance (~2x c_rope at ~2000 mm span)
    ma = np.ones(n)
    strands = np.ones(n)
    guy = np.full(n, 200.0)
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    poses = [
        (0, np.array([300.0, -250.0, 200.0])),
        (1, np.array([-250.0, 300.0, 250.0])),
        (2, np.array([200.0, 250.0, 350.0])),
        (3, np.array([-200.0, -200.0, 150.0])),
    ]
    sweeps = []
    for sensor, pos in poses:
        held = [a for a in range(n) if a != sensor]
        dist = np.linalg.norm(anchors - pos[None, :], axis=1)
        unit = (anchors - pos[None, :]) / dist[:, None]
        # True total compliance: 0.5 * c_rope_cfg + c_struct (NOT 0.5 * (c_rope_cfg + c_struct)!).
        c_true = (ma * dist + guy) / (ea_true * (ma ** 2) * strands) + c_struct
        k_sys = (unit[held].T * (1.0 / c_true[held])[None, :]) @ unit[held]
        base_len = dist - home_dist
        levels = []
        f0 = 2.0
        for f_val in (f0, 12.0, 22.0):
            df = f_val - f0
            dp = np.linalg.solve(k_sys, df * unit[sensor])
            dm_s = float(-unit[sensor] @ dp - c_true[sensor] * df)
            lens = base_len.copy()
            lens[sensor] += dm_s
            levels.append({"force_n": float(f_val), "mu_deg": (lens / mm_per_deg).tolist()})
        sweeps.append({
            "fixed_anchors": held[:2],
            "drive_anchor": held[2],
            "sensor_anchor": sensor,
            "fixed_lengths": [float(base_len[h]) for h in held[:2]],
            "data_points": [],
            "metadata": {"compliance_probes": [{
                "sensor_anchor": sensor, "drive_anchor": held[2], "held_anchors": held, "levels": levels,
            }]},
        })

    ds = {
        "machine_type": "hangprinter_3", "num_anchors": n, "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "m666_before_data_collection": {
                "S": ea_cfg, "U": ma.tolist(), "N": strands.tolist(), "Y": guy.tolist(),
                "R": [radius] * n, "K": 0.0, "V": 0, "Q": 0.0,
                "structural_compliance": [c_struct] * n,
            },
        },
        "sweeps": sweeps,
    }
    est = estimate_compliance_scale(ds, anchors)
    assert est is not None
    # Exact recovery of k_rope = 0.5 (EA_true = 80,000 N); scaling c_struct too would have given k_hat ~ 0.83.
    assert est["k_hat"] == pytest.approx(0.5, abs=1e-4)
    assert est["stiffness_n"] == pytest.approx(ea_true, rel=1e-3)


def test_finding4_joint_l1_l3_reevaluates_s4_at_candidate_ea():
    """Finding 4: joint L1/L3 identification reevaluates S4 drum storage at candidate EA instead of freezing at initial guess."""
    from autocal.compliance import estimate_rope_and_structural_compliance

    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    ea_true = 5_000.0
    ea_cfg = 50_000.0  # 10x wrong initial EA guess!
    c_struct_true = 0.05  # mm/N
    # Strong reeving + guy-wire contrast so L1 and L3 are cleanly identifiable (cond < 20, |corr| < 0.98).
    ma = np.array([1.0, 1.0, 4.0, 4.0])
    strands = np.array([1.0, 1.0, 2.0, 2.0])
    guy = np.array([4000.0, 4000.0, 50.0, 50.0])
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    poses = [
        (0, np.array([400.0, -300.0, 200.0])),
        (1, np.array([-350.0, 400.0, 300.0])),
        (2, np.array([300.0, 350.0, 400.0])),
        (3, np.array([-300.0, -300.0, 250.0])),
    ]
    sweeps = []
    for sensor, pos in poses:
        held = [a for a in range(n) if a != sensor]
        dist = np.linalg.norm(anchors - pos[None, :], axis=1)
        unit = (anchors - pos[None, :]) / dist[:, None]
        c_true = (ma * dist + guy) / (ea_true * (ma ** 2) * strands) + c_struct_true
        k_sys = (unit[held].T * (1.0 / c_true[held])[None, :]) @ unit[held]
        base_len = dist - home_dist
        levels = []
        f0 = 40.0
        for f_val in (f0, 140.0, 240.0):
            df = f_val - f0
            dp = np.linalg.solve(k_sys, df * unit[sensor])
            dm_s_rest = float(-unit[sensor] @ dp - c_true[sensor] * df)
            # S4 winding strain at TRUE EA_true (~2.8% on single-strand axes at 140 N -> big bias if frozen at 50 kN!).
            t_strand = 0.5 * (f0 + f_val) / (ma[sensor] * strands[sensor])
            rho_s = 1.0 / (1.0 + t_strand / ea_true)
            lens = base_len.copy()
            lens[sensor] += dm_s_rest / rho_s if dm_s_rest < 0.0 else dm_s_rest
            levels.append({"force_n": float(f_val), "mu_deg": (lens / mm_per_deg).tolist()})
        sweeps.append({
            "fixed_anchors": held[:2],
            "drive_anchor": held[2],
            "sensor_anchor": sensor,
            "fixed_lengths": [float(base_len[h]) for h in held[:2]],
            "data_points": [],
            "metadata": {"compliance_probes": [{
                "sensor_anchor": sensor, "drive_anchor": held[2], "held_anchors": held, "levels": levels,
            }]},
        })

    ds = {
        "machine_type": "hangprinter_3", "num_anchors": n, "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "m666_before_data_collection": {
                "S": ea_cfg, "U": ma.tolist(), "N": strands.tolist(), "Y": guy.tolist(),
                "R": [radius] * n, "K": 0.0, "V": 1, "Q": 0.0,
            },
        },
        "sweeps": sweeps,
    }
    joint = estimate_rope_and_structural_compliance(ds, anchors, fixed_rope_ea=False)
    assert joint is not None
    assert joint["identifiable"] is True
    # Tight tolerance (<0.1%) proves S4 was reevaluated at candidate EA_true=5000 N (freezing at 50 kN biases by >2.5%).
    assert joint["rope_stiffness_n"] == pytest.approx(ea_true, rel=1e-3)
    assert joint["structural_compliance_mm_per_n"] == pytest.approx(c_struct_true, abs=1e-4)

    # Because joint L1/L3 is cleanly identifiable here, resolve_measured_stiffness allows intrinsic export!
    resolved = resolve_measured_stiffness(ds, anchors)
    assert resolved is not None
    assert resolved["interpretation"] == "intrinsic_rope_ea"
    assert resolved["export_m666_s"] is True
    assert resolved["export_m666_1_c"] is True
    assert resolved["intrinsic_rope_stiffness_n"] == pytest.approx(ea_true, rel=1e-3)
    assert resolved["structural_compliance_scalar_mm_per_n"] == pytest.approx(c_struct_true, abs=1e-4)


def test_remaining1_end_to_end_fit_stage_uses_exported_l1_l3_model_without_mocking(tmp_path):
    """Remaining finding 1: real unmocked fit_ellipse_dataset / plan_next_ellipse_sweep fits, evaluates covariance,
    jackknife, and plans using the exact same L1/L3 physical model that is exported to firmware."""
    import json
    from autocal.anchor_uncertainty import plan_anchor_uncertainty_details
    from autocal.flex import FlexModel
    from autocal.planning_pass import plan_next_ellipse_sweep
    from autocal.pose_fit import dataset_stretch, fit_point_positions, stretch_corrected_lengths
    from autocal.active_learning import SweepConfig
    from autocal.pose_planning import predict_sweep_positions

    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    ea_true = 100_000.0
    c_struct_true = 0.08  # mm/N; ~4x larger than rope compliance at ~2000 mm spans
    ma = np.ones(n)
    strands = np.ones(n)
    guy = np.full(n, 200.0)
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    true_model = FlexModel.from_m666({
        "S": ea_true, "W": 1.0, "U": ma.tolist(), "N": strands.tolist(), "Y": guy.tolist(),
        "R": [radius] * n, "K": 0.0, "V": 0, "Q": 0.0,
        "structural_compliance": [c_struct_true] * n,
    }, num_axes=n)
    assert true_model is not None

    sweep_cfgs = [
        SweepConfig((0, 3), (250.0, -150.0), 1, 2),
        SweepConfig((1, 3), (250.0, -150.0), 2, 0),
        SweepConfig((2, 3), (250.0, -150.0), 0, 1),
        SweepConfig((0, 1), (-120.0, 200.0), 3, 2),
    ]
    sweeps = []
    for sw_idx, cfg in enumerate(sweep_cfgs):
        # Synthesize exact physically consistent sweep points: fixed anchors hold constant encoder
        # lengths while tension-dependent L1+L3 compliance stretches the spans.
        nom_positions = predict_sweep_positions(anchors, cfg, 10, 0.35)
        f_sensor = 8.0 if sw_idx % 2 == 0 else 18.0
        fixed_enc_rel = [float(d) for d in cfg.fixed_deltas_mm]
        drive_nom_rel = np.linalg.norm(anchors[cfg.drive_anchor] - nom_positions, axis=1) - home_dist[cfg.drive_anchor]
        data_points = []
        solved_positions = []
        for p_idx in range(len(nom_positions)):
            pos = nom_positions[p_idx].copy()
            # Fixed-point solve for exact effector pose under constant fixed/drive encoder lengths + L1+L3 stretch.
            for _ in range(15):
                dist = np.linalg.norm(anchors - pos[None, :], axis=1)
                dirs = (anchors - pos[None, :]) / dist[:, None]
                known = np.full(n, np.nan)
                known[cfg.sensor_anchor] = f_sensor
                sel = np.eye(n) * np.isfinite(known)[:, None]
                mat = np.vstack([dirs.T, sel])
                rhs = np.concatenate([[0.0, 0.0, 9.81], np.nan_to_num(known)])
                tensions = np.linalg.solve(mat.T @ mat + 1e-12 * np.eye(n), mat.T @ rhs)
                c_tot = np.array([float(true_model.total_span_compliance_mm_per_n(dist[a], axis=a)) for a in range(n)])
                # Geometric distance targets for the 3 position-controlled lines (fixed_anchors + drive_anchor):
                ctrl_idx = [*cfg.fixed_anchors, cfg.drive_anchor]
                ctrl_enc_rel = [*fixed_enc_rel, float(drive_nom_rel[p_idx])]
                target_dist = np.array([home_dist[a] + rel + tensions[a] * c_tot[a] for a, rel in zip(ctrl_idx, ctrl_enc_rel)])
                # Gauss-Newton update on pos from the 3 controlled lines:
                jac = -dirs[ctrl_idx]
                step = np.linalg.solve(jac.T @ jac + 1e-9 * np.eye(3), jac.T @ (target_dist - dist[ctrl_idx]))
                pos += step
                if np.linalg.norm(step) < 1e-10:
                    break
            dist = np.linalg.norm(anchors - pos[None, :], axis=1)
            dirs = (anchors - pos[None, :]) / dist[:, None]
            known = np.full(n, np.nan)
            known[cfg.sensor_anchor] = f_sensor
            sel = np.eye(n) * np.isfinite(known)[:, None]
            mat = np.vstack([dirs.T, sel])
            rhs = np.concatenate([[0.0, 0.0, 9.81], np.nan_to_num(known)])
            tensions = np.linalg.solve(mat.T @ mat + 1e-12 * np.eye(n), mat.T @ rhs)
            c_tot = np.array([float(true_model.total_span_compliance_mm_per_n(dist[a], axis=a)) for a in range(n)])
            rel_p = dist - tensions * c_tot - home_dist
            solved_positions.append(pos)
            data_points.append({
                "l_drive": float(rel_p[cfg.drive_anchor]),
                "l_sensor": float(rel_p[cfg.sensor_anchor]),
                "raw_angles_deg": (rel_p / mm_per_deg).tolist(),
                "sensor_force_n": float(f_sensor),
            })
        # Build a compliance probe at the sweep's midpoint using the same true L1+L3 compliance.
        mid_pos = solved_positions[len(solved_positions) // 2]
        mid_dist = np.linalg.norm(anchors - mid_pos[None, :], axis=1)
        mid_unit = (anchors - mid_pos[None, :]) / mid_dist[:, None]
        mid_held = [a for a in range(n) if a != cfg.sensor_anchor]
        c_mid = np.array([float(true_model.total_span_compliance_mm_per_n(mid_dist[a], axis=a)) for a in range(n)])
        k_sys = (mid_unit[mid_held].T * (1.0 / c_mid[mid_held])[None, :]) @ mid_unit[mid_held]
        base_len = mid_dist - home_dist
        levels = []
        f0 = 2.0
        for f_val in (f0, 12.0, 22.0):
            df = f_val - f0
            dp = np.linalg.solve(k_sys, df * mid_unit[cfg.sensor_anchor])
            dm_s = float(-mid_unit[cfg.sensor_anchor] @ dp - c_mid[cfg.sensor_anchor] * df)
            lens = base_len.copy()
            lens[cfg.sensor_anchor] += dm_s
            levels.append({"force_n": float(f_val), "mu_deg": (lens / mm_per_deg).tolist()})
        sweeps.append({
            "id": f"s{sw_idx}",
            "fixed_anchors": list(cfg.fixed_anchors),
            "fixed_lengths": fixed_enc_rel,
            "drive_anchor": int(cfg.drive_anchor),
            "sensor_anchor": int(cfg.sensor_anchor),
            "data_points": data_points,
            "metadata": {
                "sensor_force_profile": False,
                "compliance_probes": [{
                    "sensor_anchor": int(cfg.sensor_anchor),
                    "drive_anchor": int(cfg.drive_anchor),
                    "held_anchors": mid_held,
                    "levels": levels,
                }],
            },
        })

    # Dataset starts with known intrinsic rope EA = 100,000 N and unconfigured L3 = 0.
    ds = {
        "version": "1.0",
        "machine_type": "hangprinter_3",
        "num_anchors": n,
        "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "stiffness_provenance": "intrinsic_known",
            "m666_before_data_collection": {
                "S": ea_true, "W": 1.0, "U": ma.tolist(), "N": strands.tolist(), "Y": guy.tolist(),
                "R": [radius] * n, "K": 0.0, "V": 0, "Q": 0.0,
            },
            "force_tuning": {"force_low_n": 0.05, "force_mid_n": 8.0, "force_max_n": 25.0},
        },
        "sweeps": sweeps,
    }
    ds_path = tmp_path / "l3_end_to_end.json"
    ds_path.write_text(json.dumps(ds))

    # Perturbed initial anchor guess so the optimizer actually has to fit geometry.
    guess = anchors + np.array([[0.0, 15.0, -10.0], [-12.0, 10.0, 8.0], [10.0, -12.0, 6.0], [8.0, -8.0, 15.0]])
    plan = plan_next_ellipse_sweep(
        ds_path,
        solve_restarts=1,
        solve_iterations=100,
        solve_optimizer="L-BFGS-B",
        pointwise_residual_mode="sampson",
        pointwise_filtering=False,
        pointwise_global_mad=False,
        sweep_wise_filtering=False,
        sweep_metric="median",
        use_noise_mean=False,
        sigma_source="auto",
        robust_debug=False,
        residuals_csv=None,
        generate_report=False,
        find_radii="off",
        find_buildup_factor="off",
        base_radii=None,
        buildup_factor=None,
        r0_bounds=None,
        b_bounds=None,
        r0_prior_sigma_mm=None,
        b_prior_sigma=None,
        spool_outer_iters=1,
        theta0_mode="zero",
        line_width=0.5,
        sigma_floor_mm=None,
        candidate_count=11,
        delta_min=-300.0,
        delta_max=300.0,
        regularization=1e-6,
        min_fixed_delta_spacing_mm=50.0,
        write_cfg=None,
        collector_output=None,
        collector_args=(),
        fit_home_offsets=False,
        fit_stretch_varpro=False,
        stiffness_provenance="intrinsic_known",
        initial_guess=guess,
    )

    ms = plan["measured_stiffness"]
    pm = plan["physical_model"]
    assert ms is not None
    assert ms["export_m666_s"] is False
    assert ms["export_m666_1_c"] is True
    assert ms["structural_compliance_scalar_mm_per_n"] == pytest.approx(c_struct_true, abs=1e-3)
    assert _m666_from_plan(plan) is None
    m666_1_cmd = _m666_1_from_plan(plan)
    assert m666_1_cmd is not None and m666_1_cmd.startswith("M666.1 C")
    exported_c = [float(v) for v in m666_1_cmd.split("C", 1)[1].split(":")]
    assert exported_c == pytest.approx([c_struct_true] * n, abs=1e-3)

    # Fitted physical_model MUST match the exported model (no absorbed rope-stiffness multiplier!).
    assert pm.spring_k_multiplier == pytest.approx(1.0)
    assert pm.rope_stiffness_n is None
    assert pm.structural_compliance_mm_per_n is not None
    assert list(pm.structural_compliance_mm_per_n) == pytest.approx(ms["structural_compliance_mm_per_n"], abs=1e-6)
    assert plan["pose_fit"]["physical_model"].spring_k_multiplier == pytest.approx(1.0)
    assert list(plan["pose_fit"]["physical_model"].structural_compliance_mm_per_n) == pytest.approx(
        ms["structural_compliance_mm_per_n"], abs=1e-6,
    )
    # Anchors and residuals must reflect the coherent L1+L3 model accurately.
    assert plan["pose_fit"]["rms_mm"] < 0.05
    np.testing.assert_allclose(plan["anchors"], anchors, atol=2.0)

    # Jackknife uncertainty also runs cleanly on the same L1+L3 physical model.
    jk = plan_anchor_uncertainty_details(plan, reestimate_stiffness=True)
    assert jk["uncertainty_mm"] is not None and np.isfinite(jk["uncertainty_mm"])
    assert jk["fold_stiffness_reestimated"] == len(sweep_cfgs)


def test_remaining2_joint_and_fixed_ea_identification_clear_stale_structural_compliance():
    """Remaining finding 2: when firmware has stale nonzero M666.1 C and valid identification finds C_struct == 0,
    Autocal must explicitly export M666.1 C0:... so firmware matches the identified physical model."""
    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    ea_true = 20_000.0
    ea_cfg = 40_000.0
    stale_c_struct = [0.12] * n
    ma = np.array([1.0, 1.0, 4.0, 4.0])
    strands = np.array([1.0, 1.0, 2.0, 2.0])
    guy = np.array([4000.0, 4000.0, 50.0, 50.0])
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    poses = [
        (0, np.array([400.0, -300.0, 200.0])),
        (1, np.array([-350.0, 400.0, 300.0])),
        (2, np.array([300.0, 350.0, 400.0])),
        (3, np.array([-300.0, -300.0, 250.0])),
    ]
    sweeps = []
    for sensor, pos in poses:
        held = [a for a in range(n) if a != sensor]
        dist = np.linalg.norm(anchors - pos[None, :], axis=1)
        unit = (anchors - pos[None, :]) / dist[:, None]
        # True plant has ZERO structural compliance (c_struct_true = 0.0)!
        c_true = (ma * dist + guy) / (ea_true * (ma ** 2) * strands)
        k_sys = (unit[held].T * (1.0 / c_true[held])[None, :]) @ unit[held]
        base_len = dist - home_dist
        levels = []
        f0 = 2.0
        for f_val in (f0, 12.0, 22.0):
            df = f_val - f0
            dp = np.linalg.solve(k_sys, df * unit[sensor])
            dm_s = float(-unit[sensor] @ dp - c_true[sensor] * df)
            lens = base_len.copy()
            lens[sensor] += dm_s
            levels.append({"force_n": float(f_val), "mu_deg": (lens / mm_per_deg).tolist()})
        sweeps.append({
            "fixed_anchors": held[:2],
            "drive_anchor": held[2],
            "sensor_anchor": sensor,
            "fixed_lengths": [float(base_len[h]) for h in held[:2]],
            "data_points": [],
            "metadata": {"compliance_probes": [{
                "sensor_anchor": sensor, "drive_anchor": held[2], "held_anchors": held, "levels": levels,
            }]},
        })

    ds_stale = {
        "machine_type": "hangprinter_3", "num_anchors": n, "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "m666_before_data_collection": {
                "S": ea_cfg, "U": ma.tolist(), "N": strands.tolist(), "Y": guy.tolist(),
                "R": [radius] * n, "K": 0.0, "V": 0, "Q": 0.0,
                "structural_compliance": stale_c_struct,
            },
        },
        "sweeps": sweeps,
    }
    resolved_joint = resolve_measured_stiffness(ds_stale, anchors)
    assert resolved_joint is not None
    assert resolved_joint["export_m666_s"] is True
    assert resolved_joint["intrinsic_rope_stiffness_n"] == pytest.approx(ea_true, rel=1e-3)
    assert resolved_joint["export_m666_1_c"] is True
    assert resolved_joint["structural_compliance_mm_per_n"] == [0.0] * n
    assert _m666_1_from_plan({"measured_stiffness": resolved_joint}) == "M666.1 C0.000000:0.000000:0.000000:0.000000"

    # Fixed known EA also clears stale nonzero L3 back to 0, while avoiding a redundant M666.1 when already 0.
    ds_stale_known = {
        **ds_stale,
        "config": {
            **ds_stale["config"],
            "m666_before_data_collection": {
                **ds_stale["config"]["m666_before_data_collection"],
                "S": ea_true,
            },
        },
    }
    res_known_stale = resolve_measured_stiffness(ds_stale_known, anchors, stiffness_provenance="intrinsic_known")
    assert res_known_stale is not None
    assert res_known_stale["export_m666_s"] is False
    assert res_known_stale["export_m666_1_c"] is True
    assert _m666_1_from_plan({"measured_stiffness": res_known_stale}) == "M666.1 C0.000000:0.000000:0.000000:0.000000"

    ds_already_zero = {
        **ds_stale_known,
        "config": {
            **ds_stale_known["config"],
            "m666_before_data_collection": {
                **ds_stale_known["config"]["m666_before_data_collection"],
                "structural_compliance": [0.0] * n,
            },
        },
    }
    res_known_zero = resolve_measured_stiffness(ds_already_zero, anchors, stiffness_provenance="intrinsic_known")
    assert res_known_zero is not None
    assert res_known_zero["export_m666_1_c"] is False
    assert _m666_1_from_plan({"measured_stiffness": res_known_zero}) is None


def test_remaining3_l3_automatic_export_guards_residuals_bounds_and_antiphase_pairing():
    """Remaining finding 3: L3 auto-export rejects poor residuals, excessive uncertainty, and bound-pinned fits,
    and reuses verified antiphase pair averaging from the production compliance pipeline."""
    from autocal.compliance import estimate_rope_and_structural_compliance

    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    ea_true = 100_000.0
    ma = np.ones(n)
    strands = np.ones(n)
    guy = np.full(n, 200.0)
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    poses = [
        (0, np.array([400.0, -350.0, 200.0])),
        (1, np.array([-350.0, 400.0, 250.0])),
        (2, np.array([350.0, 350.0, 350.0])),
        (3, np.array([-300.0, -300.0, 180.0])),
    ]

    def _make_ds(c_struct_val: float, noise_mm: Sequence[float] = (), antiphase_bias_mm: float = 0.0):
        sweeps = []
        idx_noise = 0
        for sw_idx, (sensor, pos) in enumerate(poses):
            held = [a for a in range(n) if a != sensor]
            dist = np.linalg.norm(anchors - pos[None, :], axis=1)
            unit = (anchors - pos[None, :]) / dist[:, None]
            c_true = (ma * dist + guy) / (ea_true * (ma ** 2) * strands) + c_struct_val
            k_sys = (unit[held].T * (1.0 / c_true[held])[None, :]) @ unit[held]
            base_len = dist - home_dist
            probes = []
            roles = [("primary", +antiphase_bias_mm), ("antiphase", -antiphase_bias_mm)] if antiphase_bias_mm != 0.0 else [("primary", 0.0)]
            for role, bias in roles:
                levels = []
                f0 = 2.0
                for lvl_i, f_val in enumerate((f0, 12.0, 22.0)):
                    df = f_val - f0
                    dp = np.linalg.solve(k_sys, df * unit[sensor])
                    dm_s = float(-unit[sensor] @ dp - c_true[sensor] * df)
                    if lvl_i > 0:
                        dm_s += bias
                        if idx_noise < len(noise_mm):
                            dm_s += float(noise_mm[idx_noise])
                            idx_noise += 1
                    lens = base_len.copy()
                    lens[sensor] += dm_s
                    levels.append({"force_n": float(f_val), "mu_deg": (lens / mm_per_deg).tolist()})
                probe_entry = {
                    "sensor_anchor": sensor, "drive_anchor": held[2], "held_anchors": held, "levels": levels,
                }
                if antiphase_bias_mm != 0.0:
                    probe_entry.update({
                        "pair_id": f"pair_{sw_idx}",
                        "phase_role": role,
                        "antiphase_verified": True,
                    })
                probes.append(probe_entry)
            sweeps.append({
                "fixed_anchors": held[:2], "drive_anchor": held[2], "sensor_anchor": sensor,
                "fixed_lengths": [float(base_len[h]) for h in held[:2]],
                "data_points": [],
                "metadata": {"compliance_probes": probes},
            })
        return {
            "machine_type": "hangprinter_3", "num_anchors": n, "dimensions": 3,
            "config": {
                "mm_per_degree": mm_per_deg.tolist(),
                "m666_before_data_collection": {
                    "S": ea_true, "U": ma.tolist(), "N": strands.tolist(), "Y": guy.tolist(),
                    "R": [radius] * n, "K": 0.0, "V": 0, "Q": 0.0,
                },
            },
            "sweeps": sweeps,
        }

    # 1. Poor residuals / noisy inconsistent probes -> reported diagnostically, NEVER auto-exported.
    ds_noisy = _make_ds(0.08, noise_mm=[1.2, -1.5, -1.1, 1.8, 1.4, -1.6, -1.3, 1.7])
    l3_noisy = estimate_rope_and_structural_compliance(ds_noisy, anchors, fixed_rope_ea=True)
    assert l3_noisy is not None
    assert l3_noisy["export_acceptable"] is False
    assert l3_noisy["rejection_reason"] in ("poor_fit_residual", "high_uncertainty")
    res_noisy = resolve_measured_stiffness(ds_noisy, anchors, stiffness_provenance="intrinsic_known")
    assert res_noisy is not None
    assert res_noisy["export_m666_1_c"] is False
    assert res_noisy["export_m666_s"] is False
    assert "l3_identification" in res_noisy

    # 2. Pinned to upper bound (unphysical 80 mm/N > 50 mm/N bound) -> rejected for export.
    ds_bound = _make_ds(80.0)
    l3_bound = estimate_rope_and_structural_compliance(ds_bound, anchors, fixed_rope_ea=True)
    assert l3_bound is not None
    assert l3_bound["at_upper_bound"] is True
    assert l3_bound["export_acceptable"] is False
    assert l3_bound["rejection_reason"] == "at_upper_bound"
    res_bound = resolve_measured_stiffness(ds_bound, anchors, stiffness_provenance="intrinsic_known")
    assert res_bound is not None
    assert res_bound["export_m666_1_c"] is False
    assert res_bound["export_m666_s"] is False

    # 3. Verified antiphase pairs cancel cogging bias and pass acceptance cleanly.
    ds_paired = _make_ds(0.08, antiphase_bias_mm=0.6)
    l3_paired = estimate_rope_and_structural_compliance(ds_paired, anchors, fixed_rope_ea=True)
    assert l3_paired is not None
    assert l3_paired["export_acceptable"] is True
    assert l3_paired["structural_compliance_mm_per_n"] == pytest.approx(0.08, abs=1e-4)
    assert l3_paired["rms_mm"] < 1e-4


@pytest.fixture
def corrective_refit_case(tmp_path):
    import json
    from autocal.active_learning import SweepConfig
    from autocal.pose_planning import predict_sweep_positions

    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    sweep_cfgs = [
        SweepConfig((0, 3), (250.0, -150.0), 1, 2),
        SweepConfig((1, 3), (250.0, -150.0), 2, 0),
        SweepConfig((2, 3), (250.0, -150.0), 0, 1),
    ]
    sweeps = []
    for sw_idx, cfg in enumerate(sweep_cfgs):
        pos = predict_sweep_positions(anchors, cfg, 6, 0.35)
        rel = np.linalg.norm(anchors[None, :, :] - pos[:, None, :], axis=2) - home_dist[None, :]
        sweeps.append({
            "id": f"s{sw_idx}",
            "fixed_anchors": list(cfg.fixed_anchors),
            "fixed_lengths": [float(d) for d in cfg.fixed_deltas_mm],
            "drive_anchor": int(cfg.drive_anchor),
            "sensor_anchor": int(cfg.sensor_anchor),
            "data_points": [
                {
                    "l_drive": float(rel[p, cfg.drive_anchor]),
                    "l_sensor": float(rel[p, cfg.sensor_anchor]),
                    "raw_angles_deg": (rel[p] / mm_per_deg).tolist(),
                    "sensor_force_n": 10.0,
                }
                for p in range(len(pos))
            ],
            "metadata": {
                "sensor_force_profile": False,
                "compliance_probes": [{
                    "sensor_anchor": int(cfg.sensor_anchor),
                    "drive_anchor": int(cfg.drive_anchor),
                    "held_anchors": [a for a in range(n) if a != cfg.sensor_anchor],
                    "levels": [{"force_n": 2.0, "mu_deg": [0.0] * n}, {"force_n": 12.0, "mu_deg": [0.0] * n}],
                }],
            },
        })

    ds_path = tmp_path / "failed_corrective_refit.json"
    ds_path.write_text(json.dumps({
        "version": "1.0",
        "machine_type": "hangprinter_3",
        "num_anchors": n,
        "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "stiffness_provenance": "intrinsic_known",
            "m666_before_data_collection": {
                "S": 100_000.0, "W": 1.0, "U": [1.0] * n, "N": [1.0] * n, "Y": [200.0] * n,
                "R": [radius] * n, "K": 0.0, "V": 0, "Q": 0.0,
            },
            "force_tuning": {"force_low_n": 0.05, "force_mid_n": 10.0, "force_max_n": 25.0},
        },
        "sweeps": sweeps,
    }))

    common_kwargs = dict(
        solve_restarts=1, solve_iterations=50, solve_optimizer="L-BFGS-B",
        pointwise_residual_mode="sampson", pointwise_filtering=False, pointwise_global_mad=False,
        sweep_wise_filtering=False, sweep_metric="median", use_noise_mean=False,
        sigma_source="auto", robust_debug=False, residuals_csv=None, generate_report=False,
        find_radii="off", find_buildup_factor="off", base_radii=None, buildup_factor=None,
        r0_bounds=None, b_bounds=None, r0_prior_sigma_mm=None, b_prior_sigma=None,
        spool_outer_iters=1, theta0_mode="zero", line_width=0.5, sigma_floor_mm=None,
        fd_eps_mm=1.0, regularization=1e-6, collector_args=(),
        fit_home_offsets=False, fit_stretch_varpro=False,
        stiffness_provenance="intrinsic_known", initial_guess=anchors,
    )
    return ds_path, common_kwargs


@pytest.mark.parametrize("fit_home_offsets", [False, True])
def test_initial_probe_refit_failure_keeps_geometry_and_friction(corrective_refit_case, monkeypatch, fit_home_offsets):
    from dataclasses import replace
    import autocal.fit_stage as fit_stage

    ds_path, options = corrective_refit_case
    c = (0.08,) * len(options["initial_guess"])
    proposal = {
        "source": "compliance_probe_joint_l1_l3",
        "stiffness_provenance": "joint_identified",
        "intrinsic_rope_stiffness_n": 50_000.0,
        "structural_compliance_mm_per_n": c,
        "export_m666_s": True,
        "export_m666_1_c": True,
    }
    original_fit = fit_stage.fit_pose_least_squares
    baseline = []
    attempts = []
    winding_anchors = tuple(map(tuple, options["initial_guess"]))

    def fit(*args, **kwargs):
        attempts.append(kwargs["fit_home_offsets"])
        if kwargs.get("structural_compliance_mm_per_n") == c:
            assert kwargs["sheave_friction_n"] == 0.4
            assert kwargs["winding_model"] is baseline[0]["physical_model"]
            return {"success": False, "message": "synthetic initial corrective refit failure"}
        result = original_fit(*args, **kwargs)
        result["physical_model"] = replace(result["physical_model"], winding_anchors=winding_anchors)
        baseline.append(result)
        return result

    def resolve(*args, **kwargs):
        assert kwargs["winding_anchors"] == winding_anchors
        return proposal

    monkeypatch.setattr(fit_stage, "fit_pose_least_squares", fit)
    monkeypatch.setattr(fit_stage, "resolve_measured_stiffness", resolve)
    monkeypatch.setattr(fit_stage, "fit_sheave_friction_from_pairs", lambda *a, **kw: {"sheave_friction_n": 0.4})
    result = fit_stage.fit_ellipse_dataset(ds_path, **{**options, "fit_home_offsets": fit_home_offsets})

    assert attempts == [fit_home_offsets, fit_home_offsets]
    np.testing.assert_array_equal(result["anchors"], baseline[0]["anchors"])
    np.testing.assert_array_equal(result["home_offsets_mm"], baseline[0]["home_offsets_mm"])
    assert result["physical_model"].spring_k_multiplier == 1.0
    assert result["physical_model"].structural_compliance_mm_per_n is None
    assert result["physical_model"].rope_stiffness_n is None
    assert result["physical_model"].sheave_friction_n == 0.0
    assert result["sheave_friction"] is None
    assert result["measured_stiffness"]["corrective_refit_failed"]
    assert "corrective_refit_failed" in result["warnings"]
    assert _m666_from_plan(result) is None
    assert _m666_1_from_plan(result) is None


def test_edge1_failed_corrective_refit_atomically_reverts_model_and_export(corrective_refit_case, monkeypatch):
    """Keep earlier applied values after the final corrective refit fails."""
    import autocal.fit_stage as fit_stage

    ds_path, common_kwargs = corrective_refit_case
    n = len(common_kwargs["initial_guess"])

    # Subcase A: initial fit accepts c=0.08, final resolve proposes c=0.14, corrective refit fails ->
    # must atomically keep c=0.08 in BOTH physical_model AND exported M666.1 C!
    accepted_08 = {
        "source": "compliance_probe_l3_fixed_ea",
        "interpretation": "structural_compliance_given_known_rope_ea",
        "configured_stiffness_provenance": "intrinsic_known",
        "stiffness_provenance": "intrinsic_known",
        "export_m666_s": False,
        "export_m666_1_c": True,
        "structural_compliance_mm_per_n": [0.08] * n,
        "structural_compliance_scalar_mm_per_n": 0.08,
    }
    candidate_14 = {
        **accepted_08,
        "structural_compliance_mm_per_n": [0.14] * n,
        "structural_compliance_scalar_mm_per_n": 0.14,
    }
    resolve_calls = {"n": 0}

    def fake_resolve_a(*_a, **_kw):
        resolve_calls["n"] += 1
        return accepted_08 if resolve_calls["n"] == 1 else candidate_14

    orig_fit = fit_stage.fit_pose_least_squares

    def fake_fit_fail_on_14(*args, **kwargs):
        c_arg = kwargs.get("structural_compliance_mm_per_n")
        if c_arg is not None and abs(float(c_arg[0]) - 0.14) < 1e-6:
            return {"success": False, "message": "synthetic corrective refit failure"}
        return orig_fit(*args, **kwargs)

    monkeypatch.setattr(fit_stage, "resolve_measured_stiffness", fake_resolve_a)
    monkeypatch.setattr(fit_stage, "fit_pose_least_squares", fake_fit_fail_on_14)

    res_a = fit_stage.fit_ellipse_dataset(ds_path, **common_kwargs)
    assert "corrective_refit_failed" in res_a["warnings"]
    assert res_a["physical_model"].structural_compliance_mm_per_n == pytest.approx((0.08,) * n)
    assert res_a["measured_stiffness"]["export_m666_1_c"] is True
    assert res_a["measured_stiffness"]["structural_compliance_mm_per_n"] == pytest.approx([0.08] * n)
    assert res_a["measured_stiffness"]["corrective_refit_failed"] is True
    assert _m666_1_from_plan(res_a) == "M666.1 C0.080000:0.080000:0.080000:0.080000"

    # Subcase B: initial fit accepted no L1/L3 export, final resolve proposes joint M666 S + M666.1 C,
    # corrective refit fails -> must keep original model (None overrides) AND block both exports!
    candidate_joint = {
        "source": "compliance_probe_joint_l1_l3",
        "interpretation": "intrinsic_rope_ea",
        "configured_stiffness_provenance": "unverified",
        "stiffness_provenance": "joint_identified",
        "export_m666_s": True,
        "export_m666_1_c": True,
        "intrinsic_rope_stiffness_n": 50_000.0,
        "stiffness_n": 50_000.0,
        "structural_compliance_mm_per_n": [0.11] * n,
        "structural_compliance_scalar_mm_per_n": 0.11,
    }
    resolve_calls["n"] = 0

    def fake_resolve_b(*_a, **_kw):
        resolve_calls["n"] += 1
        return None if resolve_calls["n"] == 1 else candidate_joint

    def fake_fit_fail_on_joint(*args, **kwargs):
        if kwargs.get("rope_stiffness_n") is not None:
            return {"success": False, "message": "synthetic joint corrective refit failure"}
        return orig_fit(*args, **kwargs)

    monkeypatch.setattr(fit_stage, "resolve_measured_stiffness", fake_resolve_b)
    monkeypatch.setattr(fit_stage, "fit_pose_least_squares", fake_fit_fail_on_joint)

    res_b = fit_stage.fit_ellipse_dataset(ds_path, **{**common_kwargs, "stiffness_provenance": "unverified"})
    assert "corrective_refit_failed" in res_b["warnings"]
    assert res_b["physical_model"].spring_k_multiplier == pytest.approx(1.0)
    assert res_b["physical_model"].structural_compliance_mm_per_n is None
    assert res_b["physical_model"].rope_stiffness_n is None
    assert res_b["measured_stiffness"]["export_m666_s"] is False
    assert res_b["measured_stiffness"]["export_m666_1_c"] is False
    assert res_b["measured_stiffness"]["export_blocked_reason"] == "corrective_refit_failed"
    assert _m666_from_plan(res_b) is None
    assert _m666_1_from_plan(res_b) is None

    # A proposal inside the refit tolerance must export the applied value.
    # This difference is small enough to skip the refit, but visible in M666.1.
    resolve_calls["n"] = 0
    near_08 = {
        **accepted_08,
        "structural_compliance_mm_per_n": [0.080009] * n,
        "structural_compliance_scalar_mm_per_n": 0.080009,
    }

    def fake_resolve_near(*_a, **_kw):
        resolve_calls["n"] += 1
        return accepted_08 if resolve_calls["n"] == 1 else near_08

    monkeypatch.setattr(fit_stage, "resolve_measured_stiffness", fake_resolve_near)
    res_near = fit_stage.fit_ellipse_dataset(ds_path, **common_kwargs)
    assert res_near["physical_model"].structural_compliance_mm_per_n == (0.08,) * n
    assert _m666_1_from_plan(res_near) == _m666_1_from_plan(res_a)
    assert "corrective_refit_failed" not in res_near["measured_stiffness"]


def test_edge2_spool_fitting_keeps_identified_l1_l3_diagnostic_only(tmp_path, monkeypatch):
    """Edge case 2 (P2): spool-fitting workflows do not run the L1/L3 corrective refit,
    so any newly identified L1/L3 parameters must remain diagnostic-only (never exported)."""
    import json
    import autocal.fit_stage as fit_stage
    from autocal.active_learning import SweepConfig
    from autocal.pose_planning import predict_sweep_positions

    anchors = np.asarray(HP3_ANCHORS, dtype=float)
    n = anchors.shape[0]
    radius = 30.0
    mm_per_deg = np.full(n, 2.0 * np.pi * radius / 360.0)
    home_dist = np.linalg.norm(anchors, axis=1)

    sweep_cfgs = [
        SweepConfig((0, 3), (250.0, -150.0), 1, 2),
        SweepConfig((1, 3), (250.0, -150.0), 2, 0),
        SweepConfig((2, 3), (250.0, -150.0), 0, 1),
    ]
    sweeps = []
    for sw_idx, cfg in enumerate(sweep_cfgs):
        pos = predict_sweep_positions(anchors, cfg, 6, 0.35)
        rel = np.linalg.norm(anchors[None, :, :] - pos[:, None, :], axis=2) - home_dist[None, :]
        sweeps.append({
            "id": f"s{sw_idx}",
            "fixed_anchors": list(cfg.fixed_anchors),
            "fixed_lengths": [float(d) for d in cfg.fixed_deltas_mm],
            "drive_anchor": int(cfg.drive_anchor),
            "sensor_anchor": int(cfg.sensor_anchor),
            "data_points": [
                {
                    "l_drive": float(rel[p, cfg.drive_anchor]),
                    "l_sensor": float(rel[p, cfg.sensor_anchor]),
                    "raw_angles_deg": (rel[p] / mm_per_deg).tolist(),
                    "sensor_force_n": 10.0,
                }
                for p in range(len(pos))
            ],
            "metadata": {"sensor_force_profile": False},
        })

    ds_path = tmp_path / "spool_fit_l1_l3.json"
    ds_path.write_text(json.dumps({
        "version": "1.0",
        "machine_type": "hangprinter_3",
        "num_anchors": n,
        "dimensions": 3,
        "config": {
            "mm_per_degree": mm_per_deg.tolist(),
            "m666_before_data_collection": {
                "S": 100_000.0, "W": 1.0, "U": [1.0] * n, "N": [1.0] * n, "Y": [200.0] * n,
                "R": [radius] * n, "O": [1] * n, "L": [20] * n, "H": [20] * n,
                "K": 0.0, "V": 0, "Q": 0.0,
            },
            "force_tuning": {"force_low_n": 0.05, "force_mid_n": 10.0, "force_max_n": 25.0},
        },
        "sweeps": sweeps,
    }))

    monkeypatch.setattr(fit_stage, "resolve_measured_stiffness", lambda *_a, **_kw: {
        "source": "compliance_probe_joint_l1_l3",
        "interpretation": "intrinsic_rope_ea",
        "configured_stiffness_provenance": "unverified",
        "stiffness_provenance": "joint_identified",
        "export_m666_s": True,
        "export_m666_1_c": True,
        "intrinsic_rope_stiffness_n": 55_000.0,
        "stiffness_n": 55_000.0,
        "structural_compliance_mm_per_n": [0.09] * n,
        "structural_compliance_scalar_mm_per_n": 0.09,
    })

    fit = fit_stage.fit_ellipse_dataset(
        ds_path,
        solve_restarts=1, solve_iterations=50, solve_optimizer="L-BFGS-B",
        pointwise_residual_mode="sampson", pointwise_filtering=False, pointwise_global_mad=False,
        sweep_wise_filtering=False, sweep_metric="median", use_noise_mean=False,
        sigma_source="auto", robust_debug=False, residuals_csv=None, generate_report=False,
        find_radii="global", find_buildup_factor="off", base_radii=None, buildup_factor=None,
        r0_bounds=None, b_bounds=None, r0_prior_sigma_mm=None, b_prior_sigma=None,
        spool_outer_iters=1, theta0_mode="zero", line_width=0.5, sigma_floor_mm=None,
        fd_eps_mm=1.0, regularization=1e-6, collector_args=(),
        fit_home_offsets=False, fit_stretch_varpro=False, initial_guess=anchors,
    )
    assert fit["measured_stiffness"]["export_m666_s"] is False
    assert fit["measured_stiffness"]["export_m666_1_c"] is False
    assert fit["measured_stiffness"]["export_blocked_reason"] == "spool_fit_l1_l3_diagnostic_only"
    m666_cmd = _m666_from_plan(fit)
    assert m666_cmd is not None and "R" in m666_cmd and " S" not in m666_cmd
    assert _m666_1_from_plan(fit) is None
