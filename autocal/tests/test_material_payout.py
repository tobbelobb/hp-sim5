"""One material-payout boundary below sweep, probe and VarPro (S5/S6, A14)."""

import numpy as np
import pytest

from autocal.compliance import _probe_material_lengths, _traced_probe_material
from autocal.flex import FlexModel, SpoolStack, replay_spool_material
from autocal.pose_fit import ProbeSpoolReplay, dataset_spool_corrections

ANCHORS = np.array([
    [0.0, -1900.0, -280.0],
    [1645.45, 950.0, -280.0],
    [-1645.45, 950.0, -280.0],
    [0.0, 0.0, 2400.0],
])
# Known S6 prewind of 100 N on every drum with intrinsic EA 1,000 N: rho_init = 1 / 1.1.
M666 = {"S": 1000.0, "V": 1, "Z": [100.0] * 4, "U": [1.0] * 4, "N": [1.0] * 4}
SENSOR = 2


def _prewound_model():
    return FlexModel.from_m666(M666, num_axes=4)


def _traced_dataset():
    """The sensor pays out 100 mm, winds 40 mm back at 40 N and pays out 60 mm at 20 N.

    A data point and the probe's levels sit at the same reads, so the sweep fit and the probe
    must see the same material coordinate there.
    """
    sensor_lengths = [0.0, 100.0, 60.0, 120.0]
    sensor_forces = [None, 20.0, 40.0, 20.0]
    rows = np.zeros((4, 4))
    rows[:, SENSOR] = sensor_lengths
    forces = [[None] * 4 for _ in range(4)]
    for axis_forces, force in zip(forces, sensor_forces):
        axis_forces[SENSOR] = force
    trace = {
        "session_id": "s1", "mm_per_degree": [1.0] * 4, "encoder_rezeroed": False, "read_count": 4,
        "read": [0, 1, 2, 3], "time_ms": [0.0, 1000.0, 2000.0, 3000.0],
        "angles_deg": rows.T.tolist(), "forces_n": [list(axis) for axis in zip(*forces)],
    }
    levels = [{"force_n": force or 20.0, "mu_deg": rows[k].tolist(),
               "spool_trace_session": "s1", "spool_trace_reads": k + 1}
              for k, force in enumerate(sensor_forces)]
    points = [{"l_drive": 0.0, "l_sensor": float(rows[k, SENSOR]), "sensor_force_n": 20.0,
               "spool_trace_session": "s1", "spool_trace_reads": k + 1} for k in range(4)]
    return {
        "machine_type": "hangprinter_3", "num_anchors": 4, "dimensions": 3,
        "config": {"m669": {k: row.tolist() for k, row in zip("ABCD", ANCHORS)},
                   "m666_before_data_collection": M666, "mm_per_degree": [1.0] * 4},
        "sweeps": [{"id": "sweep_001", "fixed_anchors": [0, 3], "fixed_lengths": [0.0, 0.0],
                    "drive_anchor": 1, "sensor_anchor": SENSOR, "data_points": points,
                    "metadata": {"compliance_probes": [{"sensor_anchor": SENSOR, "drive_anchor": 1,
                                                        "levels": levels}]}}],
        "spool_trace": [trace],
    }, rows


def test_known_prewind_pays_out_the_base_density_and_an_unknown_start_flags_it():
    model = _prewound_model()
    motion = np.array([[0.0], [100.0]])
    tension = np.array([[np.nan], [20.0]])
    known = replay_spool_material(model, motion, tension, [1, 2], force_station="direction_force")
    unknown = replay_spool_material(model, motion, tension, [1, 2], force_station="direction_force",
                                    start="unknown")
    assert known.material_mm[1, 0] - known.material_mm[0, 0] == pytest.approx(100.0 / 1.1)
    assert known.history_known.all()
    # The legacy fallback pays the unseen storage out 1:1 and says so.
    assert unknown.material_mm[1, 0] - unknown.material_mm[0, 0] == pytest.approx(100.0)
    assert unknown.unknown_payout_mm[:, 0] == pytest.approx([0.0, 100.0])
    assert not unknown.history_known[1, 0]
    # Its error is bounded by (1 - rho) of the unknown arc.
    error = (unknown.material_mm - known.material_mm)[1, 0]
    assert 0.0 < error <= (1 - 1 / 1.1) * unknown.unknown_payout_mm[1, 0] + 1e-12


def test_replay_matches_the_spool_stack_law_and_the_sweep_correction():
    model = _prewound_model()
    rho = [model.spool_rho(np.array([force]), axis=0)[0] for force in (20.0, 40.0, 20.0)]
    stack = SpoolStack(model._arrays_for(1)["rho_init"][0])
    expected = []
    for length, r in zip((100.0, 60.0, 120.0), rho):
        stack.move(length, r)
        expected.append(stack.material_mm)
    replay = replay_spool_material(model, np.array([[100.0], [60.0], [120.0]]),
                                   np.array([[20.0], [40.0], [20.0]]), [1, 2, 3],
                                   force_station="direction_force")
    np.testing.assert_array_equal(replay.material_mm[:, 0], expected)


def test_traced_probe_and_sweep_fit_see_one_material_coordinate():
    dataset, rows = _traced_dataset()
    model = _prewound_model()
    sweep_correction = dataset_spool_corrections(dataset, model)
    probe = ProbeSpoolReplay(dataset).replays(model)[(0, 0)]
    np.testing.assert_array_equal(probe.correction_mm, sweep_correction)
    assert probe.history_known.all()

    material = _traced_probe_material(dataset, model)(0, 0, rows)
    # The first payout leaves encoder zero on the known S6 base.
    assert material[1, SENSOR] - material[0, SENSOR] == pytest.approx(100.0 / 1.1)
    # Paying out past the 40 mm wound at 40 N continues into the base the first payout left.
    rho_40 = model.spool_rho(np.array([40.0]), axis=SENSOR)[0]
    assert material[3, SENSOR] - material[2, SENSOR] == pytest.approx(40.0 * rho_40 + 20.0 / 1.1)


def test_untraced_probe_keeps_the_bounded_local_fallback():
    dataset, rows = _traced_dataset()
    model = _prewound_model()
    for level in dataset["sweeps"][0]["metadata"]["compliance_probes"][0]["levels"]:
        del level["spool_trace_reads"]
    assert _traced_probe_material(dataset, model)(0, 0, rows) is None
    material, unknown = _probe_material_lengths(rows[:, SENSOR], [20.0, 20.0, 40.0, 20.0], SENSOR, model)
    assert material[1] - material[0] == pytest.approx(100.0)
    assert unknown[-1] == pytest.approx(100.0 + 20.0)


def _trace_probe_levels(dataset, prewind_n):
    """Give a synthetic probe dataset known S6 storage and a collector trace through its levels."""
    from autocal.tests.test_compliance import HP3_ANCHORS

    dataset["config"]["m666_before_data_collection"].update({"V": 1, "Z": [prewind_n] * 4})
    dataset["config"]["m669"] = {k: row.tolist() for k, row in zip("ABCD", HP3_ANCHORS)}
    rows, forces = [[0.0] * 4], [[None] * 4]
    for sweep in dataset["sweeps"]:
        for probe in sweep["metadata"]["compliance_probes"]:
            for level in probe["levels"]:
                rows.append(level["mu_deg"])
                forces.append([level["force_n"] if axis == probe["sensor_anchor"] else 20.0 for axis in range(4)])
                level.update(spool_trace_session="s1", spool_trace_reads=len(rows))
    dataset["spool_trace"] = [{
        "session_id": "s1", "mm_per_degree": dataset["config"]["mm_per_degree"], "encoder_rezeroed": False,
        "read_count": len(rows), "read": list(range(len(rows))), "time_ms": [1000.0 * k for k in range(len(rows))],
        "angles_deg": [list(axis) for axis in zip(*rows)], "forces_n": [list(axis) for axis in zip(*forces)],
    }]
    return dataset


def test_compliance_estimators_take_traced_probes_from_the_shared_replay():
    from autocal.compliance import estimate_compliance_scale, estimate_rope_and_structural_compliance
    from autocal.tests.test_compliance import HP3_ANCHORS, _synthetic_probe_dataset

    dataset = _trace_probe_levels(_synthetic_probe_dataset(HP3_ANCHORS, ea_true=16000.0), 100.0)
    for estimator in ("settled", "transient", "continued"):
        result = estimate_compliance_scale(dataset, HP3_ANCHORS, estimator=estimator)
        assert result["num_traced_probes"] == 3
        assert result["fallback_unknown_payout_mm"] == 0.0
        assert result["stiffness_n"] == pytest.approx(16000.0, rel=0.005)
    joint = estimate_rope_and_structural_compliance(dataset, HP3_ANCHORS, fixed_rope_ea=True)
    assert joint["num_traced_steps"] == joint["num_steps"] > 0


def test_untraced_held_axes_go_through_the_replay_with_the_sensor_force_standing_in():
    from autocal.compliance import _untraced_held_material

    model = FlexModel.from_m666({"S": 1000.0, "V": 1, "U": [1.0] * 4, "N": [1.0] * 4}, num_axes=4)
    # Held axes 0, 1, 3: wind-in, payout, no motion; the sensor force 100 N stands in for theirs.
    d_held = np.array([-11.0, 5.0, 0.0])
    material = _untraced_held_material(d_held, 100.0, [0, 1, 3], model)
    # Wind-in stores at rho(100 N) = 1/1.1; payout into storage of unknown history is 1:1.
    np.testing.assert_allclose(material, [-10.0, 5.0, 0.0], rtol=0, atol=1e-12)
    # Against the held line's own 10 N, the wind-in error is |rho(100) - rho(10)| of the motion,
    # within max(1 - rho(100), 1 - rho(10)) of it.
    own = -11.0 / 1.01
    assert abs(material[0] - own) == pytest.approx(11.0 * abs(1 / 1.1 - 1 / 1.01))
    assert abs(material[0] - own) <= max(1 - 1 / 1.1, 1 - 1 / 1.01) * 11.0


def test_no_autocal_payout_consumer_converts_storage_outside_the_replay():
    """A14 reopens if a consumer bypasses `replay_spool_material`: only flex.py may call rho directly."""
    import re
    from pathlib import Path

    root = Path(__file__).resolve().parents[1]
    call = re.compile(r"\.spool_rho(_matrix|_strand_matrix)?\(")
    offenders = [f"{path.relative_to(root)}:{n}" for path in sorted(root.rglob("*.py"))
                 if "tests" not in path.parts and path.name != "flex.py"
                 for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1)
                 if call.search(line)]
    assert offenders == []
