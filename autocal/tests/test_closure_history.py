"""Path memory, motor phase and the previously refused reeved-machine recording."""
from copy import deepcopy
import json
from pathlib import Path
import tarfile

import numpy as np
import pytest

from autocal import autocal as cli
from autocal.closure_history import ClosureHistory, retained_extension_mm
from autocal.design import joint_fit
from autocal.observations import hardware_observations
from autocal.pose_observations import dataset_stretch
from autocal.rough_bootstrap import assess_rough_geometry
from autocal.tools.imperfect_machine import convention_frame


def test_recovery_at_a_different_span_leaves_a_net_change():
    # A long dwell before and after each change makes both endpoint histories
    # reach the same strain. No stored line changes length in this model.
    times = np.arange(6) * 2_000_000.
    strain = np.array([0., .001, .001, .001, 0., 0.])[:, None]
    span = np.array([2000., 2000., 2000., 1000., 1000., 1000.])[:, None]
    moving = retained_extension_mm(span, strain, times)
    fixed = retained_extension_mm(np.full_like(span, 2000.), strain, times)
    np.testing.assert_allclose(moving[[0, 2, 3, 5], 0], [0., 2., 2., 1.], atol=1e-10)
    assert fixed[-1, 0] == pytest.approx(0., abs=1e-10)
    np.testing.assert_array_equal(moving[:4], retained_extension_mm(span[:4], strain[:4], times[:4]))
    with pytest.raises(ValueError, match="timestamps"):
        retained_extension_mm(span, strain, times[::-1])


def test_elapsed_time_and_duplicate_read():
    times = np.array([0., 1000., 1000., 61_000.])
    strain = np.array([.001, .001, 0., 0.])[:, None]
    result = retained_extension_mm(np.full_like(strain, 1000.), strain, times)
    after_load = 1 - np.exp(-4)
    np.testing.assert_allclose(result[:, 0], [0., after_load, after_load, after_load / np.e])


def test_phase_response_is_independent_of_each_encoder_zero():
    rng = np.random.default_rng(42)
    phase = rng.uniform(-np.pi, np.pi, (20, 5))
    response = rng.normal(size=(20, 5, 5))

    def gram(angles):
        columns = ClosureHistory(phase_rad=angles).phase_columns(response)
        jac = np.concatenate(columns, axis=2).reshape(100, 10)
        return jac @ jac.T

    np.testing.assert_allclose(gram(phase), gram(phase + rng.normal(size=5)), atol=1e-12)


def test_unsupported_effects_drop_before_validation_and_retention_cannot_reverse():
    history = ClosureHistory(np.ones((8, 1)), np.zeros((8, 1)))
    covariance = np.eye(3) * .001
    small = history.supported(np.array([.01, .01, .02]), covariance, .1)
    assert small.retained_mm is None and small.phase_rad is None
    reversed_load = history.supported(np.array([-.5, .2, .2]), covariance, .1)
    assert reversed_load.retained_mm is None and reversed_load.phase_rad is history.phase_rad
    assert history.supported(np.array([.3, .2, .2]), covariance, .1) is history


def test_retention_uses_elapsed_time_and_strand_load_on_a_common_clock():
    anchors = np.array([[0., -1900., -270.], [1700., 950., -250.],
                        [-1700., 950., -280.], [0., 0., 2000.]])
    line = dict(S=20000., X=40., U=2., N=3., Y=400., W=.08)
    config = dict(mm_per_degree=[1.] * 4, m666_before_data_collection=line)
    points = [dict(sensor_force_n=6., spool_trace_session=name, spool_trace_reads=1,
                   clock_source="simulation", clock_time_ms=t)
              for name, t in (("first", 0.), ("second", 1000.))]
    segments = [dict(session_id=name, read_count=1, read=[0], angles_deg=[[0.]] * 4,
                     forces_n=[[6.], [6.], [6.], [60.]], clock="shared", time_ms=[t],
                     mm_per_degree=config["mm_per_degree"])
                for name, t in (("first", 0.), ("second", 1000.))]
    data = dict(config=config, machine_type="hangprinter_3", num_anchors=4, dimensions=3,
                sweeps=[dict(sensor_anchor=1, drive_anchor=0, data_points=points)], spool_trace=segments)
    stretch = dataset_stretch(data, require_pose_evidence=False)

    def history():
        return ClosureHistory.from_dataset(data, anchors, stretch, use_noise_mean=True)

    assert history().phase_rad is None
    retained = history().retained_mm
    np.testing.assert_array_equal(retained[0], np.zeros(4))
    expected = (np.linalg.norm(anchors, axis=1) + 200.) * (1 - np.exp(-4))
    np.testing.assert_allclose(retained[1], expected * np.array([6., 6., 6., 40.]) / (6 * 20000))
    segments[1]["time_ms"] = [-1.]
    assert history().retained_mm is None
    segments[1].update(clock="unrelated", time_ms=[1000.])
    assert history().retained_mm is None
    segments[1].pop("time_ms")
    assert history().retained_mm is None
    segments[1]["time_ms"] = [1000.]
    points[1].pop("clock_time_ms")
    assert history().retained_mm is None


def test_retention_reaches_a_measurement_after_a_compacted_stationary_dwell():
    # The load changes at 1 ms. The collector then reads a stationary machine
    # at 0.5 s and samples it from 1.8 s to 2.2 s. The trace keeps neither
    # read, so the measurement is 2 s after its last stored row.
    anchors = np.array([[0., -1900., -270.], [1700., 950., -250.],
                        [-1700., 950., -280.], [0., 0., 2000.]])
    line = dict(S=20000., X=40., U=2., N=3., Y=400., W=.08)
    config = dict(mm_per_degree=[1.] * 4, m666_before_data_collection=line)
    point = dict(sensor_force_n=6., spool_trace_session="only", spool_trace_reads=4,
                 clock_source="simulation", clock_time_ms=1800.,
                 noise_clock_start_ms=1800., noise_clock_end_ms=2200.)

    def retained(reads, times, start_ms=1800., end_ms=2200.):
        loads = [None] + [6.] * (len(reads) - 1)
        segment = dict(session_id="only", read_count=4, read=reads, time_ms=times, clock="headless",
                       angles_deg=[[0.] * len(reads)] * 4, mm_per_degree=config["mm_per_degree"],
                       forces_n=[loads, loads, loads, [None] + [60.] * (len(reads) - 1)])
        data = dict(config=config, machine_type="hangprinter_3", num_anchors=4, dimensions=3,
                    sweeps=[dict(sensor_anchor=1, drive_anchor=0, data_points=[
                        dict(point, noise_clock_start_ms=start_ms, noise_clock_end_ms=end_ms)])],
                    spool_trace=[segment])
        stretch = dataset_stretch(data, require_pose_evidence=False)
        return ClosureHistory.from_dataset(data, anchors, stretch, use_noise_mean=True).retained_mm[0]

    compacted = retained([0, 1], [0., 1.])
    np.testing.assert_allclose(compacted, retained([0, 1, 2, 3], [0., 1., 500., 2000.]), rtol=1e-12)
    settled = retained([0, 1], [0., 1.], 1e7, 1e7)
    settled_fraction = 1 - (np.exp(-1999 / 250) + np.exp(-2000 / 250)) / 2
    np.testing.assert_allclose(compacted, settled * settled_fraction, rtol=1e-9)
    # The last stored row alone would report almost none of this response.
    np.testing.assert_allclose(retained([0, 1], [0., 1.], 1., 1.), settled * -np.expm1(-1 / 250) / 2,
                               rtol=1e-9)


@pytest.fixture(scope="module")
def hp5r_stress():
    archive = (Path(__file__).resolve().parents[2] /
               "research/output/session-2026-12-12-autocal-design/evidence/joint.tar.xz")
    folder = "candidate/hangprinter_5_pulley_reduced_hyst_stickslip"
    with tarfile.open(archive, "r:xz") as source:
        def read(name):
            return json.load(source.extractfile(f"{folder}/{name}.json"))

        rough = hardware_observations(read("sweeps.rough_bootstrap"))
        profiles = hardware_observations(read("sweeps"))
        truth = read("truth")
    seed, report = assess_rough_geometry(rough, joint=True)
    assert report["ready"]
    expected = convention_frame(list(truth.values()))[0]
    return rough, profiles, seed["anchors"], expected


def test_hp5r_stress_recovers_without_waiving_path_validation(hp5r_stress):
    rough, profiles, seed, expected = hp5r_stress
    for count in (3, 6, 8):
        prefix = dict(profiles, sweeps=profiles["sweeps"][:count])
        plan, checks = joint_fit(rough, prefix, seed, precision_mm=1., use_noise_mean=True,
                                 log=lambda _: None, dataset_path="fixture")
        if count == 3:
            assert not checks["accepted"]
            assert "path prediction" in checks["failed_checks"]
            continue
        assert checks["accepted"]
        assert checks["max_path_error_mm"] <= .15 and checks["max_shift_mm"] <= 2.
        assert np.max(np.abs(plan["anchors"] - expected)) < 1.
        assert checks["retained_extension_scale"] > 0
        assert len(checks["phase_amplitude_n"]) == 5
        assert cli._m666_from_plan(plan) is None and cli._m666_1_from_plan(plan) is None


def test_hp5r_stress_rejects_a_persistent_sensor_shift_at_the_same_stop(hp5r_stress):
    # This shift used to hide the failure, passing the path check with a
    # 4.86 mm coordinate error. The sensing motor changes on the return leg.
    rough, profiles, seed, _ = hp5r_stress
    prefix = dict(profiles, sweeps=deepcopy(profiles["sweeps"][:6]))
    for sweep in prefix["sweeps"][-2:]:
        for point in sweep["data_points"]:
            axis = point.get("source_sensor_anchor", sweep["sensor_anchor"])
            role = "sensor" if axis == sweep["sensor_anchor"] else "drive"
            for field in ("raw_angles_deg", "mu"):
                point[field][axis] -= .5 / profiles["config"]["mm_per_degree"][axis]
            for suffix in ("", "_mu"):
                point[f"l_{role}{suffix}"] -= .5
    _, checks = joint_fit(rough, prefix, seed, precision_mm=1., use_noise_mean=True,
                          log=lambda _: None, dataset_path="fixture")
    assert not checks["accepted"]
    assert "path prediction" in checks["failed_checks"]
