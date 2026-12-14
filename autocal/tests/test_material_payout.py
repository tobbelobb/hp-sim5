"""One material-payout boundary below sweep, probe and VarPro (S5/S6, A14)."""

import numpy as np
import pytest

import autocal.compliance as compliance
import autocal.rough_bootstrap as bootstrap
from autocal.compliance import ProbeMaterial, _probe_material_lengths, _probe_rows
from autocal.flex import FlexModel, SpoolStack, replay_spool_material
from autocal.pose_fit import PosePhysicalModel, ProbeSpoolReplay, dataset_spool_corrections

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


def _coordinates(dataset, model, probe=(0, 0)):
    row = next(row for row in _probe_rows(dataset) if tuple(row[:2]) == probe)
    return ProbeMaterial(dataset).coordinates(model, row)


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

    coords = _coordinates(dataset, model)
    assert coords.traced
    material = coords.material_mm
    # The first payout leaves encoder zero on the known S6 base.
    assert material[1, SENSOR] - material[0, SENSOR] == pytest.approx(100.0 / 1.1)
    # Paying out past the 40 mm wound at 40 N continues into the base the first payout left.
    rho_40 = model.spool_rho(np.array([40.0]), axis=SENSOR)[0]
    assert material[3, SENSOR] - material[2, SENSOR] == pytest.approx(40.0 * rho_40 + 20.0 / 1.1)


def test_rough_planning_and_compliance_use_the_fit_winding_basis(monkeypatch):
    dataset, rows = _traced_dataset()
    trace = dataset["spool_trace"][0]
    held = 3
    rows[:, held] = [0., 0., -40., 20.]
    trace["angles_deg"][held] = rows[:, held].tolist()
    trace["forces_n"][0] = trace["forces_n"][1] = [20.] * len(rows)
    m666 = dataset["config"]["m666_before_data_collection"]
    dataset["config"]["m666_before_data_collection"] = {**m666, "W": 0.1, "Y": [0.] * 4}
    for level, row in zip(dataset["sweeps"][0]["metadata"]["compliance_probes"][0]["levels"], rows):
        level["mu_deg"] = row.tolist()

    physical_model = PosePhysicalModel(winding_anchors=tuple(map(tuple, ANCHORS)))
    fit_anchors = ANCHORS.copy()
    fit_anchors[3, 0] += 1500.
    expected = physical_model.stretch_inputs(dataset)["spool_correction_mm"]
    # Wind-in on a held axis makes the force hypothesis observable in the correction.
    command_only = PosePhysicalModel().stretch_inputs(dataset)["spool_correction_mm"]
    assert not np.allclose(expected[:, held], command_only[:, held])

    def rank(*args, **kwargs):
        np.testing.assert_array_equal(kwargs["observed_stretch"]["spool_correction_mm"], expected)
        return [(0., "next sweep")]

    monkeypatch.setattr(bootstrap, "rank_candidates_pose_information", rank)
    assert bootstrap.next_rough_sweep(dataset, {
        "anchors": fit_anchors, "physical_model": physical_model,
    }) == "next sweep"

    observed = []

    def sample_probe(data, anchors, offsets, flex, material, **kwargs):
        row = next(_probe_rows(data))
        observed.append(material.coordinates(flex, row).material_mm - rows)

    monkeypatch.setattr(compliance, "_estimate_compliance_scale_at", sample_probe)
    compliance.estimate_compliance_scale(
        dataset, fit_anchors, np.full(4, 10.),
        winding_anchors=physical_model.winding_anchors,
    )

    def sample_joint(data, anchors, offsets, *, probe_material, **kwargs):
        sample_probe(data, anchors, offsets, _prewound_model(), probe_material)

    monkeypatch.setattr(compliance, "_rope_and_structural_compliance_at", sample_joint)
    compliance.estimate_rope_and_structural_compliance(
        dataset, fit_anchors, np.full(4, 10.),
        winding_anchors=physical_model.winding_anchors,
    )
    assert len(observed) == 2
    for correction in observed:
        np.testing.assert_array_equal(correction, expected)


def test_untraced_probe_keeps_the_bounded_local_fallback():
    dataset, rows = _traced_dataset()
    model = _prewound_model()
    for level in dataset["sweeps"][0]["metadata"]["compliance_probes"][0]["levels"]:
        del level["spool_trace_reads"]
    coords = _coordinates(dataset, model)
    assert not coords.traced
    material, unknown = coords.material_mm[:, SENSOR], coords.unknown_payout_mm[:, SENSOR]
    assert material[1] - material[0] == pytest.approx(100.0)
    assert unknown[-1] == pytest.approx(100.0 + 20.0)
    # The levels-only helper kept for historical runners agrees on the sensor.
    legacy, _ = _probe_material_lengths(rows[:, SENSOR], [20.0, 20.0, 40.0, 20.0], SENSOR, model)
    np.testing.assert_allclose(material, legacy, rtol=0, atol=1e-12)


def _strip_trace_places(dataset):
    for level in dataset["sweeps"][0]["metadata"]["compliance_probes"][0]["levels"]:
        level.pop("spool_trace_reads", None)
    return dataset


def test_untraced_held_axis_keeps_its_winding_history_across_level_pairs():
    """A held line winds in 11 mm at rho 10/11 and pays the same 11 mm back out (review P1).

    One replay of the whole cycle pays out the coil it just wound: -10 mm, then +10 mm, net zero,
    whichever level pair an estimator selects. Per-step replays from an unknown start paid the
    second step out 1:1 (+11 mm) into a fictitious net of +1 mm.
    """
    dataset, rows = _strip_trace_places(_traced_dataset()[0]), None
    held = 0
    levels = dataset["sweeps"][0]["metadata"]["compliance_probes"][0]["levels"]
    for level, length in zip(levels, (0.0, -11.0, 0.0, 0.0)):
        level["mu_deg"][held] = length
        level["force_n"] = 100.0  # rho(100 N) = 1 / (1 + 100 / 1000) = 10 / 11
    coords = _coordinates(dataset, _prewound_model())
    assert not coords.traced
    material = coords.material_mm[:, held]
    assert material[1] - material[0] == pytest.approx(-10.0)
    assert material[2] - material[1] == pytest.approx(10.0)
    assert material[2] - material[0] == pytest.approx(0.0, abs=1e-12)
    # The payout consumed only the coil the probe wound: no storage of unknown tension was reached.
    assert coords.unknown_payout_mm[:, held] == pytest.approx([0.0] * 4)


def _transient_dataset():
    """The sensor's settle trace pays 30 mm out at 20 N into the prewound base, then winds it back at 40 N.

    The encoder ends where it started, but the base (1/1.1) and the 40 N coil differ in density, so
    the rest material does not. Every sample records its read, and data points sit at those reads.
    """
    sensor_lengths = [0.0, 30.0, 0.0, 0.0]
    sensor_forces = [20.0, 20.0, 40.0, 40.0]
    rows = np.zeros((4, 4))
    rows[:, SENSOR] = sensor_lengths
    forces = [[None] * 4 for _ in range(4)]
    for axis_forces, force in zip(forces, sensor_forces):
        axis_forces[SENSOR] = force
    trace = {
        "session_id": "s1", "mm_per_degree": [1.0] * 4, "encoder_rezeroed": False, "read_count": 4,
        "read": [0, 1, 2, 3], "time_ms": [0.0, 100.0, 200.0, 300.0],
        "angles_deg": rows.T.tolist(), "forces_n": [list(axis) for axis in zip(*forces)],
    }
    settle = {"t_ms": [100.0, 200.0, 300.0], "angles_deg": rows[1:].tolist(), "reads": [2, 3, 4]}
    levels = [
        {"force_n": 20.0, "mu_deg": rows[0].tolist(), "spool_trace_session": "s1", "spool_trace_reads": 1},
        {"force_n": 40.0, "mu_deg": rows[3].tolist(), "spool_trace_session": "s1", "spool_trace_reads": 4,
         "trace": settle},
    ]
    points = [{"l_drive": 0.0, "l_sensor": float(rows[k, SENSOR]), "sensor_force_n": 20.0,
               "spool_trace_session": "s1", "spool_trace_reads": k + 1} for k in range(4)]
    dataset, _ = _traced_dataset()
    sweep = dataset["sweeps"][0]
    sweep["data_points"] = points
    sweep["metadata"]["compliance_probes"][0]["levels"] = levels
    dataset["spool_trace"] = [trace]
    return dataset


def test_transient_samples_take_material_from_the_shared_replay_across_winding_densities():
    dataset = _transient_dataset()
    model = _prewound_model()
    coords = _coordinates(dataset, model)
    assert coords.traced
    start, samples, end = coords.transients[1]
    rho_40 = model.spool_rho(np.array([40.0]), axis=SENSOR)[0]
    payout, rewind = 30.0 / 1.1, 30.0 * rho_40
    np.testing.assert_allclose(samples[:, SENSOR] - start[SENSOR], [payout, payout - rewind, payout - rewind],
                               rtol=0, atol=1e-12)
    assert end[SENSOR] - start[SENSOR] == pytest.approx(payout - rewind)
    assert abs(payout - rewind) > 1.0  # zero net encoder motion, but not zero material
    # The samples are the sweep fit's coordinates at the same reads.
    sweep = dataset_spool_corrections(dataset, model)
    lengths = np.array([[0.0, 0.0, point["l_sensor"], 0.0]
                        for point in dataset["sweeps"][0]["data_points"]])
    np.testing.assert_allclose(samples, (lengths + sweep)[1:], rtol=0, atol=1e-12)
    # Without sample reads the probe-local replay still follows the reversal (at the interval
    # mean force and an unknown start) rather than scaling the encoder by one density.
    del dataset["sweeps"][0]["metadata"]["compliance_probes"][0]["levels"][1]["trace"]["reads"]
    local = _coordinates(dataset, model)
    start, samples, end = local.transients[1]
    rho_30 = model.spool_rho(np.array([30.0]), axis=SENSOR)[0]
    assert samples[-1, SENSOR] - start[SENSOR] == pytest.approx(30.0 - 30.0 * rho_30)


def _stored_probe_dataset(ea_cfg, ea_true):
    """Synthetic probes whose levels wind and pay out through traced drum storage at `ea_true`.

    The poses equal the no-storage generator's: approaches to each probe run at 0 N (rho 1), and
    the encoder readings are inverted from the true replay so that material equals the generator's
    rest length at every level.
    """
    from autocal.tests.test_compliance import HP3_ANCHORS, _synthetic_probe_dataset

    dataset = _synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=ea_cfg, ea_true=ea_true)
    dataset["config"]["m666_before_data_collection"]["V"] = 1
    dataset["config"]["m669"] = {k: row.tolist() for k, row in zip("ABCD", HP3_ANCHORS)}
    mm = np.asarray(dataset["config"]["mm_per_degree"], float)
    rows, forces, places = [[0.0] * 4], [[0.0] * 4], []
    for sweep in dataset["sweeps"]:
        for probe in sweep["metadata"]["compliance_probes"]:
            rows.append(list(probe["levels"][0]["mu_deg"]))
            forces.append([0.0] * 4)
            for level in probe["levels"]:
                rows.append(list(level["mu_deg"]))
                forces.append([level["force_n"] if a == probe["sensor_anchor"] else 2.0 for a in range(4)])
                level.update(spool_trace_session="s1", spool_trace_reads=len(rows))
                places.append((level, len(rows) - 1))
    trace = {"session_id": "s1", "mm_per_degree": mm.tolist(), "encoder_rezeroed": False,
             "read_count": len(rows), "read": list(range(len(rows))),
             "time_ms": [1000.0 * k for k in range(len(rows))],
             "angles_deg": [list(a) for a in zip(*rows)], "forces_n": [list(a) for a in zip(*forces)]}
    dataset["spool_trace"] = [trace]
    true = FlexModel.from_m666({**dataset["config"]["m666_before_data_collection"], "S": ea_true}, num_axes=4)
    target = np.array([np.asarray(level["mu_deg"]) * mm for level, _ in places])
    for _ in range(100):
        replays = ProbeSpoolReplay(dataset).replays(true)
        error = target - np.concatenate([replays[key].material_mm for key in sorted(replays)])
        for (level, column), e in zip(places, error):
            level["mu_deg"] = (np.asarray(level["mu_deg"]) + e / mm).tolist()
            for axis in range(4):
                trace["angles_deg"][axis][column] = level["mu_deg"][axis]
        if np.abs(error).max() < 1e-11:
            return dataset
    raise AssertionError("storage encoding did not converge")


@pytest.mark.parametrize("estimator", ["settled", "transient"])
@pytest.mark.parametrize("ea_cfg", [600.0, 150.0])
def test_settled_estimate_replays_material_at_the_candidate_ea(ea_cfg, estimator):
    """With EA 300 N and storage in every probe, the configured EA mis-states rho by percents (review P2).

    The estimate is the fixed point of replaying material at the estimated EA, so it recovers the
    no-storage reference; the frozen configured-EA replay is visibly biased. (`continued` steps start
    at level 1, whose encoder pose the storage encoding moves, and that estimator is biased on this
    creep-free generator anyway, so its fixed point sits at its own estimate.)
    """
    from autocal.compliance import _estimate_compliance_scale_at, estimate_compliance_scale
    from autocal.tests.test_compliance import HP3_ANCHORS, _synthetic_probe_dataset

    ea_true = 300.0
    reference = estimate_compliance_scale(_synthetic_probe_dataset(HP3_ANCHORS, ea_cfg=ea_cfg, ea_true=ea_true),
                                          HP3_ANCHORS)["stiffness_n"]
    assert reference == pytest.approx(ea_true, rel=1e-9)
    dataset = _stored_probe_dataset(ea_cfg, ea_true)
    result = estimate_compliance_scale(dataset, HP3_ANCHORS, estimator=estimator)
    assert result["material_ea_converged"]
    assert result["num_traced_probes"] == 3
    assert result["stiffness_n"] == pytest.approx(ea_true, rel=1e-8)
    assert result["material_ea_n"] == pytest.approx(result["stiffness_n"], rel=1e-8)
    configured = FlexModel.from_m666(dataset["config"]["m666_before_data_collection"], num_axes=4)
    frozen = _estimate_compliance_scale_at(dataset, HP3_ANCHORS, None, configured, ProbeMaterial(dataset),
                                           estimator=estimator)
    assert abs(frozen["stiffness_n"] / ea_true - 1) > 5e-3


def _fail_material_ea(monkeypatch, name, failure):
    """Make the material-EA fixed point of `compliance.<name>` exhaust its iterations or fail."""
    from autocal import compliance

    if failure == "exhausted":
        monkeypatch.setattr(compliance, "_MATERIAL_EA_MAX_ITERATIONS", 1)
    elif failure == "candidate_failed":
        real = getattr(compliance, name)

        def configured_only(dataset, anchors, offsets, material_model, *args, **kwargs):
            configured = dataset["config"]["m666_before_data_collection"]["S"]
            if material_model.rope_stiffness_n() != pytest.approx(configured, rel=1e-12):
                return None  # every candidate EA evaluation fails
            return real(dataset, anchors, offsets, material_model, *args, **kwargs)

        monkeypatch.setattr(compliance, name, configured_only)


@pytest.mark.parametrize("failure", ["converged", "exhausted", "candidate_failed"])
def test_unconverged_probe_estimate_neither_sets_stiffness_nor_stops_probing(monkeypatch, failure):
    """Review P1: material-EA convergence is part of the probe estimate's acceptance contract."""
    from autocal import compliance
    from autocal.tests.test_compliance import HP3_ANCHORS

    dataset = _stored_probe_dataset(600.0, 300.0)
    _fail_material_ea(monkeypatch, "_estimate_compliance_scale_at", failure)
    converged = failure == "converged"
    estimate = compliance.estimate_compliance_scale(dataset, HP3_ANCHORS)
    assert estimate["material_ea_converged"] is converged
    assert compliance.material_ea_converged(estimate) is converged
    decision = compliance.assess_compliance_probe_sufficiency(dataset, HP3_ANCHORS)
    assert (compliance.MATERIAL_EA_NOT_CONVERGED in decision["reason"]) is not converged
    assert converged or not decision["sufficient"]
    resolved = compliance.resolve_measured_stiffness(dataset, HP3_ANCHORS)
    k_mult, _, _, estimated = compliance.physical_model_params_from_resolved_stiffness(resolved)
    assert not resolved["export_m666_s"] and not resolved["export_m666_1_c"]
    if converged:  # the effective span probe sets the anchor fit's stiffness
        assert estimated and k_mult == pytest.approx(estimate["spring_k_multiplier"])
        assert "unconverged_probe" not in resolved
    else:  # kept for debugging only
        assert not estimated and k_mult == 1.0
        assert resolved["unconverged_probe"]["material_ea_converged"] is False


@pytest.mark.parametrize("failure", ["converged", "exhausted", "candidate_failed"])
def test_unconverged_joint_fit_is_not_exported(monkeypatch, failure):
    """Review P1: a joint L1/L3 fit whose transients' material EA did not converge never reaches firmware."""
    from autocal import compliance
    from autocal.tests.test_compliance import HP3_ANCHORS

    dataset = _stored_probe_dataset(600.0, 300.0)
    calls = []

    def accepted_fit(*args, transient_model=None, **kwargs):
        calls.append(transient_model)
        if failure == "candidate_failed" and transient_model is not None:
            return None  # the fit at the configured EA succeeds; every candidate EA evaluation fails
        drift = 0.0 if failure == "converged" else float(len(calls))  # never agrees with its material EA
        return {"rope_stiffness_n": 300.0 + drift, "k_rope_hat": 2.0, "k_rope_std": 0.01,
                "structural_compliance_mm_per_n": 0.0, "num_steps": 9, "export_acceptable": True,
                "identifiable": True, "rejection_reason": None}

    monkeypatch.setattr(compliance, "_rope_and_structural_compliance_at", accepted_fit)
    joint = compliance.estimate_rope_and_structural_compliance(dataset, HP3_ANCHORS, estimator="transient")
    converged = failure == "converged"
    assert joint["material_ea_converged"] is converged
    assert joint["export_acceptable"] is converged
    if not converged:
        assert joint["rejection_reason"] == compliance.MATERIAL_EA_NOT_CONVERGED
        assert joint["fit_rejection_reason"] is None
        assert joint["rope_stiffness_n"] > 300.0  # the fit itself is kept for debugging
    resolved = compliance.resolve_measured_stiffness(dataset, HP3_ANCHORS, estimator="transient")
    assert resolved["export_m666_s"] is converged
    if not converged:
        assert resolved["export_blocked_reason"] == compliance.MATERIAL_EA_NOT_CONVERGED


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


def test_known_intrinsic_ea_changes_the_fit_model_without_rewriting_observations():
    dataset = _stored_probe_dataset(300.0, 300.0)
    recorded = dataset["config"]["m666_before_data_collection"]
    recorded.update(V=0, Q=0.0)
    assert compliance.with_known_rope_storage(dataset, "legacy_effective") is dataset
    model_input = compliance.with_known_rope_storage(dataset, "intrinsic_known")
    assert model_input["config"]["m666_before_data_collection"]["V"] == 1
    assert recorded["V"] == 0
    assert model_input["spool_trace"] is dataset["spool_trace"]


def test_joint_intrinsic_ea_replays_storage_with_legacy_firmware_v0():
    from autocal.tests.test_compliance import HP3_ANCHORS

    dataset = _stored_probe_dataset(600.0, 300.0)
    m666 = dataset["config"]["m666_before_data_collection"]
    m666["Q"] = 0.0
    expected = compliance.estimate_rope_and_structural_compliance(dataset, HP3_ANCHORS)
    m666["V"] = 0
    joint = compliance.estimate_rope_and_structural_compliance(dataset, HP3_ANCHORS)
    assert joint["num_traced_steps"] == expected["num_traced_steps"] > 0
    assert joint["rope_stiffness_n"] == pytest.approx(expected["rope_stiffness_n"], abs=1e-10)
    assert joint["structural_compliance_mm_per_n"] == pytest.approx(expected["structural_compliance_mm_per_n"])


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
