"""Plan measurements that retain information after losing an entire path."""
from dataclasses import replace
from datetime import datetime

import numpy as np

from autocal.active_learning import available_sweeps, generate_candidate_sweeps
from autocal.closure_fit import RecoverableFitError, fit_closures, fit_seed
from autocal.anchor_seed import build_anchor_initial_guess
from autocal.compliance import configured_stiffness_provenance, resolve_measured_stiffness, with_known_rope_storage
from autocal.dataset_roles import has_compliance_probes, is_equal_strain
from autocal.equal_strain import InfeasibleForceProfileError, write_sensor_force_profile
from autocal.pose_fit import PosePhysicalModel, fit_sheave_friction_from_pairs
from autocal.joint_travel import JointTravel, joint_ranges
from autocal.pose_planning import predict_sweep_positions
from autocal.range_information import point_informations
from autocal.range_model import fit_point_positions
from autocal.rough_bootstrap import JOINT_PATH_PREFIX, JOINT_SWEEPS, write_bootstrap_state
from autocal.stiffness_acceptance import StiffnessAcceptance
from autocal.sweep_strategy import MIN_PROFILED_PATHS, JointBudgetExhausted
from autocal.swivel_pulley import home_line_lengths, line_geometry, swivel_geometry_from_m669
from autocal.workspace import joint_grid as _joint_grid


MAX_PATH_ERROR_MM = .15


def design_profile(dataset, anchors, profile, count, excluded=(), *, candidate_count=7,
                   delta_min=None, delta_max=None, min_fixed_delta_spacing_mm=0.,
                   regularization=1e-6, use_noise_mean=True, target_precision=False):
    """Rank paths by information, or by worst anchor variance when only precision remains."""
    machine = dataset["machine_type"]
    n, d = anchors.shape
    travel = JointTravel.from_dataset(dataset)
    ranges = joint_ranges(dataset, use_noise_mean=use_noise_mean)
    lengths = ranges["lengths_mm"]
    model = PosePhysicalModel(use_noise_mean=use_noise_mean, winding_anchors=tuple(map(tuple, anchors)))
    stretch = model.stretch_inputs(dataset, require_pose_evidence=False)
    swivel = stretch["swivel"] if stretch is not None else swivel_geometry_from_m669(dataset["config"].get("m669"), n)
    home = home_line_lengths(anchors, swivel=swivel)
    positions, _ = fit_point_positions(anchors, lengths, np.zeros(n), stretch=stretch, swivel=swivel)

    def information(lengths, positions):
        return point_informations(anchors, lengths, positions, machine_type=machine, sigma_mm=1., swivel=swivel)

    observed = information(lengths, positions)
    groups = np.array([observed[ranges["sweep_index"] == i].sum(axis=0)
                       for i in range(len(dataset["sweeps"]))])
    base = groups.sum(axis=0)
    # A finite search scale only regularizes ranking, never acceptance.
    ridge = np.eye(len(base)) * regularization
    deltas, bounds = _joint_grid(dataset, candidate_count)
    if n == 4:
        # Near the top, the two lower lines have little coupled travel
        # left under the profile. Keep 50% of the estimated home span on
        # four-line machines, or more if a rejection tightened the bracket.
        top = n - 1
        low, high = bounds[top]
        limit = travel.collector(-.50 * home[top], top)
        low = max(low, float(limit))
        bounds[top] = low, high
        deltas = sorted({*deltas, low})
    if delta_min is not None or delta_max is not None:
        lo = min(deltas) if delta_min is None else delta_min
        hi = max(deltas) if delta_max is None else delta_max
        if not np.isfinite([lo, hi]).all() or lo >= hi:
            raise ValueError("Invalid joint fixed-target range")
        deltas = sorted({*np.linspace(lo, hi, max(3, candidate_count)), *(x for x in deltas if lo <= x <= hi)})
    candidates = generate_candidate_sweeps(num_anchors=n, dimensions=d, fixed_delta_values_mm=deltas,
                                          machine_type=machine, fixed_delta_bounds_by_anchor=bounds)
    candidates = available_sweeps(dataset, candidates, excluded=excluded, spacing_mm=min_fixed_delta_spacing_mm)
    # After an unsuccessful coupling probe, prefer arcs where the first
    # measurement bin can take up the collector's half-turn reserve in
    # either direction. A shorter arc still competes if none qualify.
    failed_probe = any(probe.get("accepted") is False
                       for rejection in dataset.get("acquisition_rejections", [])
                       for probe in (rejection.get("evidence") or {}).get("coupling_probes", []))
    reserve = None
    if failed_probe and dataset["config"].get("mm_per_degree") is not None:
        line = dataset["config"].get("m666_before_data_collection") or {}
        gearing = np.asarray(line.get("H", 1.)) / np.asarray(line.get("L", 1.))
        reserve = 180. * gearing * np.asarray(dataset["config"]["mm_per_degree"])
    scores = []
    for cfg in candidates:
        if failed_probe:
            # A geometrically reachable endpoint need not be coupled. On the
            # HP3 stress runs the measured spans covered about half the
            # predicted arc. Rank both rewind room and information on its
            # middle half, keeping the same number of observations. The
            # collector still measures the limits and checks each point.
            curve = predict_sweep_positions(anchors, travel.place(cfg), 4 * count, 0.18)[count:-count]
        else:
            curve = predict_sweep_positions(anchors, travel.place(cfg), 2 * count, 0.18)
        if not len(curve):
            continue
        predicted, _ = line_geometry(anchors, curve, swivel=swivel)
        if n == 5:
            # The extra line can lose contact near either end of the arc.
            spare, = set(range(n)) - {*cfg.fixed_anchors, cfg.drive_anchor, cfg.sensor_anchor}
            predicted[[0, 1, -2, -1], spare] = np.nan
        total = base + information(predicted, curve).sum(axis=0) + ridge
        loss = np.linalg.slogdet(total - groups)[1]
        room = True
        if reserve is not None:
            for axis in (cfg.drive_anchor, cfg.sensor_anchor):
                delta = predicted[:, axis] - home[axis]
                if np.ptp(travel.collector(delta, axis)) < count * reserve[axis]:
                    room = False
        # Overall information can keep growing without resolving the least
        # certain anchor coordinate. The trailing n-d columns are home
        # offsets. Marginalize over them, but never rank their variance.
        worst = 0.
        if target_precision:
            worst = np.max(np.diag(np.linalg.inv(total))[:len(total) - (n - d)])
        scores.append(((room, -worst, np.linalg.slogdet(total)[1] + np.min(loss)), cfg))
    # Alternate the nominal target with a higher one on request. Count
    # actual profiles, so a failed move never consumes a contrast level.
    contrast = dataset["config"].get("force_contrast_enabled")
    profiled = sum(bool((s.get("metadata") or {}).get("sensor_force_profile")) for s in dataset["sweeps"])
    scales = (2., 1.) if contrast and profiled % 2 else (1.,)
    for _, cfg in sorted(scores, key=lambda x: x[0], reverse=True):
        for scale in scales:
            try:
                if write_sensor_force_profile(profile, dataset, anchors, [cfg], strand_tension_scale=scale, travel=travel):
                    return cfg
            except InfeasibleForceProfileError:
                continue
    raise ValueError("No feasible independent check path remains")


def fit_joint_model(dataset, seed, *, use_noise_mean=True, compliance_estimator="settled", stiffness_provenance=None):
    """Keep the geometry, material replay and export permissions on the same fit.

    The encoder seed fixes the winding geometry throughout. Only independent
    probe evidence may propose a material change. Recompute the reversal loss
    under that proposal before testing the paths again. A failed corrective
    solve propagates to acquisition, never to parameter application.
    """
    provenance = stiffness_provenance or configured_stiffness_provenance(dataset)
    dataset = with_known_rope_storage(dataset, provenance)
    model = PosePhysicalModel(use_noise_mean=use_noise_mean, winding_anchors=tuple(map(tuple, seed)),
                              compliance_estimator=compliance_estimator, stiffness_provenance=provenance)
    anchors, offsets, checks = fit_closures(dataset, seed, use_noise_mean=use_noise_mean, physical_model=model)
    probes = has_compliance_probes(dataset)
    reversals = any(p.get("approach_angles_deg") is not None
                    for s in dataset["sweeps"] for p in s["data_points"])
    if (probes or reversals) and JointTravel.from_dataset(dataset).curvature is not None:
        raise ValueError("Joint compliance probes and matched pairs require zero spool buildup")
    stiffness = StiffnessAcceptance()
    friction = None
    if probes or reversals:
        swivel = swivel_geometry_from_m669(dataset["config"].get("m669"), len(seed))
        for correction in range(2):
            proposal = StiffnessAcceptance(resolve_measured_stiffness(
                dataset, anchors, offsets, winding_anchors=model.winding_anchors, swivel=swivel,
                estimator=compliance_estimator, stiffness_provenance=model.stiffness_provenance,
            ) if probes else None)
            if correction and not stiffness.needs_refit(proposal):
                break
            stiffness = proposal
            if reversals:
                friction = fit_sheave_friction_from_pairs(
                    dataset, anchors, offsets, winding_anchors=model.winding_anchors,
                    use_noise_mean=use_noise_mean, **stiffness.fit_options,
                )
            loss = friction["sheave_friction_n"] if friction else 0.
            if not correction and not stiffness.estimated and not loss:
                break
            model = replace(model, **stiffness.fit_options, stiffness_estimated=stiffness.estimated,
                            sheave_friction_n=loss)
            anchors, offsets, checks = fit_closures(dataset, anchors, use_noise_mean=use_noise_mean, physical_model=model)
        checks["sheave_friction"] = friction
        checks["probe_estimator"] = compliance_estimator if probes else None
    return dict(anchors=anchors, machine_type=dataset["machine_type"], home_offsets_mm=offsets,
                physical_model=model, measured_stiffness=stiffness.report(), dataset=dataset), checks


def profile_seed(profiles, *, use_noise_mean):
    """Estimate a winding reference when an archive contains only profiled paths."""
    initial = build_anchor_initial_guess(profiles)
    if initial is None:
        raise ValueError("Joint replay needs encoder travel for a geometry seed")
    fit = fit_seed(profiles, initial, use_noise_mean=use_noise_mean)
    if not fit["success"]:
        raise RecoverableFitError("Joint replay seed did not converge")
    return fit["anchors"]


def joint_fit(rough, profiles, seed, *, precision_mm, use_noise_mean, log, dataset_path,
              compliance_estimator="settled", stiffness_provenance=None, stage_artifacts=None):
    """Use one encoder epoch, retaining the winding trace even for rejected moves."""
    if not is_equal_strain(profiles):
        raise ValueError("Joint calibration requires profiled paths")
    if rough is None:
        # Standalone historical recording. Do not count the seed data twice.
        combined = profiles
    else:
        check_joint_epoch(rough, profiles)
        if any((s.get("metadata") or {}).get("sensor_force_profile") for s in rough["sweeps"]):
            raise ValueError("Joint calibration requires separate initial and profiled paths")
        # A paired replay must preserve the initial encoder epoch even if the
        # files predate the joint recording digest.
        if rough.get("spool_trace"):
            from autocal._autocal_common import _merge_spool_traces
            trace = profiles.get("spool_trace")
            if _merge_spool_traces(rough["spool_trace"], trace) != trace:
                raise ValueError("Joint recording lost the initial spool history")
        combined = {**profiles, "sweeps": rough["sweeps"] + profiles["sweeps"]}
    options = dict(use_noise_mean=use_noise_mean, compliance_estimator=compliance_estimator,
                   stiffness_provenance=stiffness_provenance)
    if stage_artifacts is not None:
        from autocal.stage_artifacts import write_stage_artifact
        write_stage_artifact(stage_artifacts / f"joint_{len(profiles['sweeps']):03d}.fit.json", "joint_fit",
                             dict(rough=rough, profiles=profiles, seed=seed, precision_mm=precision_mm, **options))
    plan, checks = fit_joint_model(combined, seed, **options)
    anchors, offsets = plan["anchors"], plan["home_offsets_mm"]
    checks["profiled_paths"] = len(profiles["sweeps"])
    checks["range_intercepts_mm"] = offsets.tolist()
    checks["one_percent_scale_mm"] = float(np.max(np.abs(anchors))) / 100
    checks["scope"] = "conditional_on_encoder_scale_and_winding_model"
    # Precision controls geometry sensitivity. Increasing it cannot waive
    # the independent checks on the measured cable discrepancies.
    criteria = {
        "profiled paths": len(profiles["sweeps"]) >= MIN_PROFILED_PATHS,
        "inlier fraction": checks["inlier_fraction"] >= .9,
        "geometry uncertainty": checks["max_std_mm"] <= precision_mm,
        "uncertainty after omission": checks["max_fold_std_mm"] <= 3 * precision_mm,
        "shift after omission": checks["max_shift_mm"] <= 2 * precision_mm,
        "path prediction": checks["max_path_error_mm"] <= MAX_PATH_ERROR_MM,
        "extension correction": .45 <= checks["effective_extension_scale"] <= 2.2,
    }
    checks["failed_checks"] = [name for name, passed in criteria.items() if not passed]
    checks["accepted"] = not checks["failed_checks"]
    checks["configured_buildup"] = JointTravel.from_dataset(combined).curvature is not None
    log({"timestamp": datetime.now().isoformat(), "dataset": str(dataset_path),
         "event": "joint_fit", "checks": checks, "anchors": anchors.tolist()})
    return plan, checks


def check_joint_epoch(first, subsequent):
    """Prevent reinterpreting earlier ranges with a later spool or machine setup."""
    for key in ("machine_type", "num_anchors", "dimensions"):
        if first[key] != subsequent[key]:
            raise ValueError(f"Joint calibration changed {key} during collection")
    for key in ("mm_per_degree", "m666_before_data_collection", "m669"):
        if first["config"].get(key) != subsequent["config"].get(key):
            raise ValueError(f"Joint calibration changed {key} during collection")


def write_joint_diagnostics(dataset, checks, path, residuals_csv, report):
    """Keep the original path and point order, including the initial measurements."""
    if residuals_csv:
        import csv
        residuals_csv.parent.mkdir(parents=True, exist_ok=True)
        with residuals_csv.open("w", newline="") as stream:
            rows = csv.writer(stream)
            rows.writerow(["sweep_id", "point_index", "residual_mm", "normalized_error"])
            points = ((s["id"], i) for s in dataset["sweeps"] for i in range(len(s["data_points"])))
            for (sweep, i), error, sigma in zip(points, checks["point_errors_mm"], checks["point_errors_sigma"], strict=True):
                rows.writerow([sweep, i, error, sigma])
    if report:
        from matplotlib.figure import Figure
        figure = Figure(figsize=(8, 6), layout="constrained")
        shift, error = figure.subplots(2, sharex=True)
        paths = np.arange(1, checks["sweeps"] + 1)
        shift.bar(paths, checks["path_shifts_mm"])
        shift.set_ylabel("Largest anchor shift (mm)")
        shift.set_title("How much does the fit change when one path is left out?")
        error.bar(paths, checks["path_errors_mm"])
        error.axhline(MAX_PATH_ERROR_MM, color="firebrick", label="Acceptance limit")
        error.legend()
        error.set_ylabel("Median cable error (mm)")
        error.set_xlabel("Omitted path in collection order")
        error.set_xticks(paths)
        figure.savefig(path.with_name(path.stem + "_report.png"))


def collect_joint_paths(rough, seed, path, *, collect, count, max_steps, precision_mm, use_noise_mean,
                        stop_file, log, announce, probe_decision=None, force_contrast=False,
                        compliance_estimator="settled", stiffness_provenance=None, stage_artifacts=None,
                        planning_options=None):
    """Keep the original constant-force recording paired with a separate profiled file."""
    from autocal._autocal_common import _merge_sweep_datasets, _write_json

    profiles = {**rough, "sweeps": []}
    if force_contrast:
        profiles["config"] = dict(rough["config"], force_contrast_enabled=True)
    excluded = []
    options = dict(planning_options or {})
    for index in range(1, max_steps + 1):
        if stop_file.exists():
            raise ValueError("Joint calibration interrupted before validation")
        combined = {**profiles, "sweeps": rough["sweeps"] + profiles["sweeps"]}
        profile = path.with_suffix(f".joint_force_{index}.json")
        if stage_artifacts is not None:
            from autocal.stage_artifacts import write_stage_artifact
            write_stage_artifact(stage_artifacts / f"joint_{index:03d}.plan.json", "joint_plan",
                                 dict(dataset=combined, anchors=seed, count=count, excluded=excluded,
                                      planning_options=options))
        cfg = design_profile(combined, seed, profile, count, excluded, **options)
        write_bootstrap_state(path, "collecting_joint", sweep=index)
        announce(f"; joint calibration path {index}: {cfg}")
        probe = probe_decision(combined, len(profiles["sweeps"]) + 1) if probe_decision else False
        data = collect(cfg, f"joint_{index}", previous=combined, profile=profile, allow_rejection=True,
                       probe_anchors=seed if probe else None)
        check_joint_epoch(rough, data)
        profiles = _merge_sweep_datasets(profiles, data)
        # A detached file must never look like an ordinary profiled recording.
        for i, sweep in enumerate(profiles["sweeps"], 1):
            sweep["id"] = f"{JOINT_PATH_PREFIX}{i:03d}"
        _write_json(path, profiles)
        excluded.append(cfg)
        if not data["sweeps"] or len(profiles["sweeps"]) < MIN_PROFILED_PATHS:
            continue
        try:
            plan, checks = joint_fit(rough, profiles, seed, precision_mm=precision_mm,
                                     use_noise_mean=use_noise_mean, log=log, dataset_path=path,
                                     compliance_estimator=compliance_estimator, stiffness_provenance=stiffness_provenance,
                                     stage_artifacts=stage_artifacts)
        except RecoverableFitError as error:
            options.pop("target_precision", None)
            log({"timestamp": datetime.now().isoformat(), "dataset": str(path),
                 "event": "joint_fit_deferred", "attempt": index,
                 "profiled_paths": len(profiles["sweeps"]), "reason": str(error)})
            announce(f"; Joint fit unavailable after path {index}: {error}")
            continue
        announce(f"; joint fit from {checks['points']} poses: maximum path deletion shift "
                 f"{checks['max_shift_mm']:.2f} mm, predicted path error {checks['max_path_error_mm']:.3f} mm")
        if stop_file.exists():
            raise ValueError("Joint calibration interrupted before validation")
        if checks["accepted"]:
            write_bootstrap_state(path, "complete", checked_rough_path=path.with_suffix(".rough_bootstrap.json"),
                                  strategy=JOINT_SWEEPS,
                                  joint_options=dict(use_noise_mean=use_noise_mean, precision_mm=precision_mm,
                                                     compliance_estimator=compliance_estimator,
                                                     stiffness_provenance=stiffness_provenance))
            return plan, checks
        options["target_precision"] = checks["failed_checks"] == ["geometry uncertainty"]
        announce("; Additional measurements needed for " + ", ".join(checks["failed_checks"]))
    raise JointBudgetExhausted("Measurement budget exhausted without a validated joint fit")
