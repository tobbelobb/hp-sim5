"""Plan sparse measurements that retain information after losing an entire path."""
from datetime import datetime

import numpy as np

from autocal.active_learning import dataset_sweep_configs, generate_candidate_sweeps
from autocal.closure_fit import RecoverableFitError, fit_closures
from autocal.dataset_roles import is_equal_strain
from autocal.equal_strain import InfeasibleForceProfileError, write_sensor_force_profile
from autocal.pose_fit import PosePhysicalModel
from autocal.pose_observations import dataset_line_lengths
from autocal.pose_planning import predict_sweep_positions
from autocal.range_information import point_informations
from autocal.range_model import fit_point_positions
from autocal.rough_bootstrap import JOINT_PATH_PREFIX, JOINT_SWEEPS, write_bootstrap_state
from autocal.workspace import exploration_grid


MIN_PROFILED_PATHS = 3


def _joint_grid(dataset):
    """Bisect an unsuccessful extension of the shared upper-line range.

    All the joint paths hold the upper line. Shortening it too far can
    leave too little coupled travel across several choices of lower line.
    Keep probing between the last success and the closest failed excursion.
    A rejection inside the measured range says nothing about either edge.
    """
    deltas, bounds = exploration_grid(dataset, 7)
    top = int(dataset["num_anchors"]) - 1

    def upper_lengths(rows):
        return [float(length) for row in rows
                for axis, length in zip(row["fixed_anchors"], row["fixed_lengths"]) if axis == top]

    observed = [0., *upper_lengths(s for s in dataset["sweeps"] if s.get("data_points"))]
    shortest, longest = min(observed), max(observed)
    rejected = upper_lengths(dataset.get("acquisition_rejections", []))
    low, high = bounds[top]
    for value in rejected:
        if value < shortest:
            low = max(low, (shortest + value) / 2)
        if value > longest:
            high = min(high, (longest + value) / 2)
    if (low, high) != bounds[top]:
        bounds[top] = low, high
        deltas = sorted({*deltas, low, high})
    return deltas, bounds


def design_profile(dataset, anchors, profile, count, excluded=()):
    """Maximize geometric information in the least constrained leave-one-path-out fit."""
    machine = dataset["machine_type"]
    n, d = anchors.shape
    ranges = dataset_line_lengths(dataset)
    lengths = ranges["lengths_mm"]
    positions, _ = fit_point_positions(anchors, lengths, np.zeros(n))

    def information(lengths, positions):
        return point_informations(anchors, lengths, positions, machine_type=machine, sigma_mm=1.)

    observed = information(lengths, positions)
    groups = np.array([observed[ranges["sweep_index"] == i].sum(axis=0)
                       for i in range(len(dataset["sweeps"]))])
    base = groups.sum(axis=0)
    # A finite search scale only regularizes ranking, never acceptance.
    ridge = np.eye(len(base)) * 1e-6
    deltas, bounds = _joint_grid(dataset)
    candidates = generate_candidate_sweeps(num_anchors=n, dimensions=d, fixed_delta_values_mm=deltas,
                                          machine_type=machine, fixed_delta_bounds_by_anchor=bounds)
    seen = {cfg.normalized_key(tol_mm=10.) for cfg in [*dataset_sweep_configs(dataset), *excluded]}
    scores = []
    for cfg in candidates:
        if cfg.normalized_key(tol_mm=10.) in seen:
            continue
        curve = predict_sweep_positions(anchors, cfg, 2 * count, 0.18)
        if not len(curve):
            continue
        predicted = np.linalg.norm(curve[:, None] - anchors, axis=2)
        if n == 5:
            # The extra line can lose contact near either end of the arc.
            spare, = set(range(n)) - {*cfg.fixed_anchors, cfg.drive_anchor, cfg.sensor_anchor}
            predicted[[0, 1, -2, -1], spare] = np.nan
        total = base + information(predicted, curve).sum(axis=0) + ridge
        loss = np.linalg.slogdet(total - groups)[1]
        scores.append((np.linalg.slogdet(total)[1] + np.min(loss), cfg))
    for _, cfg in sorted(scores, key=lambda x: -x[0]):
        try:
            if write_sensor_force_profile(profile, dataset, anchors, [cfg]):
                return cfg
        except InfeasibleForceProfileError:
            continue
    raise ValueError("No feasible independent check path remains")


def joint_fit(rough, profiles, seed, *, precision_mm, use_noise_mean, log, dataset_path):
    """Use one encoder epoch, retaining the winding trace even for rejected moves."""
    if not is_equal_strain(profiles) or any(
        (s.get("metadata") or {}).get("sensor_force_profile") for s in rough["sweeps"]
    ):
        raise ValueError("Joint calibration requires separate initial and profiled paths")
    # The collector already stores both directions in canonical axis order.
    # The profiled recording includes the entire trace from the common origin.
    combined = {**profiles, "sweeps": rough["sweeps"] + profiles["sweeps"]}
    anchors, offsets, checks = fit_closures(combined, seed, use_noise_mean=use_noise_mean)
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
        "path prediction": checks["max_path_error_mm"] <= .15,
        "extension correction": .45 <= checks["effective_extension_scale"] <= 2.2,
    }
    checks["failed_checks"] = [name for name, passed in criteria.items() if not passed]
    checks["accepted"] = not checks["failed_checks"]
    log({"timestamp": datetime.now().isoformat(), "dataset": str(dataset_path),
         "event": "joint_fit", "checks": checks, "anchors": anchors.tolist()})
    model = PosePhysicalModel(use_noise_mean=use_noise_mean, winding_anchors=tuple(map(tuple, seed)))
    return dict(anchors=anchors, machine_type=combined["machine_type"], home_offsets_mm=offsets,
                physical_model=model, dataset=combined), checks


def collect_joint_paths(rough, seed, path, *, collect, count, max_steps, precision_mm, use_noise_mean,
                        stop_file, log, announce):
    """Keep the original constant-force recording paired with a separate profiled file."""
    from autocal._autocal_common import _merge_sweep_datasets, _write_json

    profiles = {**rough, "sweeps": []}
    excluded = []
    for index in range(1, max_steps + 1):
        if stop_file.exists():
            raise ValueError("Joint calibration interrupted before validation")
        combined = {**profiles, "sweeps": rough["sweeps"] + profiles["sweeps"]}
        profile = path.with_suffix(f".joint_force_{index}.json")
        cfg = design_profile(combined, seed, profile, count, excluded)
        write_bootstrap_state(path, "collecting_joint", sweep=index)
        announce(f"; joint calibration path {index}: {cfg}")
        data = collect(cfg, f"joint_{index}", previous=combined, profile=profile, allow_rejection=True)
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
                                     use_noise_mean=use_noise_mean, log=log, dataset_path=path)
        except RecoverableFitError as error:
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
                                  strategy=JOINT_SWEEPS)
            return plan, checks
        announce("; Additional measurements needed for " + ", ".join(checks["failed_checks"]))
    raise ValueError("Measurement budget exhausted without a validated joint fit")
