"""Check initial geometry before planning further sweeps and measurement forces.

This is a local observability check, not an accuracy certificate: the conservative
0.5 mm line-error floor and independent starts detect weak fits without claiming
to bound arbitrary systematic friction or stretch errors.
"""
from __future__ import annotations

import numpy as np
import json
import hashlib
from pathlib import Path
from autocal.json_schema import validate_payload, write_json_file
from autocal.observations import hardware_observations, load_observations

from autocal.active_learning import available_sweeps, generate_candidate_sweeps
from autocal.anchor_seed import build_anchor_initial_guess
from autocal.pose_fit import (
    HOME_OFFSET_PRIOR_SIGMA_MM, consistency_residuals, dataset_line_lengths,
    fit_pose_least_squares,
    dataset_stretch, has_extra_sensor_data,
)
from autocal.joint_travel import JointTravel, joint_ranges
from autocal.pose_planning import rank_candidates_pose_information
from autocal.theoretical_ellipse import anchor_opt_vec_to_matrix, anchors_matrix_to_opt_vec

MAX_EXTRA_ROUGH_SWEEPS = 9
MAX_ROUGH_ANCHOR_STD_MM = 25.0
ROUGH_LINE_SIGMA_MM = 0.5
JOINT_SWEEPS = "joint-sweeps-v1"
JOINT_PATH_PREFIX = "joint_profile_"


def recorded_joint_strategy(path):
    """Call after validating the bootstrap marker for this dataset."""
    marker = Path(path).with_suffix(".bootstrap_state.json")
    return marker.is_file() and json.loads(marker.read_text()).get("strategy") == JOINT_SWEEPS


def supports_joint_replay(path, *, research_replay=False, allow_buildup=False):
    """Select an estimator from recorded inputs, never from a fit outcome."""
    from autocal.dataset_roles import is_equal_strain, mesh_metadata
    from autocal.sweep_strategy import MIN_PROFILED_PATHS

    profiles = load_observations(path)
    config = profiles.get("config") or {}
    line = config.get("m666_before_data_collection") or {}
    try:
        stiffness = float(line.get("S", 0))
        mid = float((config.get("force_tuning") or {}).get("force_mid_n", 0))
        buildup = float(line.get("Q", 0))
    except (ValueError, TypeError):
        return False
    if not (0 < stiffness < np.inf and 0 < mid < np.inf
            and (buildup == 0 or (allow_buildup and 0 < buildup < np.inf))
            and len(profiles["sweeps"]) >= MIN_PROFILED_PATHS and is_equal_strain(profiles)):
        return False
    rough, _ = recorded_validation_paths(path, research_replay=research_replay)
    return all(mesh_metadata(sweep) is None and all(
        p.get("sensor_force_n") is not None and p.get("raw_angles_deg") is not None
        for p in sweep["data_points"])
        for data in (rough, profiles) if data is not None for sweep in data["sweeps"])


def _prefix_hash(sweeps):
    return hashlib.sha256(json.dumps(sweeps, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def recorded_joint_options(path):
    """Return the validated fit settings. Early joint recordings used the defaults."""
    state = json.loads(Path(path).with_suffix(".bootstrap_state.json").read_text())
    return state.get("joint_options", {})


def _joint_digest(dataset, state):
    if "joint_options" not in state:
        return _prefix_hash(dataset)
    return _prefix_hash([dataset, state["rough_observations_sha256"], state["joint_options"]])


def write_bootstrap_state(dataset_path, stage, *, checked_rough_path=None, **details):
    path = Path(dataset_path).with_suffix(".bootstrap_state.json")
    if stage == "complete":
        dataset = load_observations(dataset_path)
        from autocal.equal_strain import is_equal_strain
        if not is_equal_strain(dataset):
            raise ValueError("A complete bootstrap requires equal-strain measurements")
        if checked_rough_path is not None:
            details["rough_observations_sha256"] = _prefix_hash(load_observations(checked_rough_path))
        if details.get("strategy") == JOINT_SWEEPS:
            details["joint_observations_sha256"] = _joint_digest(dataset, details)
        details.update(bootstrap_sweeps=len(dataset["sweeps"]),
                       prefix_observations_sha256=_prefix_hash(dataset["sweeps"]))
    write_json_file(path, {"stage": stage, **details})


def _read_bound_rough(path, state, *, research_replay):
    digest = state.get("rough_observations_sha256")
    legacy_digest = state.get("rough_sha256")
    if "rough_observations_sha256" not in state and "rough_sha256" not in state:
        return None
    rough_path = path.with_suffix(".rough_bootstrap.json")
    raw = rough_path.read_bytes()
    if "rough_sha256" in state and not research_replay and hashlib.sha256(raw).hexdigest() != legacy_digest:
        raise ValueError(f"Recorded rough bootstrap no longer matches its state: {rough_path}")
    observations = hardware_observations(json.loads(raw))
    validate_payload(observations, schema="sweep_dataset", source=str(rough_path))
    if "rough_observations_sha256" in state and _prefix_hash(observations) != digest:
        raise ValueError(f"Recorded rough bootstrap no longer matches its state: {rough_path}")
    return observations


def recorded_validation_paths(dataset_path, *, research_replay=False):
    """Load only rough paths explicitly paired with this recording's checked prefix."""
    path = Path(dataset_path)
    marker = path.with_suffix(".bootstrap_state.json")
    if not marker.exists():
        return None, 3
    state = json.loads(marker.read_text())
    observations = _read_bound_rough(path, state, research_replay=research_replay)
    return (observations, state["bootstrap_sweeps"]) if observations is not None else (None, 3)


def bootstrap_state_error(dataset_path, *, research_replay=False, migrate_legacy=False):
    """Validate the completed bootstrap before resuming collection or applying a fit."""
    path = Path(dataset_path)
    state_path = path.with_suffix(".bootstrap_state.json")
    if state_path.exists():
        try:
            state = json.loads(state_path.read_text())
        except (OSError, ValueError):
            return f"Unreadable bootstrap state: {state_path}"
        if not isinstance(state, dict) or state.get("stage") != "complete":
            return f"Incomplete bootstrap ({state_path}); use a fresh dataset path after reestablishing the encoder origin. Partial and rough data are retained."
        if not path.exists():
            return f"Completed bootstrap dataset is missing: {path}"
        try:
            raw = json.loads(path.read_text())
            dataset = hardware_observations(raw)
            validate_payload(dataset, schema="sweep_dataset", source=str(path))
            from autocal.equal_strain import is_equal_strain
            count = state.get("bootstrap_sweeps")
            if (not isinstance(count, int) or count <= 0 or count > len(dataset["sweeps"])
                    or not (is_equal_strain(dataset) or (has_extra_sensor_data(dataset) and dataset_stretch(dataset) is not None))):
                return f"Completed bootstrap data no longer matches its state: {path}"
            prefix = dataset["sweeps"][:count]
            has_observation_digest = "prefix_observations_sha256" in state
            check_legacy = not research_replay and ("prefix_sha256" in state or not has_observation_digest)
            if ((check_legacy and _prefix_hash(raw["sweeps"][:count]) != state.get("prefix_sha256"))
                    or (has_observation_digest and _prefix_hash(prefix) != state["prefix_observations_sha256"])):
                return f"Completed bootstrap data no longer matches its state: {path}"

            rough = _read_bound_rough(path, state, research_replay=research_replay)
            if ("strategy" in state or "joint_observations_sha256" in state
                    or any(s["id"].startswith(JOINT_PATH_PREFIX) for s in dataset["sweeps"])):
                if (state.get("strategy") != JOINT_SWEEPS or rough is None
                        or "rough_observations_sha256" not in state
                        or count != len(dataset["sweeps"]) or not is_equal_strain(dataset)
                        or state.get("joint_observations_sha256") != _joint_digest(dataset, state)):
                    return f"Joint calibration no longer matches its measurement history: {path}"
            if migrate_legacy and not research_replay and ("prefix_sha256" in state or "rough_sha256" in state):
                # Write only the marker, atomically, after checking the original prefix
                # and the original rough file. Preserve the recordings and all earlier sweeps.
                state.pop("prefix_sha256", None)
                state.pop("rough_sha256", None)
                state["prefix_observations_sha256"] = _prefix_hash(prefix)
                if rough is not None:
                    state["rough_observations_sha256"] = _prefix_hash(rough)
                write_json_file(state_path, state)
        except (OSError, ValueError, TypeError) as error:
            return f"Invalid completed bootstrap dataset: {path} ({error})"
    elif path.exists():
        # Recognize interrupted passes from before the explicit state marker.
        try:
            dataset = load_observations(path)
            from autocal.equal_strain import is_equal_strain
            if any(s["id"].startswith(JOINT_PATH_PREFIX) for s in dataset["sweeps"]):
                return f"Missing joint calibration state for {path}. Restore the paired recordings and marker."
            if path.with_suffix(".rough_bootstrap.json").exists() and not is_equal_strain(dataset):
                return f"Unfinished legacy bootstrap: {path}; use a fresh dataset path. Rough data are retained."
        except (OSError, ValueError, TypeError):
            return f"Unreadable legacy bootstrap dataset: {path}"
    return None


def assess_rough_geometry(dataset, *, use_noise_mean=True, joint=False):
    machine = dataset["machine_type"]
    n, d = int(dataset["num_anchors"]), int(dataset["dimensions"])
    seed = build_anchor_initial_guess(dataset, machine_type=machine)
    if seed is None:
        raise ValueError("Rough bootstrap needs raw encoder travel and a valid mm_per_degree scale to construct independent geometry seeds")
    options = dict(fit_home_offsets=False, home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, use_noise_mean=use_noise_mean)
    if joint:
        from autocal.closure_fit import fit_seed
        fits = [fit_seed(dataset, start, use_noise_mean=use_noise_mean) for start in (seed, seed * 1.15)]
    else:
        fits = [fit_pose_least_squares(dataset, start, **options) for start in (seed, seed * 1.15)]
    fit = min(fits, key=lambda result: result["rms_mm"])
    anchors = fit["anchors"]
    vector = anchors_matrix_to_opt_vec(anchors, machine)
    ranges = joint_ranges if joint else dataset_line_lengths
    lengths = ranges(dataset, use_noise_mean=use_noise_mean)["lengths_mm"]
    stretch = fit["physical_model"].stretch_inputs(dataset, require_pose_evidence=not joint)
    inliers = fit["point_residuals_mm"] <= max(1.0, 6.0 * fit["robust_scale_mm"])
    lengths = lengths[inliers]
    if stretch is not None:
        stretch = {key: value[inliers] if isinstance(value, np.ndarray) else value
                   for key, value in stretch.items()}

    def residuals(x):
        moved = anchor_opt_vec_to_matrix(x, machine, n, d)
        return consistency_residuals(moved, lengths, np.zeros(n), stretch=stretch).ravel()

    steps = np.eye(vector.size) * 0.1
    jacobian = np.column_stack([(residuals(vector + step) - residuals(vector - step)) / 0.2
                                for step in steps])
    rank = int(np.linalg.matrix_rank(jacobian)) if jacobian.size else 0
    sigma = max(ROUGH_LINE_SIGMA_MM, 3.0 * float(fit["robust_scale_mm"]))
    max_std = (float(np.max(np.linalg.norm(np.linalg.pinv(jacobian), axis=1))) * sigma
               if rank == vector.size else float("inf"))
    # A start stuck in a far worse minimum failed; only equally good fits are rival geometries.
    rivals = [result["anchors"] for result in fits if result["rms_mm"] <= fit["rms_mm"] + ROUGH_LINE_SIGMA_MM]
    restart_difference = float(np.max(np.abs(rivals[0] - rivals[-1])))
    ready = (all(result["success"] for result in fits) and rank == vector.size
             and max_std <= MAX_ROUGH_ANCHOR_STD_MM and restart_difference <= MAX_ROUGH_ANCHOR_STD_MM
             and np.mean(inliers) >= 0.8 and fit["robust_scale_mm"] <= ROUGH_LINE_SIGMA_MM)
    return fit, {
        "ready": bool(ready), "sweeps": len(dataset["sweeps"]), "rank": rank,
        "parameters": int(vector.size), "assumed_line_sigma_mm": sigma,
        "max_anchor_std_mm": max_std if np.isfinite(max_std) else None,
        "restart_difference_mm": restart_difference,
        "inlier_fraction": float(np.mean(inliers)), "rms_mm": float(fit["rms_mm"]),
        "converged": all(result["success"] for result in fits),
    }


def next_rough_sweep(dataset, fit, *, joint=False):
    model = fit["physical_model"]
    from autocal.workspace import exploration_grid, joint_grid
    deltas, bounds = (joint_grid if joint else exploration_grid)(dataset, 9)
    candidates = generate_candidate_sweeps(
        num_anchors=int(dataset["num_anchors"]), dimensions=int(dataset["dimensions"]),
        fixed_delta_values_mm=deltas,
        machine_type=dataset["machine_type"], fixed_delta_bounds_by_anchor=bounds,
    )
    travel = JointTravel.from_dataset(dataset) if joint else JointTravel()
    placed = {travel.place(cfg): cfg for cfg in available_sweeps(dataset, candidates, tolerance_mm=1.)}
    lengths = dataset_line_lengths(dataset, use_noise_mean=model.use_noise_mean)["lengths_mm"]
    ranked = rank_candidates_pose_information(
        fit["anchors"], machine_type=dataset["machine_type"],
        observed_lengths_mm=travel.payout(lengths),
        candidates=list(placed),
        points_per_sweep=20, sigma_mm=ROUGH_LINE_SIGMA_MM, regularization=1e-6, top_k=1,
        measure_extra_ranges=has_extra_sensor_data(dataset),
        observed_stretch=model.stretch_inputs(dataset, require_pose_evidence=not joint),
    )
    if not ranked:
        raise ValueError("No informative reachable rough-bootstrap sweep remains")
    winner = ranked[0][1]
    return placed[winner] if travel.curvature is not None else winner
