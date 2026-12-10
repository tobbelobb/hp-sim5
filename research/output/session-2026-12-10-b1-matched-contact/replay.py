"""Measure local contact transfer and refit archived HP5r sweeps with fixed EA."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from autocal import pose_fit
from autocal.contact_observation import simulator_contact_routes
from autocal.tools.imperfect_machine import convention_frame, nominal_anchors

AXES = "ABCDI"
LOAD_MATCH_N = 0.10
MATCH_THRESHOLDS_N = (0.05, LOAD_MATCH_N, 0.20)
DROP_NOISE_N = 0.01
# The lower routes pass two ideal guides, two bearing wheels, then one ideal
# guide. The top's four inter-span contacts are all bearing wheels.
WHEELS = {"lower": (2, 3), "top": (0, 1, 2, 3)}


def stats(errors):
    return {"count": len(errors), "mean_abs_n": float(np.mean(errors)),
            "p95_abs_n": float(np.percentile(errors, 95)), "max_abs_n": float(max(errors))}


def matched_routes(first, second, leg_count):
    for a, b in zip(first, second, strict=True):
        if (a.path, [leg.segment for leg in a.legs]) != (b.path, [leg.segment for leg in b.legs]):
            raise ValueError("Drum-to-leg route changed within a reversal")
        if len(a.legs) != leg_count:
            raise ValueError("Unexpected HP5r route topology")
        yield a, b


def transfer(dataset, band):
    points = [p for sweep in dataset["sweeps"] for p in sweep["data_points"]]
    snapshots = [p["force_observation"] for p in points]
    routes = [simulator_contact_routes(s, AXES) for s in snapshots]
    directions = pose_fit.line_motion_directions(dataset)
    pairs = pose_fit.matched_pairs(dataset)
    errors = defaultdict(list)
    counts = defaultdict(int)
    held = defaultdict(int)
    reversal_cases = []
    for first, second in pairs:
        sample, revisit = snapshots[first], snapshots[second]
        if (sample["clock"], sample["generation"]) != (revisit["clock"], revisit["generation"]):
            raise ValueError("A reversal crosses a scene or clock boundary")
        if not (sample["step"] < revisit["step"] and sample["time_ms"] < revisit["time_ms"]):
            raise ValueError("A reversal has unordered force reads")
        for i, axis in enumerate(AXES):
            motors = [next(m for m in s["motors"] if m["axis"] == axis) for s in (sample, revisit)]
            if motors[0]["entity"] != motors[1]["entity"]:
                raise ValueError("Motor identity changed within a reversal")
            top = axis == "I"
            path_pairs = matched_routes(routes[first][axis], routes[second][axis], 5 if top else 6)
            if axis == "I" and all(m["commanded_torque_nm"] is None for m in motors):
                for path_pair in path_pairs:
                    for route in path_pair:
                        drops = route.contact_drops_n
                        held["top_path_reads"] += 1
                        held["mixed_sign_path_reads"] += max(drops) > DROP_NOISE_N and min(drops) < -DROP_NOISE_N
                continue
            sign = directions[first, i]
            if sign * directions[second, i] != -1 or any(m["commanded_torque_nm"] is None for m in motors):
                continue
            kind = "top" if top else "lower"
            wheel_indices = WHEELS[kind]
            for a, b in path_pairs:
                for j, (da, db) in enumerate(zip(a.contact_drops_n, b.contact_drops_n)):
                    if j not in wheel_indices:
                        errors["ideal_guides"].extend((abs(da), abs(db)))
                        continue
                    mismatch = abs(a.legs[j].tension_n - b.legs[j].tension_n)
                    half_reversal = sign * (da - db) / 2.0
                    reversal_cases.append((mismatch, abs(half_reversal), abs(half_reversal - band)))
                    counts["bearing_candidate_pairs"] += 1
                    if mismatch > LOAD_MATCH_N:
                        continue
                    counts["load_matched_bearing_pairs"] += 1
                    errors["reversal_zero_model"].append(abs(half_reversal))
                    errors["reversal_saturated_model"].append(abs(half_reversal - band))
                    errors["per_read_saturated_model"].extend((abs(da - sign * band), abs(db + sign * band)))
                    errors["band_overshoot"].extend((max(abs(da) - band, 0), max(abs(db) - band, 0)))
    sensitivity = []
    for threshold in MATCH_THRESHOLDS_N:
        kept = [(zero, saturated) for mismatch, zero, saturated in reversal_cases if mismatch <= threshold]
        means = np.mean(kept, axis=0).tolist() if kept else [None, None]
        sensitivity.append({"threshold_n": threshold, "count": len(kept),
                            "zero_mean_abs_n": means[0], "saturated_mean_abs_n": means[1]})
    return {"encoder_reversals": len(pairs), **counts, **held,
            "load_match_n": LOAD_MATCH_N, "mixed_sign_floor_n": DROP_NOISE_N,
            "errors": {name: stats(values) for name, values in errors.items()},
            "load_match_sensitivity": sensitivity}


def refit(dataset, truth, ea, band, use_snapshot):
    initial = np.asarray(list(nominal_anchors(dataset["machine_type"]).values()))
    original = pose_fit.dataset_stretch

    def instrumented(*args, **kwargs):
        stretch = original(*args, **kwargs)
        return pose_fit.with_simulator_span_forces(dataset, stretch) if use_snapshot else stretch

    # Wire the audit-only load source into the normal optimizer. All replay,
    # residual, solver, offset prior, and outlier logic is shared.
    with patch.object(pose_fit, "dataset_stretch", instrumented):
        fit = pose_fit.fit_pose_least_squares(
            dataset, initial, fit_home_offsets=True,
            home_offset_prior_sigma_mm=pose_fit.HOME_OFFSET_PRIOR_SIGMA_MM,
            spring_k_multiplier=ea / dataset["config"]["m666_before_data_collection"]["S"],
            sheave_friction_n=band,
        )
    optimizer = {key: fit[key] for key in ("success", "status", "message")}
    if not optimizer["success"]:
        model = "snapshot_span_model" if use_snapshot else "command_model"
        raise RuntimeError(f"{model} failed to converge ({optimizer['status']}): {optimizer['message']}")
    fitted, _ = convention_frame(fit["anchors"])
    expected, _ = convention_frame([truth["truth_anchors_mm"][axis] for axis in AXES])
    error = fitted - expected
    score = {"optimizer": optimizer, "top_z_error_mm": float(error[-1, 2]),
             "worst_anchor_mm": float(np.max(np.linalg.norm(error, axis=1))),
             "home_offsets_skipped": fit["home_offsets_skipped"]}
    return score, fit["point_residuals_mm"], fit["rejected_points"]


def paired_scores(dataset, fits):
    identities = [
        {"sweep_id": sweep["id"], "point_index": index}
        for sweep in dataset["sweeps"]
        for index, _ in enumerate(sweep["data_points"])
    ]
    common = np.ones(len(identities), dtype=bool)
    for _, _, rejected in fits.values():
        common[rejected] = False
    if not common.any():
        raise ValueError("The two fits have no common retained points")

    scores = {}
    for name, (fit, point_norms, rejected) in fits.items():
        scores[name] = {
            **fit,
            "rejected_point_count": len(rejected),
            "rejected_points": [{"row": int(row), **identities[row]} for row in rejected],
            "rms_point_norm_all_mm": float(np.sqrt(np.mean(point_norms**2))),
            "rms_point_norm_common_mm": float(np.sqrt(np.mean(point_norms[common]**2))),
        }
    return {
        "rms_definition": "Square root of the mean across points of the sum of squared measured range residuals at each point, in mm.",
        "common_retained_point_count": int(common.sum()),
        **scores,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("truth", type=Path)
    parser.add_argument("--ea", type=float, required=True)
    parser.add_argument("--torque", type=float, required=True)
    parser.add_argument("--radius-mm", type=float, default=6.5)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    content = args.dataset.read_bytes()
    dataset = json.loads(content)
    truth_bytes = args.truth.read_bytes()
    truth = json.loads(truth_bytes)
    band = args.torque / (args.radius_mm * 1e-3)
    result = {
        "dataset_sha256": hashlib.sha256(content).hexdigest(),
        "truth_sha256": hashlib.sha256(truth_bytes).hexdigest(),
        "sweeps": len(dataset["sweeps"]), "points": sum(len(s["data_points"]) for s in dataset["sweeps"]),
        "ea_n": args.ea, "bearing_torque_nm": args.torque, "radius_mm": args.radius_mm, "band_n": band,
        "transfer": transfer(dataset, band),
    }
    # Keep the contact result if a later fit is interrupted.
    def save():
        args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")

    save()
    fits = {
        name: refit(dataset, truth, args.ea, band, use_snapshot)
        for name, use_snapshot in (("command_model", False), ("snapshot_span_model", True))
    }
    result.update(paired_scores(dataset, fits))
    save()


if __name__ == "__main__":
    main()
