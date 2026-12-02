"""Offline check of matched-pair sheave-friction identification on a recorded HP5r dataset.

Usage: pilot_pairs.py DATASET.json TRUTH.json [--k-mult K]

Seeds the home-offset pose fit at the true anchors (true EA unless --k-mult), estimates Delta from
the matched-pair residual gaps (pose_fit.fit_sheave_friction_from_pairs), and refits with it.
Prints the raw recorded pair gaps on the torque-controlled lines, Delta, top Z and worst anchor.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.pose_fit import (HOME_OFFSET_PRIOR_SIGMA_MM, dataset_line_lengths, fit_pose_least_squares,
                              fit_sheave_friction_from_pairs, matched_pairs)
from autocal.tools.imperfect_machine import convention_frame

WHEEL_RADIUS_M = 0.0065


def summary(fitted, truth):
    diff = convention_frame(np.asarray(fitted, float))[0] - convention_frame(truth)[0]
    per = np.linalg.norm(diff, axis=1)
    return {"worst_mm": round(float(per.max()), 3), "top_dz_mm": round(float(diff[-1, 2]), 3),
            "per_anchor_mm": [round(float(v), 3) for v in per]}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset", type=Path)
    parser.add_argument("truth", type=Path)
    parser.add_argument("--k-mult", type=float)
    args = parser.parse_args()
    truth_doc = json.loads(args.truth.read_text())
    truth = np.asarray(list(truth_doc["truth_anchors_mm"].values()), float)
    data = json.loads(args.dataset.read_text())
    _annotate_dataset_noise_model(data, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off",
                                  find_buildup_mode="off", project_zero_tension=False)
    k = args.k_mult if args.k_mult is not None else float(truth_doc["stiffness_scale"])
    pairs = matched_pairs(data)
    lengths = dataset_line_lengths(data)["lengths_mm"]
    raw_gap = lengths[pairs[:, 1]] - lengths[pairs[:, 0]]
    print(f"{len(lengths)} points, {len(pairs)} pairs; recorded length gap (revisit - forward) per line, mm:")
    print("  median", np.round(np.nanmedian(raw_gap, axis=0), 3), " mean |gap|", np.round(np.nanmean(np.abs(raw_gap), axis=0), 3))
    opts = dict(fit_home_offsets=True, home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, spring_k_multiplier=k)
    base = fit_pose_least_squares(data, truth, **opts)
    est = fit_sheave_friction_from_pairs(data, base["anchors"], base["home_offsets_mm"], spring_k_multiplier=k)
    at_truth = fit_sheave_friction_from_pairs(data, truth, np.zeros(len(truth)), spring_k_multiplier=k)
    delta_true = float(truth_doc.get("bearing_friction") or 0.0) / WHEEL_RADIUS_M
    refit = fit_pose_least_squares(data, base["anchors"], sheave_friction_n=est["sheave_friction_n"], **opts)
    oracle = fit_pose_least_squares(data, base["anchors"], sheave_friction_n=delta_true, **opts)
    out = {"k_mult": k, "delta_true_n": round(delta_true, 4),
           "pairs_estimate": {key: round(float(v), 4) for key, v in est.items()},
           "pairs_estimate_at_truth_geometry": {key: round(float(v), 4) for key, v in at_truth.items()},
           "delta0": {**summary(base["anchors"], truth), "rms_mm": round(base["rms_mm"], 4)},
           "delta_pairs": {**summary(refit["anchors"], truth), "rms_mm": round(refit["rms_mm"], 4)},
           "delta_true": {**summary(oracle["anchors"], truth), "rms_mm": round(oracle["rms_mm"], 4)}}
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
