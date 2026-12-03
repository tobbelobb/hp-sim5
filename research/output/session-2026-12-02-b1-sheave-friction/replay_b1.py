"""Offline replay of recorded HP5r ablations with the B1 sheave-friction model in autocal's pose fit.

Historical: runs only at commit 3764b561. The joint Delta fit it calls (fit_sheave_friction)
was removed in 1a77e687, superseded by matched pairs.

Usage: replay_b1.py EXPERIMENT_DIR [EXPERIMENT_DIR ...] [--case NAME] [--leg-start zero|leg] [--json OUT]

Each EXPERIMENT_DIR holds sweeps.json, truth.json and sweeps.headless/manifest.json of one run
(for example gdrive hp-sim5-artifacts/experiments/hp5r-ts-20261201-abl-bearing-only).
Fits follow analyze_batch.py of session-2026-12-01: fit_pose_least_squares with home offsets,
seeded at the live final anchors, without VarPro. Cases:
  live-EA  Delta=0          the live fit setting (validates the harness against the run)
  oracle   Delta=0          true EA (reproduces the recorded oracle refit)
  oracle   Delta=truth      true EA, Delta = tau_b / r of the scene
  oracle   Delta fitted     true EA, one shared Delta >= 0
  live-EA  Delta fitted     live EA, one shared Delta >= 0
--leg-start leg is a diagnostic: the first point of a leg, whose wheels' state follows unrecorded
repositioning (s = 0 in autocal), takes the direction of the leg's first step instead.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from autocal._autocal_common import _annotate_dataset_noise_model
import autocal.pose_fit as pose_fit
from autocal.pose_fit import HOME_OFFSET_PRIOR_SIGMA_MM, fit_pose_least_squares
from autocal.tools.anchor_errors import anchor_errors
from autocal.tools.imperfect_machine import convention_frame

WHEEL_RADIUS_M = 0.0065  # hp5_pulley_reduced Wheel prims; no line layering in these runs


def leg_direction_at_starts(line_motion_directions):
    """Wrap line_motion_directions so an unresolved point takes the next point's direction."""
    def directions(dataset):
        d = line_motion_directions(dataset)
        for k in range(len(d) - 2, -1, -1):
            d[k] = np.where(d[k] == 0, d[k + 1], d[k])
        return d
    return directions


def anchor_summary(fitted, truth):
    diff = convention_frame(np.asarray(fitted, float))[0] - convention_frame(truth)[0]
    per = np.linalg.norm(diff, axis=1)
    return {"worst_mm": round(float(per.max()), 3), "rms_anchor_mm": round(float(np.sqrt(np.mean(per ** 2))), 3),
            "top_dz_mm": round(float(diff[-1, 2]), 3), "per_anchor_mm": [round(float(v), 3) for v in per]}


def replay(exp_dir: Path, cases=None) -> dict:
    truth_doc = json.loads((exp_dir / "truth.json").read_text())
    truth = np.asarray(list(truth_doc["truth_anchors_mm"].values()), float)
    data = json.loads((exp_dir / "sweeps.json").read_text())
    manifest = json.loads((exp_dir / "sweeps.headless" / "manifest.json").read_text())
    s0 = float(data["config"]["m666_before_data_collection"]["S"])
    m666 = manifest["firmware_final"]["M666"]
    ea_live = float(re.search(r"\bS([-\d.eE]+)", m666).group(1))
    seed = np.asarray(anchor_errors(manifest["firmware_initial"]["M669"], manifest["firmware_final"]["M669"])["fitted_mm"], float)
    delta_true = float(truth_doc.get("bearing_friction") or 0.0) / WHEEL_RADIUS_M
    _annotate_dataset_noise_model(data, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off",
                                  find_buildup_mode="off", project_zero_tension=False)
    k_oracle, k_live = float(truth_doc["stiffness_scale"]), ea_live / s0
    out = {"experiment": exp_dir.name, "ea_live_n": ea_live, "delta_true_n": round(delta_true, 4),
           "live_fit_anchors": anchor_summary(seed, truth), "cases": {}}
    all_cases = {
        "live_ea_delta0": (k_live, 0.0, False),
        "oracle_delta0": (k_oracle, 0.0, False),
        "oracle_delta_true": (k_oracle, delta_true, False),
        "oracle_delta_fit": (k_oracle, 0.0, True),
        "live_ea_delta_fit": (k_live, 0.0, True),
    }
    for name, (k_mult, delta, fit) in all_cases.items():
        if cases and name not in cases:
            continue
        if name == "oracle_delta_true" and delta_true == 0.0:
            continue
        res = fit_pose_least_squares(data, seed, fit_home_offsets=True, home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
                                     use_noise_mean=True, spring_k_multiplier=k_mult,
                                     sheave_friction_n=delta, fit_sheave_friction=fit)
        out["cases"][name] = {"ea_n": round(s0 * k_mult, 1), "delta_n": round(float(res["sheave_friction_n"]), 4),
                              "rms_mm": round(float(res["rms_mm"]), 4), "home_offsets_skipped": res.get("home_offsets_skipped"),
                              **anchor_summary(res["anchors"], truth)}
        print(exp_dir.name, name, json.dumps(out["cases"][name]), flush=True)
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("experiments", nargs="+", type=Path)
    parser.add_argument("--case", action="append")
    parser.add_argument("--leg-start", choices=["zero", "leg"], default="zero")
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    if args.leg_start == "leg":
        pose_fit.line_motion_directions = leg_direction_at_starts(pose_fit.line_motion_directions)
    results = [replay(path, args.case) for path in args.experiments]
    if args.json:
        args.json.write_text(json.dumps(results, indent=1) + "\n")
