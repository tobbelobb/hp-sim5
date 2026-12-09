"""Aggregate A14 traced-probe accuracy runs and check the hypotheses in design.md.

    .venv/bin/python research/output/session-2026-12-09-a14-traced-probe-accuracy/aggregate.py \
        MANIFEST.json --fetch-dir output/a14-study/runs --output results.json

Fetches each run's `a14_analysis.json`, `truth.json` and `spec.json` from gdrive://hp-sim5-artifacts
(skipped when already present), then writes per-cell tables and hypothesis verdicts.
"""
import argparse
import itertools
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

STORE = "gdrive://hp-sim5-artifacts"
ROOT = Path.cwd()


def fetch(experiment_id: str, directory: Path) -> Path | None:
    target = directory / experiment_id
    if (target / "a14_analysis.json").is_file():
        return target
    for name in ("a14_analysis.json", "spec.json", "result.json"):
        subprocess.run([sys.executable, "scripts/hp_sim5_run.py", "artifacts", "--store", STORE, "get",
                        experiment_id, str(target), "--file", name], cwd=ROOT, capture_output=True, text=True)
    return target if (target / "a14_analysis.json").is_file() else None


def rms(values):
    values = np.asarray([v for v in values if v is not None and np.isfinite(v)], dtype=float)
    return float(np.sqrt(np.mean(values ** 2))) if values.size else None


def max_abs(values):
    values = np.asarray([v for v in values if v is not None and np.isfinite(v)], dtype=float)
    return float(np.max(np.abs(values))) if values.size else None


def step_errors(steps):
    """Sensor and held-axis errors (mm) of each arm against truth, over steps with full truth."""
    out = {f"{axis}_{arm}": [] for axis in ("sensor", "held") for arm in ("traced", "untraced", "raw")}
    out["paired_gain_mm"] = []
    for s in steps:
        if s["traced_mm"] is None or not np.isfinite(s["true_mm"]) or not np.all(np.isfinite(s["held_true_mm"])):
            continue
        e = {arm: s[f"{arm}_mm"] - s["true_mm"] for arm in ("traced", "untraced", "raw")}
        for arm, value in e.items():
            out[f"sensor_{arm}"].append(value)
        out["paired_gain_mm"].append(abs(e["untraced"]) - abs(e["traced"]))
        for arm in ("traced", "untraced", "raw"):
            out[f"held_{arm}"].extend(np.subtract(s[f"held_{arm}_mm"], s["held_true_mm"]).tolist())
    return out


def summarize(errors):
    out = {}
    for key, values in errors.items():
        if key == "paired_gain_mm":
            v = np.asarray(values)
            out[key] = {"mean": float(v.mean()) if v.size else None, "min": float(v.min()) if v.size else None,
                        "fraction_traced_better_or_equal": float(np.mean(v >= 0)) if v.size else None}
        else:
            out[key] = {"rms": rms(values), "max_abs": max_abs(values), "n": len(values)}
    return out


def ea_rows(analysis):
    true_ea = analysis["truth"]["scene_ea_per_path_n"]
    true_ea = true_ea[0] if len(true_ea) == 1 else None
    rows = {}
    for estimator in ("settled", "continued", "loading", "unloading", "joint"):
        key = "rope_stiffness_n" if estimator == "joint" else "stiffness_n"
        tr, un = (analysis["estimates"][arm][estimator] for arm in ("traced", "untraced"))
        t, u = (None if r is None else r.get(key) for r in (tr, un))
        rows[estimator] = {
            "true_ea_n": true_ea, "traced_n": t, "untraced_n": u,
            "traced_rel_error": None if t is None or not true_ea else t / true_ea - 1,
            "untraced_rel_error": None if u is None or not true_ea else u / true_ea - 1,
            "traced_minus_untraced_rel": None if t is None or u is None else t / u - 1,
        }
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--fetch-dir", type=Path, default=Path("output/a14-study/runs"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    specs = json.loads(args.manifest.read_text())["experiments"]
    runs, missing = {}, []
    for spec in specs:
        directory = fetch(spec["experiment_id"], args.fetch_dir)
        if directory is None:
            missing.append(spec["experiment_id"])
            continue
        runs[spec["experiment_id"]] = json.loads((directory / "a14_analysis.json").read_text())

    hypotheses = {"H1_parity": [], "H2_complete": [], "H4_bound_violations": []}
    per_run = {}
    for run_id, a in runs.items():
        complete = (a["levels"] > 0 and a["levels_traced"] == a["levels"] and a["levels_with_truth"] == a["levels"])
        hypotheses["H1_parity"].append({"run": run_id, "shared_reads": a["shared_reads"],
                                        "max_abs_diff_mm": a["shared_read_max_abs_diff_mm"]})
        hypotheses["H2_complete"].append({"run": run_id, "complete": complete, "levels": a["levels"],
                                          "traced": a["levels_traced"], "with_truth": a["levels_with_truth"]})
        for s in a["steps"]:
            if s["traced_mm"] is not None and abs(s["untraced_mm"] - s["traced_mm"]) > s["bound_mm"] + 1e-9:
                hypotheses["H4_bound_violations"].append({"run": run_id, "probe": s["probe"], "step": s["step"],
                                                          "diff_mm": s["untraced_mm"] - s["traced_mm"],
                                                          "bound_mm": s["bound_mm"]})
        per_run[run_id] = {"cell": a["cell"], "complete": complete, "probes": a["probes"], "levels": a["levels"],
                           "trace_rows": a["trace_rows"], "motion_sha256": a["dataset_motion_sha256"],
                           "errors": summarize(step_errors(a["steps"])), "ea": ea_rows(a),
                           "collection_wall_s": a.get("collection_wall_s")}

    cells = {}
    usable = {k: v for k, v in runs.items() if per_run[k]["complete"] and not k.endswith("-repeat")}
    keys = sorted({(a["cell"]["line"], a["cell"]["prewind_strand_n"], a["cell"]["probe"]) for a in usable.values()})
    for line, prewind, probe in keys:
        members = [k for k, a in usable.items()
                   if (a["cell"]["line"], a["cell"]["prewind_strand_n"], a["cell"]["probe"]) == (line, prewind, probe)]
        pooled = {}
        for k in members:
            for key, values in step_errors(runs[k]["steps"]).items():
                pooled.setdefault(key, []).extend(values)
        summary = summarize(pooled)
        ea = {est: [per_run[k]["ea"][est] for k in members] for est in ("settled", "continued", "loading", "unloading", "joint")}
        cells[f"{line}/z{prewind:g}/p{probe}"] = {
            "runs": members, "errors": summary,
            "H3_traced_rms_le_untraced": (summary["sensor_traced"]["rms"] is not None
                                          and summary["sensor_traced"]["rms"] <= summary["sensor_untraced"]["rms"]),
            "ea": {est: {
                "traced_rel_error": [r["traced_rel_error"] for r in rows],
                "untraced_rel_error": [r["untraced_rel_error"] for r in rows],
                "traced_minus_untraced_rel": [r["traced_minus_untraced_rel"] for r in rows],
            } for est, rows in ea.items()},
        }

    repeats = {}
    for run_id in runs:
        if run_id.endswith("-repeat") and run_id[:-len("-repeat")] in runs:
            base = run_id[:-len("-repeat")]
            repeats[base] = {"identical_motion": per_run[base]["motion_sha256"] == per_run[run_id]["motion_sha256"],
                             "ea_settled": [per_run[x]["ea"]["settled"]["traced_n"] for x in (base, run_id)]}
    result = {
        "runs_expected": len(specs), "runs_analysed": len(runs), "missing": missing,
        "H1_pass": all(h["max_abs_diff_mm"] == 0.0 for h in hypotheses["H1_parity"] if h["shared_reads"]),
        "H2_pass": all(h["complete"] for h in hypotheses["H2_complete"]),
        "H3_pass": all(c["H3_traced_rms_le_untraced"] for c in cells.values()),
        "H4_pass": not hypotheses["H4_bound_violations"],
        "H6_repeats": repeats,
        "hypotheses": hypotheses, "cells": cells, "per_run": per_run,
    }
    args.output.write_text(json.dumps(result, indent=1, default=float) + "\n")
    print(json.dumps({k: result[k] for k in ("runs_expected", "runs_analysed", "missing", "H1_pass", "H2_pass",
                                             "H3_pass", "H4_pass", "H6_repeats")}, indent=1, default=float))
    for name, c in cells.items():
        e = c["errors"]
        print(f"{name:26s} n={e['sensor_traced']['n']:3d} sensor RMS traced/untraced/raw "
              f"{e['sensor_traced']['rms']:.5f}/{e['sensor_untraced']['rms']:.5f}/{e['sensor_raw']['rms']:.5f} mm "
              f"held {e['held_traced']['rms']:.5f}/{e['held_untraced']['rms']:.5f}/{e['held_raw']['rms']:.5f} "
              f"H3={c['H3_traced_rms_le_untraced']}")


if __name__ == "__main__":
    main()
