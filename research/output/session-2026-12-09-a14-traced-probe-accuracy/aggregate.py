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


ARMS = ("traced", "untraced", "raw")


def step_errors(steps, run_id=""):
    """Sensor and held-axis errors (mm) of each arm against truth, over steps with full truth.

    Primary pairing ("instant"): the encoder at the truth sample's instant plus the arm's material
    correction (arm minus raw, which depends on force and history, not on the encoder average).
    Secondary ("window"): the arm as Autocal uses it, built on quiet-window means, which also
    carry the drum's post-step relaxation (pilot.md).
    """
    out = {f"{pairing}_{axis}_{arm}": [] for pairing in ("instant", "window")
           for axis in ("sensor", "held") for arm in ARMS}
    out.update(paired_gain_mm=[], arm_separation_mm=[], group=[])
    for s in steps:
        if s["traced_mm"] is None or not np.isfinite(s["true_mm"]) or not np.all(np.isfinite(s["held_true_mm"])):
            continue
        e = {arm: s["instant_mm"] + s[f"{arm}_mm"] - s["raw_mm"] - s["true_mm"] for arm in ARMS}
        for arm in ARMS:
            out[f"instant_sensor_{arm}"].append(e[arm])
            out[f"window_sensor_{arm}"].append(s[f"{arm}_mm"] - s["true_mm"])
            corr = np.subtract(s[f"held_{arm}_mm"], s["held_raw_mm"])
            out[f"instant_held_{arm}"].extend((np.add(s["held_instant_mm"], corr) - s["held_true_mm"]).tolist())
            out[f"window_held_{arm}"].extend(np.subtract(s[f"held_{arm}_mm"], s["held_true_mm"]).tolist())
        out["paired_gain_mm"].append(abs(e["untraced"]) - abs(e["traced"]))
        out["arm_separation_mm"].append(abs(s["untraced_mm"] - s["traced_mm"]))
        out["group"].append(f"{run_id}/{s['probe'][0]}/{s['probe'][1]}")
    return out


COMPONENTS = ("unknown_arc_mm", "travel_traced_mm", "travel_untraced_mm", "window_offset_mm", "net_raw_mm")


def bound_checks(step):
    """`(axis, untraced - traced, bound)` for the sensor and every held axis of a traced step.

    The bound is `(1 - rho_min) / 2 * (travel_traced + travel_untraced + window_offset)` per axis
    (run_cell.py), on accumulated motion rather than net displacement."""
    if step["traced_mm"] is None:
        return []
    out = [(step["sensor"], step["untraced_mm"] - step["traced_mm"], step["bound_mm"])]
    if "held_bound_mm" in step:
        out += [(axis, u - t, b) for axis, u, t, b in zip(step["held"], step["held_untraced_mm"],
                                                          step["held_traced_mm"], step["held_bound_mm"])]
    return out


def component_summary(components):
    """Sizes of the error sources across traced steps and axes (mm): the untraced arm's payout into
    storage of unknown tension, each arm's travel and the motion the untraced arm does not see."""
    if not components:
        return {}
    c = {k: np.asarray(v, dtype=float) for k, v in components.items()}
    unresolved = c["travel_traced_mm"] - c["travel_untraced_mm"]
    out = {k: {"median": float(np.median(v)), "max": float(np.max(v))} for k, v in c.items()}
    out["unresolved_travel_mm"] = {"median": float(np.median(unresolved)), "max": float(np.max(unresolved)),
                                   "fraction_positive": float(np.mean(unresolved > 0))}
    ratio = c["travel_traced_mm"] / np.maximum(c["net_raw_mm"], 1e-9)
    out["traced_travel_over_net"] = {"median": float(np.median(ratio)), "max": float(np.max(ratio))}
    return out


def h3_verdict(errors, rng=np.random.default_rng(20261209), draws=10000):
    """Pre-registered after the pilot (pilot.md): the arms can only be ranked where they separate.

    `resolvable` when the mean arm separation is at least twice the standard error of the mean
    traced error. Then the paired gain |e_untraced| - |e_traced| is bootstrapped over probes:
    `pass` unless the 95% interval lies wholly below zero (traced worse); `better` when it lies
    wholly above zero.
    """
    gain = np.asarray(errors["paired_gain_mm"])
    if not gain.size:
        return {"verdict": "no data"}
    separation = float(np.mean(errors["arm_separation_mm"]))
    se = float(np.std(errors["instant_sensor_traced"], ddof=1) / np.sqrt(gain.size)) if gain.size > 1 else np.inf
    groups = np.asarray(errors["group"])
    names = np.unique(groups)
    index = [np.flatnonzero(groups == g) for g in names]
    boot = np.array([np.mean(gain[np.concatenate([index[i] for i in rng.integers(len(index), size=len(index))])])
                     for _ in range(draws)])
    lo, hi = (float(x) for x in np.percentile(boot, [2.5, 97.5]))
    out = {"n_steps": int(gain.size), "n_probes": len(names), "mean_separation_mm": separation,
           "traced_error_se_mm": se, "mean_gain_mm": float(gain.mean()), "gain_ci95_mm": [lo, hi]}
    if separation < 2 * se:
        out["verdict"] = "unresolvable"
    else:
        out["verdict"] = "fail" if hi < 0 else ("better" if lo > 0 else "pass")
    return out


def summarize(errors):
    out = {}
    for key, values in errors.items():
        if key == "group":
            continue
        if key in ("paired_gain_mm", "arm_separation_mm"):
            v = np.asarray(values)
            out[key] = {"mean": float(v.mean()) if v.size else None, "min": float(v.min()) if v.size else None,
                        "max": float(v.max()) if v.size else None,
                        "fraction_ge_0": float(np.mean(v >= 0)) if v.size else None}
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
    parser.add_argument("--twin", action="append", default=[], metavar="RUN=OTHER",
                        help="Also compare RUN with OTHER (e.g. its pilot) for H6; OTHER is fetched if needed")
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
    per_run, ratios, components = {}, {}, {}
    for run_id, a in runs.items():
        complete = (a["levels"] > 0 and a["levels_traced"] == a["levels"] and a["levels_with_truth"] == a["levels"])
        hypotheses["H1_parity"].append({"run": run_id, "shared_reads": a["shared_reads"],
                                        "max_abs_diff_mm": a["shared_read_max_abs_diff_mm"]})
        hypotheses["H2_complete"].append({"run": run_id, "complete": complete, "levels": a["levels"],
                                          "traced": a["levels_traced"], "with_truth": a["levels_with_truth"]})
        for s in a["steps"]:
            for axis, diff, bound in bound_checks(s):
                ratios.setdefault("sensor" if axis == s["sensor"] else "held", []).append(
                    abs(diff) / bound if bound > 0 else (0.0 if diff == 0 else np.inf))
                if abs(diff) > bound + 1e-9:
                    hypotheses["H4_bound_violations"].append({"run": run_id, "probe": s["probe"], "step": s["step"],
                                                              "axis": axis, "diff_mm": diff, "bound_mm": bound})
            if s["traced_mm"] is not None and "axes" in s:
                for key in COMPONENTS:
                    components.setdefault(key, []).extend(s[key])
        per_run[run_id] = {"cell": a["cell"], "complete": complete, "probes": a["probes"], "levels": a["levels"],
                           "trace_rows": a["trace_rows"], "motion_sha256": a["dataset_motion_sha256"],
                           "errors": summarize(step_errors(a["steps"], run_id)), "ea": ea_rows(a),
                           "collection_wall_s": a.get("collection_wall_s")}

    cells = {}
    usable = {k: v for k, v in runs.items() if per_run[k]["complete"] and not k.endswith("-repeat")}
    keys = sorted({(a["cell"]["line"], a["cell"]["prewind_strand_n"], a["cell"]["probe"]) for a in usable.values()})
    for line, prewind, probe in keys:
        members = [k for k, a in usable.items()
                   if (a["cell"]["line"], a["cell"]["prewind_strand_n"], a["cell"]["probe"]) == (line, prewind, probe)]
        pooled = {}
        for k in members:
            for key, values in step_errors(runs[k]["steps"], k).items():
                pooled.setdefault(key, []).extend(values)
        summary = summarize(pooled)
        ea = {est: [per_run[k]["ea"][est] for k in members] for est in ("settled", "continued", "loading", "unloading", "joint")}
        cells[f"{line}/z{prewind:g}/p{probe}"] = {
            "runs": members, "errors": summary,
            "H3": h3_verdict(pooled),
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
    for pair in args.twin:
        run_id, other = pair.split("=", 1)
        directory = fetch(other, args.fetch_dir)
        if run_id in runs and directory is not None:
            b = json.loads((directory / "a14_analysis.json").read_text())
            a = runs[run_id]
            repeats[f"{run_id}={other}"] = {
                "identical_motion": a["dataset_motion_sha256"] == b["dataset_motion_sha256"],
                "ea_settled": [x["estimates"]["traced"]["settled"]["stiffness_n"]
                               if x["estimates"]["traced"]["settled"] else None for x in (a, b)]}
    result = {
        "runs_expected": len(specs), "runs_analysed": len(runs), "missing": missing,
        "H1_pass": all(h["max_abs_diff_mm"] == 0.0 for h in hypotheses["H1_parity"] if h["shared_reads"]),
        "H2_pass": all(h["complete"] for h in hypotheses["H2_complete"]),
        "H3_verdicts": {name: c["H3"]["verdict"] for name, c in cells.items()},
        "H3_pass": all(c["H3"]["verdict"] in ("pass", "better", "unresolvable") for c in cells.values()),
        "H4_pass": not hypotheses["H4_bound_violations"],
        "H4_bound_use": {kind: {"n": len(v), "max": float(np.max(v)), "median": float(np.median(v))}
                         for kind, v in ratios.items()},
        "H4_components": component_summary(components),
        "H6_repeats": repeats,
        "hypotheses": hypotheses, "cells": cells, "per_run": per_run,
    }
    args.output.write_text(json.dumps(result, indent=1, default=float) + "\n")
    print(json.dumps({k: result[k] for k in ("runs_expected", "runs_analysed", "missing", "H1_pass", "H2_pass",
                                             "H3_verdicts", "H3_pass", "H4_pass", "H4_bound_use",
                                             "H4_components", "H6_repeats")}, indent=1, default=float))
    for name, c in cells.items():
        e, h = c["errors"], c["H3"]
        print(f"{name:20s} n={e['instant_sensor_traced']['n']:3d} instant RMS traced/untraced/raw "
              f"{e['instant_sensor_traced']['rms']:.5f}/{e['instant_sensor_untraced']['rms']:.5f}/"
              f"{e['instant_sensor_raw']['rms']:.5f} mm; separation {h['mean_separation_mm']:.6f} vs "
              f"2SE {2 * h['traced_error_se_mm']:.6f}; gain {h['mean_gain_mm']:+.6f} "
              f"[{h['gain_ci95_mm'][0]:+.6f}, {h['gain_ci95_mm'][1]:+.6f}] H3={h['verdict']}")

if __name__ == "__main__":
    main()
