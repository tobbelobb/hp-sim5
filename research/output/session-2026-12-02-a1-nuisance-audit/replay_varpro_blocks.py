"""Offline ablation of VarPro nuisance blocks on preserved simulator datasets.

Refits every prefix of at least 4 sweeps of each `sweeps.json` (autocal refits after
each sweep) with the production pose fit plus VarPro, once with every block allowed
and once per selected block with that block disabled (disabling an unselected block
cannot change a greedy selection), and compares worst-coordinate anchor
error against truth in the print frame. Starts from the run's final firmware anchors
and uses its applied `M666 S` as the stiffness, like the 2026-12-01 offline refits.
Runs without `truth.json` are nominal catalog machines; their truth is the catalog M669.
Cancelled runs (no `firmware_final` in the manifest) are skipped.

Run it from a checkout of 43f90d03. Later revisions removed `dir_fric` and `rw_creep`,
so their arms' gate edits no longer apply.

Usage: replay_varpro_blocks.py OUTPUT.jsonl EXPERIMENT_DIR...
Appends one JSON row per prefix and skips prefixes already in OUTPUT.jsonl.
"""
from __future__ import annotations

import json
import re
import sys
import types
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

import autocal.stretch_varpro as varpro_module
from autocal.pose_fit import HOME_OFFSET_PRIOR_SIGMA_MM, fit_pose_least_squares
from autocal.tools.anchor_errors import anchor_errors
from autocal.tools.imperfect_machine import convention_frame, nominal_anchors

SOURCE = Path(varpro_module.__file__).read_text()
# Each arm disables one block by editing its selection gate.
ARMS = {
    "full": [],
    "no_hyst": [('("hyst", 0.25), ', "")],
    "no_dir_fric": [('("dir_fric", 0.35), ', "")],
    "no_creep": [(', ("creep", 0.45)', "")],
    "no_rw_creep": [("if cur_rms > 0.12:", "if False:")],
    "no_alpha_split": [("if split_identifiable or split_needed:", "if False:"),
                       ('if ok and has_gravity and "alpha_split" not in active_blocks', "if False")],
    "no_ripple": [],
}


def install(arm):
    text = SOURCE
    for old, new in ARMS[arm]:
        if old not in text:
            raise SystemExit(f"{arm}: gate text not found: {old!r}")
        text = text.replace(old, new)
    module = types.ModuleType("autocal.stretch_varpro")
    module.__file__ = varpro_module.__file__
    exec(compile(text, varpro_module.__file__, "exec"), module.__dict__)
    sys.modules["autocal.stretch_varpro"] = module


def error(fitted, truth):
    diff = convention_frame(fitted)[0] - convention_frame(truth)[0]
    return round(float(np.max(np.abs(diff))), 3)


def replay(exp_dir: Path, out: Path, done: set):
    manifest = json.loads((exp_dir / "sweeps.headless" / "manifest.json").read_text())
    if "firmware_final" not in manifest:
        print(exp_dir.name, "skipped: cancelled run without firmware_final", flush=True)
        return
    full_data = json.loads((exp_dir / "sweeps.json").read_text())
    for n in range(4, len(full_data["sweeps"]) + 1):
        if (exp_dir.name, n) not in done:
            row = replay_prefix(exp_dir, {**full_data, "sweeps": full_data["sweeps"][:n]})
            with out.open("a") as f:
                f.write(json.dumps(row) + "\n")


def replay_prefix(exp_dir: Path, data: dict):
    manifest = json.loads((exp_dir / "sweeps.headless" / "manifest.json").read_text())
    final = manifest["firmware_final"]
    truth_file = exp_dir / "truth.json"
    if truth_file.exists():
        truth = np.asarray(list(json.loads(truth_file.read_text())["truth_anchors_mm"].values()), dtype=float)
    else:
        truth = np.asarray(list(nominal_anchors(data["machine_type"]).values()), dtype=float)
    start = np.asarray(anchor_errors(final["M669"], final["M669"])["fitted_mm"], dtype=float)
    s0 = float(data["config"]["m666_before_data_collection"]["S"])
    match = re.search(r"\bS([-\d.eE]+)", final.get("M666") or "")
    k = float(match.group(1)) / s0 if match else 1.0
    row = {"experiment": exp_dir.name, "sweeps": len(data["sweeps"]), "spring_k_multiplier": round(k, 4)}
    for arm in ARMS:
        if arm != "full" and arm.removeprefix("no_") not in (row["full"]["blocks"] or []):
            continue
        install(arm)
        fit = fit_pose_least_squares(
            data, start, fit_home_offsets=True, home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
            fit_stretch_varpro=True, varpro_allow_ripple=(arm != "no_ripple"), spring_k_multiplier=k,
        )
        vp = fit.get("varpro") or {}
        row[arm] = {"blocks": vp.get("active_blocks"), "ripple": vp.get("ripple_period"),
                    "acc_mm": error(fit["anchors"], truth), "rms_mm": round(float(fit["rms_mm"]), 4)}
        print(exp_dir.name, row["sweeps"], arm, row[arm], flush=True)
    return row


if __name__ == "__main__":
    out = Path(sys.argv[1])
    done = {(r["experiment"], r["sweeps"]) for r in map(json.loads, out.read_text().splitlines())} if out.exists() else set()
    for d in sys.argv[2:]:
        replay(Path(d), out, done)
