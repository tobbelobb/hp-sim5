#!/usr/bin/env python3
"""Score anchor point fits on recorded benchmark sweeps with injected disturbances.

The recorded sweeps are the November 19 benchmark runs (revision 923c2baa) of each
benchmark machine. Each variant changes only the recorded lengths, so the same fit
runs on clean, disturbed (pushed lines and single-point outliers) and noisy data.
The generators and stored events are in autocal/tools/disturb_dataset.py.

The pytest suite (autocal/tests/test_disturbed_robustness.py) enforces the limits.
The Physics Completion workflow records the measured errors on every main commit.
"""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from autocal._autocal_common import _normalize_dataset_point_roles, build_anchor_initial_guess  # noqa: E402
from autocal.pose_fit import HOME_OFFSET_PRIOR_SIGMA_MM, fit_pose_least_squares, shift_dataset_home_offsets  # noqa: E402
from autocal.tools.disturb_dataset import PULL_PROFILE  # noqa: E402
from autocal.tools.regress_calibration_logs import BENCHMARK_MACHINES  # noqa: E402
from autocal.tools.robustness_cases import RECORDING, ROBUSTNESS_MACHINES, VARIANTS  # noqa: E402

REFERENCES = ROOT / "autocal" / "data" / "references"
TRUTH = dict(BENCHMARK_MACHINES)
assert set(TRUTH) == set(ROBUSTNESS_MACHINES), "robustness cases and benchmark truth disagree"
# Max anchor error of the same fit on the undisturbed benchmark sweeps, plus 0.5 mm.
LIMIT_MM = {"hangprinter_3": 1.45, "hangprinter_4": 1.2,
            "hangprinter_5": 1.4, "hangprinter_5_pulley_reduced": 1.8}


def dataset_name(variant: str, machine: str) -> str:
    return f"{VARIANTS[variant]}_{RECORDING}_{machine}"


def load(name: str) -> dict:
    return json.loads((REFERENCES / f"{name}.json").read_text())


def disturbed_points(dataset: dict) -> set[int]:
    """Flat indices of points the recorded events changed."""
    starts = np.cumsum([0] + [len(sweep["data_points"]) for sweep in dataset["sweeps"]])
    disturbed = set()
    for event in dataset.get("disturbances", []):
        if event["kind"] == "noise":
            continue
        profile = PULL_PROFILE if event["kind"] == "pull" else (1.0,)
        disturbed.update(int(starts[event["sweep"]]) + event["point"] + offset
                         for offset, fraction in enumerate(profile) if fraction > 0)
    return disturbed


def fit_recorded(dataset: dict) -> dict:
    """The production point fit: home offsets first, then anchors on shifted lengths."""
    dataset = copy.deepcopy(dataset)
    _normalize_dataset_point_roles(dataset)
    seed = build_anchor_initial_guess(dataset, machine_type=dataset["machine_type"])
    offsets = fit_pose_least_squares(dataset, seed, fit_home_offsets=True,
                                     home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM)
    return fit_pose_least_squares(shift_dataset_home_offsets(dataset, offsets["home_offsets_mm"]),
                                  offsets["anchors"], fit_home_offsets=False,
                                  home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM)


def max_anchor_error_mm(fit: dict, machine: str) -> float:
    return float(np.max(np.linalg.norm(fit["anchors"] - np.asarray(TRUTH[machine]), axis=1)))


def measure(machine: str, variant: str) -> dict:
    """One variant on one machine. accepted is None where the suite sets no limit."""
    dataset = load(dataset_name(variant, machine))
    fit = fit_recorded(dataset)
    error = max_anchor_error_mm(fit, machine)
    rejected = {int(i) for i in fit["rejected_points"].tolist()}
    expected = disturbed_points(dataset)
    result = dict(max_anchor_error_mm=error, rejected_points=len(rejected),
                  disturbed_points=len(expected), wrongly_rejected=len(rejected - expected),
                  missed=len(expected - rejected), accepted=None)
    if variant == "disturbed":
        result["accepted"] = error <= LIMIT_MM[machine] and rejected == expected
    elif variant == "noise-0.2mm":
        result["accepted"] = not rejected
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=Path, help="JSON file: {machine: {variant: result}}")
    parser.add_argument("--machine", action="append", choices=sorted(TRUTH))
    parser.add_argument("--variant", action="append", choices=list(VARIANTS))
    args = parser.parse_args()
    results = {}
    for machine in args.machine or sorted(TRUTH):
        for variant in args.variant or VARIANTS:
            try:
                value = measure(machine, variant)
            except Exception as error:  # noqa: BLE001 - recorded as an execution failure
                value = {"error": f"{type(error).__name__}: {str(error).splitlines()[0][:300] if str(error) else ''}"}
            results.setdefault(machine, {})[variant] = value
            print(machine, variant, json.dumps(value), flush=True)
            # Keep partial results when a later fit crashes the interpreter.
            args.output.write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    main()
