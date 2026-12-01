"""Re-score archived live cadence runs with the final diagnostic implementation."""
import argparse
import copy
import hashlib
import json
from pathlib import Path

import numpy as np

from autocal.compliance import estimate_compliance_scale
from autocal.compliance_diagnostics import estimate_compliance_diagnostics


def score(directory):
    path = directory / "sweeps.json"
    data = json.loads(path.read_text())
    events = [json.loads(line) for line in (directory / "sweeps.full_auto_log.jsonl").read_text().splitlines()]
    summary = next(event for event in events if event.get("event") == "summary")
    selection = summary["selection"]
    selected = next(row for row in events if row.get("iteration") == selection["iteration"])
    offsets = next(row["metrics"]["home_offsets_mm"] for row in selected["runs"]
                   if row["id"] == selection["run_id"])
    anchors = np.asarray(summary["fitted_anchors"])
    count = 0
    phase_bases, phase_levels = [], []
    primary = copy.deepcopy(data)
    for sweep in primary["sweeps"]:
        metadata = sweep.get("metadata") or {}
        retained = []
        for probe in metadata.get("compliance_probes", []):
            if probe.get("phase_role") == "antiphase":
                continue
            count += 1
            phases = probe.pop("phase_levels", [])
            probe["antiphase_verified"] = False
            if phases:
                phase_bases.append(phases[0]["electrical_phase_deg"])
                phase_levels.extend(level["electrical_phase_deg"] for level in phases if level["verified"])
            retained.append(probe)
        if "compliance_probes" in metadata:
            metadata["compliance_probes"] = retained
    return {
        "dataset_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "diagnostics": estimate_compliance_diagnostics(data, anchors, offsets),
        "primary_only": estimate_compliance_scale(primary, anchors, offsets),
        "num_primary_cycles": count,
        "baseline_phase_degrees": phase_bases,
        "verified_phase_degrees": phase_levels,
        "worst_modeled_cogging_residual_fraction": (
            float(np.abs(np.cos(np.deg2rad(phase_levels) / 2)).max()) if phase_levels else None
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    print(json.dumps(score(args.directory), indent=2))


if __name__ == "__main__":
    main()
