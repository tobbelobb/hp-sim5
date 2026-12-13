"""Score archived joint decisions and controlled perturbations. No firmware access."""
from copy import deepcopy
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

from autocal.closure_fit import RecoverableFitError
from autocal.closure_history import ClosureHistory
from autocal.design import joint_fit
from autocal.observations import load_observations
from autocal.pose_observations import dataset_stretch
from autocal.rough_bootstrap import assess_rough_geometry
from autocal.tools.imperfect_machine import convention_frame


def shifted(profiles, shift):
    """Bias just the last two paths' primary encoder observations, both legs."""
    profiles = deepcopy(profiles)
    for sweep in profiles["sweeps"][-2:]:
        for point in sweep["data_points"]:
            axis = point.get("source_sensor_anchor", sweep["sensor_anchor"])
            angle = shift / profiles["config"]["mm_per_degree"][axis]
            for field in ("raw_angles_deg", "mu"):
                point[field][axis] += angle
            role = "sensor" if axis == sweep["sensor_anchor"] else "drive"
            for suffix in ("", "_mu"):
                point[f"l_{role}{suffix}"] += shift
    return profiles


def score(folder, *, faults=False):
    rough = load_observations(folder / "sweeps.rough_bootstrap.json")
    profiles = load_observations(folder / "sweeps.json")
    fit, report = assess_rough_geometry(rough, joint=True)
    assert report["ready"]
    seed = fit["anchors"]
    data = dict(profiles, sweeps=rough["sweeps"] + profiles["sweeps"])
    stretch = dataset_stretch(data, require_pose_evidence=False, winding_anchors=seed)
    full = ClosureHistory.from_dataset(data, seed, stretch, use_noise_mean=True)
    expected = convention_frame(list(json.loads((folder / "truth.json").read_text()).values()))[0]
    for count in range(3, len(profiles["sweeps"]) + 1):
        prefix = dict(profiles, sweeps=profiles["sweeps"][:count])
        points = sum(len(s["data_points"]) for s in rough["sweeps"] + prefix["sweeps"])
        memory, phase = full.retained_mm[:points], full.phase_rad[:points]
        for mode, history in (
            ("original", ClosureHistory()), ("memory", ClosureHistory(memory)),
            ("phase", ClosureHistory(None, phase)), ("both", ClosureHistory(memory, phase)),
        ):
            for shift in ((0., -.5, .5) if faults and mode in ("original", "both") else (0.,)):
                sample = shifted(prefix, shift) if shift else prefix
                row = dict(case=folder.name, points=points, profiles=count, model=mode, shift=shift)
                # History is shared across the four ablations. The fault is in
                # the retained range snapshot. Recompute its encoder phase.
                if shift and mode == "both":
                    changed = dict(sample, sweeps=rough["sweeps"] + sample["sweeps"])
                    history = ClosureHistory.from_dataset(changed, seed, stretch, use_noise_mean=True)
                try:
                    with patch.object(ClosureHistory, "from_dataset", return_value=history):
                        plan, checks = joint_fit(rough, sample, seed, use_noise_mean=True, precision_mm=1.,
                                                 log=lambda _: None, dataset_path=folder)
                    row.update(accepted=checks["accepted"], max_mm=float(np.max(abs(expected - plan["anchors"]))),
                               omitted_mm=checks["max_path_error_mm"], shift_mm=checks["max_shift_mm"],
                               std_mm=checks["max_std_mm"], rms_mm=checks["rms_mm"],
                               failed=checks["failed_checks"])
                except (RecoverableFitError, ValueError) as error:
                    row.update(accepted=False, failed=[str(error)])
                yield row


if __name__ == "__main__":
    for directory in sys.argv[1:]:
        for path in sorted(Path(directory).glob("*/sweeps.json")):
            for result in score(path.parent, faults=True):
                print(json.dumps(result, allow_nan=False), flush=True)
