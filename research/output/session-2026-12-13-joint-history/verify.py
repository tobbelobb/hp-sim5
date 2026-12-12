"""Audit each saved command, firmware readback and decision on the new recordings."""
import json
from pathlib import Path
import sys
import time

import numpy as np

from autocal import autocal as ac
from autocal.closure_fit import RecoverableFitError
from autocal.design import joint_fit
from autocal.observations import load_observations
from autocal.rough_bootstrap import assess_rough_geometry, bootstrap_state_error
from autocal.tools.anchor_errors import parse_anchor_coordinates
from autocal.tools.imperfect_machine import convention_frame


def audit(folder):
    def read(name):
        return json.loads((folder / name).read_text())

    result = read("result.json")
    result["batch"] = folder.parent.name
    truth = read("truth.json")
    expected = convention_frame(list(truth.values()))[0]
    manifest = read("sweeps.headless/manifest.json")
    if result["applied"]:
        assert result["code"] == 0 and manifest["saved_parameters_permanent"]
        firmware = parse_anchor_coordinates(manifest["firmware_final"]["M669"])
        fitted = convention_frame([firmware[axis] for axis in truth])[0]
        np.testing.assert_allclose(fitted - expected, result["anchor_errors_mm"], atol=1e-6)
        np.testing.assert_allclose(np.max(abs(fitted - expected)), result["max_mm"])
    else:
        assert not manifest.get("applied_parameters")
    if (folder / "journal-counts.json").exists():
        result["poses"] = sum(read("journal-counts.json").values())
    else:
        result["poses"] = sum(len(file.read_text().splitlines()) for file in folder.glob("*.partial-points.jsonl"))
    assert result["poses"] >= result["rough_points"] + result["fit_points"]
    if result["batch"] in ("original", "prior"):
        return result

    start = time.process_time()
    path = folder / "sweeps.json"
    assert bool(bootstrap_state_error(path)) == (not result["applied"])
    rough = load_observations(folder / "sweeps.rough_bootstrap.json")
    profiles = load_observations(path)
    seed, report = assess_rough_geometry(rough, joint=True)
    assert report["ready"]
    decisions = []
    for count in range(3, len(profiles["sweeps"]) + 1):
        prefix = dict(profiles, sweeps=profiles["sweeps"][:count])
        try:
            plan, checks = joint_fit(rough, prefix, seed["anchors"], precision_mm=1., use_noise_mean=True,
                                     log=lambda _: None, dataset_path=path)
        except RecoverableFitError as error:
            decisions.append(dict(accepted=False, failure=str(error)))
            continue
        decisions.append(checks)
        if checks["accepted"]:
            assert ac._m666_from_plan(plan) is None and ac._m666_1_from_plan(plan) is None
            checks["command"] = ac._m669_from_plan(plan)
            break
    accepted = bool(decisions and decisions[-1]["accepted"])
    matches = accepted == result["applied"]
    if accepted:
        matches &= (decisions[-1]["profiled_paths"] == len(profiles["sweeps"]) and
                    [decisions[-1]["command"]] == result.get("applied_commands"))
    result.update(replay_cpu_s=time.process_time() - start, decisions=decisions, matches=matches)
    return result


if __name__ == "__main__":
    for directory in sys.argv[1:]:
        for path in sorted(Path(directory).glob("*/result.json")):
            print(json.dumps(audit(path.parent), allow_nan=False), flush=True)
