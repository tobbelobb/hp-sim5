"""Reproduce the accepted joint fits and verify paired scoring and measurement counts."""
import json
from pathlib import Path
import sys
import time

import numpy as np

from autocal import autocal as ac
from autocal.design import joint_fit
from autocal.observations import load_observations
from autocal.rough_bootstrap import assess_rough_geometry, bootstrap_state_error
from autocal.tools.anchor_errors import parse_anchor_coordinates
from autocal.tools.imperfect_machine import convention_frame


def audit(folder):
    result = json.loads((folder / "result.json").read_text())
    manifest = json.loads((folder / "sweeps.headless/manifest.json").read_text())
    path = folder / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    actual = sum(len(file.read_text().splitlines()) for file in folder.glob("*.partial-points.jsonl"))
    if not actual:
        actual = sum(json.loads((folder / "journal-counts.json").read_text()).values())
    result["journal_points"] = actual
    result["rejected_paths"] = len(load_observations(path).get("acquisition_rejections", []))
    assert actual >= result["rough_points"] + result["fit_points"]
    truth = json.loads((folder / "truth.json").read_text())
    expected = convention_frame(list(truth.values()))[0]
    if "--joint-sweeps" in result["args"]:
        assert bool(bootstrap_state_error(path)) == (not result["applied"])
        rough, profiles = load_observations(initial), load_observations(path)
        start = time.process_time()
        fit, report = assess_rough_geometry(rough, joint=True)
        assert report["ready"]
        proposals = []
        for line in path.with_suffix(".full_auto_log.jsonl").read_text().splitlines():
            entry = json.loads(line)
            if entry.get("event") != "joint_fit":
                continue
            recorded = entry["checks"]
            prefix = dict(profiles, sweeps=profiles["sweeps"][:recorded["profiled_paths"]])
            plan, checks = joint_fit(rough, prefix, fit["anchors"], precision_mm=1., use_noise_mean=True,
                                     log=lambda _: None, dataset_path=path)
            assert checks["accepted"] == recorded["accepted"]
            if checks["accepted"]:
                assert result["applied"] and result["applied_commands"] == [ac._m669_from_plan(plan)]
                assert ac._m666_from_plan(plan) is None and ac._m666_1_from_plan(plan) is None
                result["checks"] = checks
            else:
                proposals.append(dict(points=recorded["points"], path_mm=recorded["max_path_error_mm"],
                                      std_mm=recorded["max_std_mm"], shift_mm=recorded["max_shift_mm"],
                                      max_mm=float(np.abs(np.asarray(entry["anchors"]) - expected).max())))
        result["prefix_replay_cpu_s"] = time.process_time() - start
        result["unapplied"] = proposals
        assert ("checks" in result) == result["applied"]
    if not result["applied"]:
        assert not manifest.get("applied_parameters")
        return result
    assert result["code"] == 0 and manifest["saved_parameters_permanent"]
    firmware = parse_anchor_coordinates(manifest["firmware_final"]["M669"])
    coordinates = convention_frame([firmware[axis] for axis in truth])[0]
    np.testing.assert_allclose(coordinates - expected, result["anchor_errors_mm"], atol=1e-6)
    return result


if __name__ == "__main__":
    root = Path(sys.argv[1])
    rows = {}
    for batch in sys.argv[2:]:
        for path in sorted((root / batch).glob("*/result.json")):
            if batch == "base1" and path.parent.name.startswith("blind"):
                continue
            row = audit(path.parent)
            print(batch, row["case"], row["journal_points"], row.get("max_mm"), flush=True)
            case = rows.setdefault(row["case"], {})
            for other in case.values():
                for key in ("scene_sha256", "rrf_sha256", "engine_sha256"):
                    assert row[key] == other[key]
            case[batch] = row
    (root / "audit.json").write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")
