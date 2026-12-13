"""Recompute accuracy and split differences from complete paired recordings."""
from pathlib import Path
import json
import sys
import math

from autocal.tools.autocal_benchmark import benchmark_metrics


def score(path):
    def read(name):
        return json.loads((path / name).read_text())

    result = read("result.json")
    manifest = read("sweeps.headless/manifest.json")
    assert result["machine_s"] == manifest["simulated_s"]
    assert bool(result["applied"]) == bool(manifest.get("saved_parameters_permanent"))
    row = {key: result[key] for key in ("case", "args", "applied", "code", "machine_s", "rough_sweeps",
                                        "fit_sweeps", "scene_sha256", "rrf_sha256", "engine_sha256")}
    row["batch"] = path.parent.name
    if row["applied"]:
        assert result["code"] == 0 and manifest["normal_completion"]
        assert result["stop"] == "joint-validation"
        metrics = benchmark_metrics(path / "sweeps.json", Path.cwd(), truth_mm=read("truth.json"))
        assert metrics["sweep_strategy"] == "joint"
        assert math.isclose(result["max_mm"], metrics["accuracy_mm"], abs_tol=1e-6)
        row.update(max_mm=metrics["accuracy_mm"], split_mm=metrics["precision_mm"], points=metrics["points"])
    else:
        assert result["code"] != 0 and not manifest.get("applied_parameters")
    return row


if __name__ == "__main__":
    for directory in sys.argv[1:]:
        for result in sorted(Path(directory).glob("*/result.json")):
            print(json.dumps(score(result.parent), allow_nan=False), flush=True)
