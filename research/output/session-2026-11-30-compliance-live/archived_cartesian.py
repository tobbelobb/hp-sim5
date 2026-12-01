"""Compare firmware stiffness by replaying short Cartesian legs with fixed fitted geometry."""
import json
import os
from pathlib import Path
import sys

import experiment as trial

out, archive = map(Path, sys.argv[1:3])
if len(sys.argv) > 3:
    import autocal.headless_sim as headless
    headless.RRF_SIM_BINARY = Path(sys.argv[3]).resolve()
out = out.resolve()
out.mkdir(parents=True, exist_ok=True)
machine, scene, truth = trial.prepare_benchmark_scene(trial.MACHINE, out)
os.environ["HP_SIM5_AUTOCAL_SCENE"] = str(scene)
trial.TARGETS = [(160, 70, 100), (-130, 115, 190), (-125, -180, 300)]
rows = [json.loads(line) for line in (archive / "sweeps.full_auto_log.jsonl").read_text().splitlines()]
summary = next(row for row in rows if row.get("event") == "summary")
diagnostics = json.loads((Path(__file__).parent / "impaired-archive-diagnostics.json").read_text())
line_command = summary.get("m666") or "M666"
if os.environ.get("HP_SIM5_EXPERIMENT_FLEX"):
    line_command += " " + os.environ["HP_SIM5_EXPERIMENT_FLEX"]
results = {}
for key, stiffness in [
    ("loading", summary["measured_stiffness"]["stiffness_n"]),
    ("unloading", diagnostics["unloading"]["stiffness_n"]),
    ("configured", 20000),
    ("oracle_elastic", 18000),
]:
    results[key] = trial.evaluate(out / f"{key}.json", machine, truth, summary["m669"],
                                  stiffness, line_command)
    print(key, {k: v for k, v in results[key].items() if k != "samples"}, flush=True)
    (out / "cartesian.json").write_text(json.dumps(results, indent=2) + "\n")
