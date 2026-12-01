"""One profiled sweep in a controlled HP5r material scene."""
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

from autocal._autocal_common import build_semi_auto_parser
from autocal.compliance_diagnostics import estimate_compliance_diagnostics
from autocal.headless_sim import HeadlessSimulation
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, prepare_benchmark_scene

out, archive = (Path(arg).resolve() for arg in sys.argv[1:3])
elastic_n, hysteresis = map(float, sys.argv[3:]) if len(sys.argv) > 3 else (25000, 0)
out.mkdir(parents=True, exist_ok=True)
scenario = "hangprinter_5_pulley_reduced_hyst_stickslip"
BENCHMARK_SCENARIOS[scenario].update(stiffness_scale=elastic_n / 20000, hysteresis_fraction=hysteresis)
machine, scene, truth = prepare_benchmark_scene(scenario, out)
os.environ["HP_SIM5_AUTOCAL_SCENE"] = str(scene)
dataset = out / "sweeps.json"
args = build_semi_auto_parser().parse_args(["--machine-type", machine, "--dataset", str(dataset)])
args.recording_mode = "none"
collector_args = []
config = json.loads((archive / "sweeps.json").read_text())["config"]["force_tuning"]
with HeadlessSimulation(args, collector_args):
    subprocess.run([
        "node", "autocal/control/cli/collect_sweep_data.mjs",
        "--machineType", machine, "--sweep-config-file", str(archive / "sweeps.equal_strain_1.cfg.txt"),
        "--fixed-targets", "-523.5778316472749,0.0", "--output-file", str(dataset),
        "--solver-iterations", "20", "--firmware", "rrf", "--sim", "--return-to-origin", "--no-auto-tune-force",
        "--force-low", str(config["force_low_n"]),
        "--force-mid", str(config["force_mid_n"]),
        "--force-max", str(config["force_max_n"]),
        "--sensor-force-profile", str(archive / "sweeps.bootstrap_force_1.json"),
        *collector_args,
    ], check=True, timeout=220)
data = json.loads(dataset.read_text())
# Use the firmware's catalog geometry as the estimator seed. Scene truth is used
# only for scoring the material estimate.
firmware = json.loads(dataset.with_suffix(".headless").joinpath("manifest.json").read_text())["firmware_initial"]
from autocal.tools.anchor_errors import anchor_errors
anchors = np.array(anchor_errors(firmware["M669"], firmware["M669"])["reference_mm"])
diagnostics = estimate_compliance_diagnostics(data, anchors)
(out / "material.json").write_text(json.dumps({
    "elastic_truth_n": elastic_n, "hysteresis_truth": hysteresis, "diagnostics": diagnostics,
}, indent=2) + "\n")
