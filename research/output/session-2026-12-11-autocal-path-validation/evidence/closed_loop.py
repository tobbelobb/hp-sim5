"""Run independent, prebuilt headless one-click calibrations and score firmware readback."""
import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from autocal._autocal_common import catalogued_machine
from autocal.tools.autocal_benchmark import benchmark_metrics
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, prepare_benchmark_scene, run_autocal

FIRST_VARIATIONS = [("held3", "hangprinter_3", 17), ("held4", "hangprinter_4", 29),
                    ("held5r", "hangprinter_5_pulley_reduced", 53)]
SECOND_VARIATIONS = [("fresh3", "hangprinter_3", 103), ("fresh4", "hangprinter_4", 107),
                     ("fresh5r", "hangprinter_5_pulley_reduced", 109)]
for name, machine, seed in FIRST_VARIATIONS:
    BENCHMARK_SCENARIOS[name] = dict(base_machine=machine, seed=seed, friction_scale=2.5,
                                    hysteresis_fraction=0.22, hysteresis_recovery_s=60., stiction_speed=0.18)
for name, machine, seed in SECOND_VARIATIONS:
    BENCHMARK_SCENARIOS[name] = dict(base_machine=machine, seed=seed, friction_scale=3.0, cogging_scale=1.4,
                                    hysteresis_fraction=0.28, hysteresis_recovery_s=75., stiction_speed=0.20)

BENCHMARK_SCENARIOS["confirm5r"] = dict(base_machine="hangprinter_5_pulley_reduced", seed=127,
                                       friction_scale=1.65, cogging_scale=1.25, bearing_friction=0.001,
                                       hysteresis_fraction=0.15, hysteresis_recovery_s=45., stiction_speed=0.15)


def run(case, output):
    repo = Path.cwd()
    directory = (output / case).resolve()
    directory.mkdir(parents=True, exist_ok=False)
    machine, scene, truth = prepare_benchmark_scene(case, directory, repo)
    dataset = directory / "sweeps.json"
    code = run_autocal(machine, dataset, repo, directory / "autocal.log", 2400, scene=scene, prebuilt=True)
    manifest_path = dataset.with_suffix(".headless") / "manifest.json"
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    applied = bool(manifest.get("saved_parameters_permanent") and (manifest.get("firmware_final") or {}).get("M669")
                   and any(cmd.startswith("M669 ") for cmd in manifest.get("applied_parameters", [])))
    row = dict(case=case, code=code, applied=applied, normal_completion=bool(manifest.get("normal_completion")),
               reason=manifest.get("stop_reason"), sim_s=manifest.get("simulated_s"))
    if applied:
        row.update(benchmark_metrics(dataset, repo, truth_mm=truth, scene=scene or repo / catalogued_machine(machine)["scene"]))
    (directory / "result.json").write_text(json.dumps(row, indent=2) + "\n")
    print(case, code, applied, row.get("accuracy_mm"), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("cases", nargs="+")
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    with ThreadPoolExecutor(max_workers=args.jobs) as executor:
        list(executor.map(lambda c: run(c, args.output), args.cases))
