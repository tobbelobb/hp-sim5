"""Run live HP5r cadence and firmware stiffness comparisons in the native simulator."""

import argparse
import json
import os
from pathlib import Path
import re
import sys
import time

import numpy as np

sys.path.insert(0, str(Path.cwd()))
from autocal import autocal
from autocal.headless_sim import HeadlessSimulation
from autocal.tools.autocal_benchmark import benchmark_metrics
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, ROOT, prepare_benchmark_scene
from autocal.tools.imperfect_machine import convention_frame, rigid_error
from autocal._autocal_common import autocal_solver_iterations, build_semi_auto_parser


MACHINE = "hangprinter_5_pulley_reduced_hyst_stickslip"
TARGETS = [(280, 180, 90), (-330, 210, 230), (-260, -320, 420),
           (340, -240, 190), (0, 0, 440), (390, -10, 290)]


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n")


def gcode(sim, line):
    return sim.request("gcode", line=line)["result"]["reply"]


def position_mm(sim):
    effector, = sim.request("effector")["result"]
    return np.asarray(effector["position"]) * 1000


def evaluate(output, machine, truth, anchors_command, stiffness, line_command=None):
    args = build_semi_auto_parser().parse_args(["--machine-type", machine, "--dataset", str(output)])
    args.recording_mode = "none"
    args.keep_sim_alive = False
    settled = []
    with HeadlessSimulation(args, []) as sim:
        sim.request("payload", payload={"type": "simulation_settings", "closedLoopMotorsEnabled": True,
                                       "solverIterations": autocal_solver_iterations(machine)})
        other_parameters = [field for field in (line_command or "M666").split()[1:] if not field.startswith("S")]
        sim.apply_parameters([anchors_command, " ".join(["M666", *other_parameters, f"S{stiffness:.3f}"])])
        gcode(sim, "G92 X0 Y0 Z0")
        sim.request("advance", seconds=3)
        origin = position_mm(sim)
        true_anchors = np.array(list(truth.values()))
        frame, _ = convention_frame(true_anchors)
        rotation, *_ = np.linalg.lstsq(true_anchors, frame, rcond=None)
        previous = np.zeros(3)
        for history, route in [
            ("forward", TARGETS),
            ("reverse", [(0, 0, 0), *reversed(TARGETS)]),
            ("high-z approach", [(0, 0, 600), TARGETS[0], (0, 0, 600), TARGETS[1]]),
        ]:
            for target in route:
                delta = np.asarray(target) - previous
                distance = float(np.linalg.norm(delta))
                segments = max(1, int(np.ceil(distance / 80)))
                for step in range(1, segments + 1):
                    x, y, z = previous + delta * step / segments
                    gcode(sim, f"G1 X{x:.4f} Y{y:.4f} Z{z:.4f} F3000")
                    gcode(sim, "M400")
                    state = sim.request("advance", seconds=distance / segments / 50 + 0.25)
                    if state["queue_length"]:
                        sim.request("advance", seconds=state["queue_length"] * state["dt_s"] + 0.25)
                sim.request("advance", seconds=1)
                actual = (position_mm(sim) - origin) @ rotation
                settled.append({"history": history, "target_mm": list(target), "actual_mm": actual.tolist(),
                                "error_mm": float(np.linalg.norm(actual - target))})
                previous = np.array(target)
    targets = [row for row in settled if tuple(row["target_mm"]) in TARGETS]
    errors = [row["error_mm"] for row in targets]
    aligned = np.linalg.norm(rigid_error(
        np.array([row["actual_mm"] for row in targets]), np.array([row["target_mm"] for row in targets]),
    ), axis=1)
    return {"stiffness_n": stiffness, "rms_mm": float(np.sqrt(np.mean(np.square(errors)))),
            "max_mm": max(errors), "rigid_aligned_rms_mm": float(np.sqrt(np.mean(aligned**2))),
            "rigid_aligned_max_mm": float(max(aligned)), "samples": settled}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("cadence", choices=["all", "bootstrap-two", "none"])
    parser.add_argument("--elastic-n", type=float, default=18000)
    parser.add_argument("--hysteresis", type=float, default=0.35)
    args = parser.parse_args()
    args.directory.mkdir(parents=True, exist_ok=True)
    benchmark = BENCHMARK_SCENARIOS[MACHINE]
    benchmark.update(stiffness_scale=args.elastic_n / 20000, hysteresis_fraction=args.hysteresis)
    machine, scene, truth = prepare_benchmark_scene(MACHINE, args.directory, ROOT)
    os.environ["HP_SIM5_AUTOCAL_SCENE"] = str(scene)
    dataset = args.directory / "sweeps.json"
    flags = {"all": [], "bootstrap-two": ["--compliance-bootstrap-sweeps", "2"],
             "none": ["--no-compliance-probe"]}[args.cadence]
    command = ["--headless-sim", "--machine-type", machine, "--dataset", str(dataset),
               "--recording-mode", "none", "--patience", "8", *flags]
    started = time.monotonic()
    result = autocal.main(command)
    wall_time = time.monotonic() - started
    if result:
        raise SystemExit(result)
    data = json.loads(dataset.read_text())
    events = [json.loads(line) for line in dataset.with_suffix(".full_auto_log.jsonl").read_text().splitlines()]
    summary = next(row for row in events if row.get("event") == "summary")
    diagnostics = summary.get("compliance_diagnostics")
    cycles = [p for sweep in data["sweeps"] for p in (sweep.get("metadata") or {}).get("compliance_probes", [])]
    primary = [p for p in cycles if p.get("phase_role") != "antiphase"]
    companion = [p for p in cycles if p.get("phase_role") == "antiphase"]
    result = {
        "cadence": args.cadence,
        "true_elastic_n": args.elastic_n, "true_hysteresis": args.hysteresis,
        "wall_time_s": wall_time, "benchmark": benchmark_metrics(dataset, ROOT, truth_mm=truth),
        "stiffness_diagnostics": diagnostics, "primary_cycles": len(primary), "companion_cycles": len(companion),
        "phase_checks": [p.get("phase_levels") for p in primary],
        "primary_probe_sim_s": sum((p["levels"][-1]["clock_ms"] - p["levels"][0]["clock_ms"]) / 1000 for p in primary),
        "companion_probe_sim_s": sum((p["levels"][-1]["clock_ms"] - p["levels"][0]["clock_ms"]) / 1000 for p in companion),
        "positioning_sim_s": sum(p.get("antiphase_positioning", {}).get("elapsed_ms", 0) / 1000 for p in primary),
        "fits": [{k: row[k] for k in ("iteration", "num_sweeps", "anchor_uncertainty_mm", "decision") if k in row}
                 for row in events if "iteration" in row],
        "cartesian": {},
    }
    out = args.directory / "compliance-result.json"
    write_json(out, result)
    applied = re.search(r"\bS([\d.]+)", summary.get("m666") or "")
    alternatives = {"applied": float(applied[1]) if applied else 20000.0, "configured": 20000.0,
                    "oracle_elastic": args.elastic_n}
    if diagnostics and diagnostics["unloading"]:
        alternatives["unloading"] = diagnostics["unloading"]["stiffness_n"]
    for label, stiffness in alternatives.items():
        try:
            result["cartesian"][label] = evaluate(args.directory / f"cartesian-{label}.json", machine, truth,
                                                  summary["m669"], stiffness, summary.get("m666"))
        except Exception as error:
            result["cartesian"][label] = {"error": repr(error)}
        write_json(out, result)


if __name__ == "__main__":
    main()
