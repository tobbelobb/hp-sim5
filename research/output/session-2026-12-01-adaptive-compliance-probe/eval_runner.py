"""Run one paired compliance-probe schedule evaluation in the native headless simulator."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import sys
import time

sys.path.insert(0, str(Path.cwd()))
from autocal import autocal
from autocal.tools.autocal_benchmark import benchmark_metrics
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, ROOT, prepare_benchmark_scene


def _parse_m666_s(m666: str | None) -> float | None:
    if not m666:
        return None
    match = re.search(r"\bS([\d.]+)", m666)
    return float(match.group(1)) if match else None


def _cycle_sim_s(probe: dict) -> float:
    levels = probe.get("levels") or []
    if len(levels) < 2:
        return 0.0
    t0 = levels[0].get("clock_ms")
    t1 = levels[-1].get("clock_ms")
    if t0 is None or t1 is None:
        return 0.0
    return max(0.0, (float(t1) - float(t0)) / 1000.0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("scenario")
    parser.add_argument("schedule", choices=("all", "adaptive"))
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--stiffness-scale", type=float, default=None)
    parser.add_argument("--no-equal-strain", action="store_true")
    args = parser.parse_args()

    args.directory.mkdir(parents=True, exist_ok=True)
    configured_ea_n = 20000.0
    if args.scenario in BENCHMARK_SCENARIOS:
        scenario_cfg = dict(BENCHMARK_SCENARIOS[args.scenario])
        scenario_cfg["seed"] = int(args.seed)
        if args.stiffness_scale is not None:
            scenario_cfg["stiffness_scale"] = float(args.stiffness_scale)
        BENCHMARK_SCENARIOS[args.scenario] = scenario_cfg
        machine, scene, truth = prepare_benchmark_scene(args.scenario, args.directory, ROOT)
        true_ea_n = configured_ea_n * float(scenario_cfg.get("stiffness_scale", 1.0))
    elif args.scenario == "hangprinter_3_ea08":
        scale = 0.8 if args.stiffness_scale is None else float(args.stiffness_scale)
        BENCHMARK_SCENARIOS[args.scenario] = dict(
            base_machine="hangprinter_3",
            seed=int(args.seed),
            stiffness_scale=scale,
        )
        machine, scene, truth = prepare_benchmark_scene(args.scenario, args.directory, ROOT)
        true_ea_n = configured_ea_n * scale
    else:
        machine, scene, truth = args.scenario, None, None
        true_ea_n = configured_ea_n

    if scene is not None:
        os.environ["HP_SIM5_AUTOCAL_SCENE"] = str(scene)

    dataset = args.directory / "sweeps.json"
    command = [
        "--headless-sim",
        "--machine-type", machine,
        "--dataset", str(dataset),
        "--recording-mode", "none",
        "--patience", "8",
        "--compliance-probe-schedule", args.schedule,
    ]
    if args.no_equal_strain:
        command.append("--no-equal-strain")

    started = time.monotonic()
    rc = autocal.main(command)
    wall_s = time.monotonic() - started
    if rc:
        raise SystemExit(rc)

    data = json.loads(dataset.read_text(encoding="utf-8"))
    events = [
        json.loads(line)
        for line in dataset.with_suffix(".full_auto_log.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    summary = next(row for row in events if row.get("event") == "summary")
    decisions = [
        {
            "context": row.get("context"),
            "should_probe": row.get("should_probe"),
            "reason": row.get("reason"),
            "rel_k_std": row.get("rel_k_std"),
            "num_steps": row.get("num_steps"),
            "sensor_anchors": row.get("sensor_anchors"),
        }
        for row in events
        if row.get("event") == "compliance_probe_decision"
    ]
    cycles = [
        p
        for sweep in data.get("sweeps", [])
        for p in (sweep.get("metadata") or {}).get("compliance_probes", [])
    ]
    primary = [p for p in cycles if p.get("phase_role") != "antiphase"]
    companion = [p for p in cycles if p.get("phase_role") == "antiphase"]
    primary_probe_sim_s = sum(_cycle_sim_s(p) for p in primary)
    companion_probe_sim_s = sum(_cycle_sim_s(p) for p in companion)
    positioning_sim_s = sum(
        float((p.get("antiphase_positioning") or {}).get("elapsed_ms", 0.0)) / 1000.0
        for p in primary
    )
    bench = benchmark_metrics(dataset, ROOT, truth_mm=truth)
    result = {
        "scenario": args.scenario,
        "base_machine": machine,
        "seed": int(args.seed),
        "schedule": args.schedule,
        "equal_strain": not bool(args.no_equal_strain),
        "configured_ea_n": configured_ea_n,
        "true_ea_n": true_ea_n,
        "applied_m666_s_n": _parse_m666_s(summary.get("m666")),
        "m666": summary.get("m666"),
        "m669": summary.get("m669"),
        "wall_time_s": wall_s,
        "benchmark": bench,
        "anchor_jackknife_mm": (summary.get("selection") or {}).get("anchor_uncertainty_mm"),
        "measured_stiffness": summary.get("measured_stiffness"),
        "compliance_diagnostics": summary.get("compliance_diagnostics"),
        "primary_cycles": len(primary),
        "companion_cycles": len(companion),
        "primary_probe_sim_s": primary_probe_sim_s,
        "companion_probe_sim_s": companion_probe_sim_s,
        "positioning_sim_s": positioning_sim_s,
        "probe_sim_s": primary_probe_sim_s + companion_probe_sim_s + positioning_sim_s,
        "probe_decisions": decisions,
    }
    out = args.directory / "adaptive-eval-result.json"
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
