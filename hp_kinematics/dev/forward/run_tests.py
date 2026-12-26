#!/usr/bin/env python3
"""
Synthetic dataset test harness for the Hangprinter forward transforms.
Use --klipper to include the installed host solver alongside the three C++ drivers.
"""
from __future__ import annotations

import argparse
import json
import math
import random
import statistics
import subprocess
import sys
import time
from collections import defaultdict
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Dict, Iterable, List, Sequence

ROOT = Path(__file__).resolve().parent
DATASETS = ROOT / "datasets"
BUILD = ROOT / "build"
MAX_ANCHORS = 8  # solver supports up to CubeCorners
GEOMETRY_ORDER = ["HP5", "Slideprinter", "Spidercam", "CubeCorners"]
# Treat solutions with larger error as failures in summary stats.
MAX_SUCCESS_ERR_MM = 10.0


@dataclass
class Sample:
    anchors: List[List[float]]
    motor_deg: List[float]
    gt: List[float]
    geometry: str
    dataset: str
    anchor_set: int
    config: Dict[str, Any] = field(default_factory=dict)
    unsupported: bool = False


@dataclass
class SolverResult:
    ok: bool
    pos: List[float]
    iterations: int
    cost: float
    runtime_ms: float
    unsupported: bool = False


@dataclass
class Stats:
    total: int
    supported: int
    success_rate: float
    mae: float
    med_err: float
    std_err: float
    mean_cost: float
    mean_iters: float
    mean_ms: float
    skipped: int


@dataclass
class SolverSummary:
    overall: Stats
    by_geo: dict[str, Stats]


SOLVERS = {
    "pott": {"path": BUILD / "solver_pott", "supports_no_flex": True},
    "nice": {"path": BUILD / "solver_nice", "supports_no_flex": True},
    "quadratic": {"path": BUILD / "solver_quadratic", "supports_no_flex": True},
}


def load_samples(pattern: str) -> List[Sample]:
    samples: List[Sample] = []
    for path in sorted(DATASETS.glob(pattern)):
        with path.open() as fh:
            for line in fh:
                obj = json.loads(line)
                anchors = obj["anchors"]
                motors = obj["motor_samples"]
                poses = obj["real_xyz"]
                config = obj.get("config_used", {}) or {}
                unsupported = len(anchors) > MAX_ANCHORS
                for pose, motor in zip(poses, motors):
                    samples.append(
                        Sample(
                            anchors=anchors,
                            motor_deg=motor,
                            gt=pose,
                            geometry=obj.get("geometry", path.stem),
                            dataset=obj.get("dataset", path.stem),
                            anchor_set=obj.get("anchor_set", 0),
                            config=config,
                            unsupported=unsupported,
                        )
                    )
    return samples


DEFAULT_CONFIG = {
    "spool_buildup_factor": 0.043003,
    "spool_r_in_origin": [75.0],
    "spool_gear_teeth": 255.0,
    "motor_gear_teeth": 20.0,
    "mechanical_advantage": [2.0, 2.0, 2.0, 2.0, 4.0],
    "lines_per_spool": [1.0],
    "lines_per_axis": [1.0],
    "min_force": 3.0,
    "max_force": 120.0,
    "spring_k_per_unit_length": 20000.0,
    "mover_weight": 2.0,
    "lambda_reg": 1e-3,
    "tol": 1e-3,
    "max_iters_target": 100,
    "g": 9.81,
    "guy_wire_lengths": 0.0,
}


def _broadcast_array(value: Any, count: int, default: Any) -> List[float]:
    if value is None:
        base = default
    else:
        base = value
    if isinstance(base, (list, tuple)):
        arr = list(base)
    else:
        arr = [base]
    if not arr:
        arr = [default] if not isinstance(default, (list, tuple)) else list(default)
    if len(arr) < count:
        arr += [arr[-1]] * (count - len(arr))
    elif len(arr) > count:
        arr = arr[:count]
    return [float(x) for x in arr]


def resolve_config(cfg: Dict[str, Any], count: int) -> dict:
    """Resolve the same per-axis settings for injection and both host interfaces."""
    params = {**DEFAULT_CONFIG, **cfg}
    if cfg.get("spool_r_in_origin") is None:
        params["spool_r_in_origin"] = cfg.get("spool_r")
    for key in ("spool_r_in_origin", "mechanical_advantage", "lines_per_spool",
                "lines_per_axis", "min_force", "max_force", "guy_wire_lengths"):
        params[key] = _broadcast_array(params[key], count, DEFAULT_CONFIG[key])
    for key in ("spool_gear_teeth", "motor_gear_teeth", "spool_buildup_factor"):
        params[key] = float(params[key])
        if not math.isfinite(params[key]) or (key != "spool_buildup_factor" and params[key] <= 0):
            raise ValueError(f"Invalid {key}")
    for key in ("spool_r_in_origin", "mechanical_advantage", "lines_per_spool", "lines_per_axis"):
        if any(not math.isfinite(v) or v <= 0 for v in params[key]):
            raise ValueError(f"Invalid {key}")
    return params


def perturb_ranges(sample: Sample, errors_mm: Sequence[float]) -> Sample:
    """Add signed effector range errors at the measured angles, before motion rounding."""
    if len(errors_mm) != len(sample.motor_deg) or len(sample.motor_deg) != len(sample.anchors):
        raise ValueError("Expected one range error and one motor angle per anchor")
    cfg = resolve_config(sample.config, len(sample.anchors))
    gear = cfg["spool_gear_teeth"] / cfg["motor_gear_teeth"]
    motors = []
    for i, (motor, error) in enumerate(zip(sample.motor_deg, errors_mm)):
        # Invert the change from the current radius. The direct difference
        # of two absolute angles loses precision for very small buildup.
        u = cfg["mechanical_advantage"][i]
        scale = 360 * gear * u / math.tau
        slope = -u * cfg["lines_per_spool"][i] * cfg["spool_buildup_factor"]
        radius = cfg["spool_r_in_origin"][i] + motor * slope / (2 * scale)
        square = radius * radius + error * slope
        if not (radius > 0 and math.isfinite(square) and square >= 0):
            raise ValueError(f"Axis {i} leaves the physical drum branch")
        motors.append(motor + 2 * scale * error / (radius + math.sqrt(square)))
    return replace(sample, motor_deg=motors)


def add_gaussian_noise(samples: Sequence[Sample], sigma_mm: float, rng: random.Random) -> List[Sample]:
    return [perturb_ranges(s, [rng.gauss(0., sigma_mm) for _ in s.motor_deg]) for s in samples]


def add_bias(samples: Sequence[Sample], biases_mm: Sequence[float]) -> List[Sample]:
    if len(biases_mm) == 0:
        raise ValueError("Expected at least one bias")
    return [perturb_ranges(s, [biases_mm[i % len(biases_mm)] for i in range(len(s.motor_deg))])
            for s in samples]


def make_config_header(cfg: Dict[str, Any], num_anchors: int) -> str:
    params = resolve_config(cfg, num_anchors)
    parts = ["CFG", str(num_anchors)]
    parts.extend(f"{params[key]:.9g}" for key in (
        "spool_buildup_factor", "spring_k_per_unit_length", "mover_weight",
        "spool_gear_teeth", "motor_gear_teeth"))
    parts.append("360")  # motor samples are in degrees
    parts.extend(("1" if cfg.get("use_flex", True) else "0",
                  "1" if cfg.get("ignore_gravity") else "0",
                  "1" if cfg.get("ignore_pretension") else "0"))
    parts.extend(f"{params[key]:.9g}" for key in ("lambda_reg", "tol", "max_iters_target", "g"))
    for key in ("spool_r_in_origin", "mechanical_advantage", "lines_per_spool",
                "min_force", "max_force", "guy_wire_lengths", "lines_per_axis"):
        parts.extend(f"{v:.9g}" for v in params[key])
    return " ".join(parts)


def make_input_lines(samples: Sequence[Sample], use_flex: bool) -> tuple[List[str], List[int], int]:
    lines: List[str] = []
    idx_map: List[int] = []
    skipped = 0
    for idx, sample in enumerate(samples):
        if sample.unsupported:
            skipped += 1
            continue
        num = len(sample.anchors)
        motor_str = " ".join(f"{m:.6f}" for m in sample.motor_deg[:num])
        anchor_flat = [coord for anchor in sample.anchors[:num] for coord in anchor]
        anchor_str = " ".join(f"{a:.6f}" for a in anchor_flat)
        lines.append(f"{num} {1 if use_flex else 0} {motor_str} {anchor_str}")
        idx_map.append(idx)
    return lines, idx_map, skipped


def klipper_ffi():
    """Load the same C helper as the installed winch kinematics on explicit request."""
    klippy = ROOT.parents[2] / "klipper/klippy"
    if not (klippy / "chelper/__init__.py").is_file():
        raise FileNotFoundError("Initialize the Klipper submodule to use --klipper")
    sys.path.insert(0, str(klippy))
    try:
        import chelper
        return chelper.get_ffi()
    finally:
        sys.path.pop(0)


def klipper_inputs(ffi, lib, sample: Sample, use_flex: bool):
    """Prepare a fresh, stateless comparison for point anchors and one line per drum."""
    n = len(sample.anchors)
    cfg = resolve_config(sample.config, n)
    if any(v != 1 for v in cfg["lines_per_spool"]):
        raise ValueError("Klipper supports one wound line per drum")
    if not 1 <= n <= MAX_ANCHORS:
        raise ValueError(f"Expected 1 to {MAX_ANCHORS} anchors")
    if len(sample.motor_deg) != n or any(len(anchor) != 3 for anchor in sample.anchors):
        raise ValueError("Expected one angle and one XYZ position per anchor")

    def integers(name):
        values = cfg[name]
        if any(not v.is_integer() for v in values):
            raise ValueError(f"Klipper requires integer {name}")
        return ffi.new("int[]", list(map(int, values)))

    wf = lib.winch_flex_alloc()
    if wf == ffi.NULL:
        raise MemoryError("Could not allocate the Klipper winch state")
    wf = ffi.gc(wf, lib.winch_flex_free)
    anchors = ffi.new("double[]", [v for a in sample.anchors for v in a])
    lib.winch_flex_configure(
        wf, n, anchors, ffi.new("double[]", 3 * n),
        cfg["spool_buildup_factor"], cfg["mover_weight"], cfg["spring_k_per_unit_length"],
        ffi.new("double[]", cfg["min_force"]), ffi.new("double[]", cfg["max_force"]),
        ffi.new("double[]", cfg["guy_wire_lengths"]), 1,  # bounded QP
        int(cfg.get("ignore_gravity", False)), int(cfg.get("ignore_pretension", False)),
        integers("mechanical_advantage"), integers("lines_per_axis"), 0., 0)
    lib.winch_flex_set_enabled(wf, int(use_flex))
    degrees_per_drum_turn = 360 * cfg["spool_gear_teeth"] / cfg["motor_gear_teeth"]
    motor_mm = ffi.new("double[]", n)
    for i, angle in enumerate(sample.motor_deg):
        distance = math.tau * cfg["spool_r_in_origin"][i] / cfg["mechanical_advantage"][i]
        lib.winch_flex_set_spool_params(wf, i, distance, degrees_per_drum_turn)
        motor_mm[i] = angle * distance / degrees_per_drum_turn
    return wf, motor_mm


def run_klipper(samples: Sequence[Sample], use_flex: bool) -> List[SolverResult]:
    ffi, lib = klipper_ffi()
    results = []
    for sample in samples:
        if sample.unsupported:
            results.append(SolverResult(False, [0.] * 3, 0, 0., 0., unsupported=True))
            continue
        wf, motor_mm = klipper_inputs(ffi, lib, sample, use_flex)
        pos, cost, iters = ffi.new("double[3]"), ffi.new("double *"), ffi.new("int *")
        start = time.perf_counter()
        ok = lib.winch_forward_solve(wf, motor_mm, ffi.NULL, 1e-3, 1e-3, 3, 30, pos, cost, iters)
        elapsed_ms = (time.perf_counter() - start) * 1000
        results.append(SolverResult(bool(ok), list(pos), iters[0], cost[0], elapsed_ms))
    return results


def run_solver(samples: Sequence[Sample], solver_key: str, use_flex: bool) -> List[SolverResult]:
    if solver_key == "klipper":
        return run_klipper(samples, use_flex)
    solver = SOLVERS[solver_key]
    exe = solver["path"]
    if not exe.exists():
        raise FileNotFoundError(f"Solver binary missing: {exe}")

    grouped: Dict[str, List[int]] = defaultdict(list)
    for idx, sample in enumerate(samples):
        header = make_config_header(dict(sample.config, use_flex=use_flex), len(sample.anchors))
        grouped[header].append(idx)

    results = [
        SolverResult(ok=False, pos=[0.0, 0.0, 0.0], iterations=0, cost=0.0, runtime_ms=0.0, unsupported=s.unsupported)
        for s in samples
    ]

    for header, indices in grouped.items():
        subset = [samples[i] for i in indices]
        lines, idx_map, _ = make_input_lines(subset, use_flex)
        if not lines:
            continue
        payload = [header] + lines
        proc = subprocess.run(
            [str(exe)],
            input="\n".join(payload) + "\n",
            text=True,
            capture_output=True,
            check=True,
        )
        output_lines = [l for l in proc.stdout.splitlines() if l.strip()]
        if len(output_lines) != len(idx_map):
            raise RuntimeError(f"{solver_key} returned {len(output_lines)} lines for {len(idx_map)} samples (header {header})")

        for raw, subset_idx in zip(output_lines, idx_map):
            parts = raw.strip().split()
            if len(parts) != 7 or parts[0] not in ("ok", "fail"):
                raise RuntimeError(f"{solver_key} produced a malformed result: {raw!r}")
            status, x, y, z, iters, cost, runtime = parts
            ok = status == "ok"
            sample_idx = indices[subset_idx]
            results[sample_idx] = SolverResult(
                ok=ok,
                pos=[float(x), float(y), float(z)],
                iterations=int(float(iters)),
                cost=float(cost),
                runtime_ms=float(runtime),
                unsupported=False,
            )
    return results


def summarise(samples: Sequence[Sample], results: Sequence[SolverResult]) -> SolverSummary:
    records_by_geo: dict[str, list[tuple[bool, float | None, float, int, float]]] = defaultdict(list)
    skipped_by_geo: dict[str, int] = defaultdict(int)
    skipped_total = 0

    for sample, res in zip(samples, results):
        geo = sample.geometry
        if res.unsupported or sample.unsupported:
            skipped_total += 1
            skipped_by_geo[geo] += 1
            continue

        err = None
        if res.ok:
            dx = res.pos[0] - sample.gt[0]
            dy = res.pos[1] - sample.gt[1]
            dz = res.pos[2] - sample.gt[2]
            err = math.sqrt(dx * dx + dy * dy + dz * dz)

        ok = res.ok
        if res.ok and err is not None and err > MAX_SUCCESS_ERR_MM:
            ok = False
            err = None

        records_by_geo[geo].append((ok, err, res.cost, res.iterations, res.runtime_ms))

    def build_stats(records: list[tuple[bool, float | None, float, int, float]], skipped: int) -> Stats:
        supported = len(records)
        success = sum(1 for r in records if r[0])
        errs = [r[1] for r in records if r[0] and r[1] is not None]
        costs = [r[2] for r in records if r[0]]
        iters = [r[3] for r in records if r[0]]
        runtimes = [r[4] for r in records if r[0]]
        return Stats(
            total=supported + skipped,
            supported=supported,
            success_rate=(success / supported) * 100 if supported else 0.0,
            mae=statistics.mean(errs) if errs else float("nan"),
            med_err=statistics.median(errs) if errs else float("nan"),
            std_err=statistics.pstdev(errs) if errs else float("nan"),
            mean_cost=statistics.mean(costs) if costs else float("nan"),
            mean_iters=statistics.mean(iters) if iters else float("nan"),
            mean_ms=statistics.mean(runtimes) if runtimes else float("nan"),
            skipped=skipped,
        )

    overall_records: list[tuple[bool, float | None, float, int, float]] = []
    for recs in records_by_geo.values():
        overall_records.extend(recs)

    overall = build_stats(overall_records, skipped_total)
    by_geo = {geo: build_stats(recs, skipped_by_geo.get(geo, 0)) for geo, recs in records_by_geo.items()}
    return SolverSummary(overall=overall, by_geo=by_geo)


def print_summary(title: str, summaries: dict):
    print(f"\n{title}")
    for solver, stats in summaries.items():
        overall = stats.overall
        geo_cols = []
        for geo in GEOMETRY_ORDER:
            if geo in stats.by_geo:
                g = stats.by_geo[geo]
                geo_cols.append(f"{geo} {g.success_rate:.1f}%/{g.mae:.3f}mm/±{g.std_err:.3f}mm")
        geo_suffix = f" | {' | '.join(geo_cols)}" if geo_cols else ""
        print(
            f"- {solver:10s} success {overall.success_rate:.1f}% | mae {overall.mae:.3f} mm | "
            f"median {overall.med_err:.3f} mm | iters {overall.mean_iters:.1f} | "
            f"cost {overall.mean_cost:.2e} | {overall.mean_ms:.3f} ms/solve "
            f"(unsupported {overall.skipped}){geo_suffix}"
        )


def run_suite(name: str, sample_patterns: Iterable[str], use_flex: bool = True, samples: List[Sample] | None = None) -> dict:
    if samples is None:
        combined: List[Sample] = []
        for pat in sample_patterns:
            combined.extend(load_samples(pat))
        samples = combined
    summaries = {}
    for solver in SOLVERS:
        results = run_solver(samples, solver, use_flex=use_flex)
        summaries[solver + (" (noflex)" if not use_flex and SOLVERS[solver]["supports_no_flex"] else "")] = summarise(samples, results)
    print_summary(name, summaries)
    return summaries


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--klipper", action="store_true", help="include the pinned Klipper winch helper")
    parser.add_argument("--dataset", metavar="PATTERN", help="compare only matching JSONL files once")
    args = parser.parse_args()
    if args.klipper:
        SOLVERS["klipper"] = {"supports_no_flex": True}
    if args.dataset:
        samples = load_samples(args.dataset)
        if not samples:
            parser.error(f"No samples matching {args.dataset!r}")
        run_suite(args.dataset, [], samples=samples)
        return 0
    rng = random.Random(42)
    baseline_patterns = [
        "clean_baseline_*.jsonl",
        "larger_baseline_*.jsonl",
        "near_singularities_*.jsonl",
        "at_singularities_*.jsonl",
        "outside_singularities_*.jsonl",
        "systematic_bias_*.jsonl",
    ]

    for pat in baseline_patterns:
        run_suite(f"Dataset {pat}", [pat])

    noise_levels = [1.0, 3.0, 5.0]
    clean_samples = load_samples("clean_baseline_*.jsonl")
    for sigma in noise_levels:
        noisy = add_gaussian_noise(clean_samples, sigma_mm=sigma, rng=rng)
        run_suite(f"Range noise σ={sigma} mm", [], samples=noisy)

    bias_pattern = [5.0, -5.0, 2.5, -2.5, 0.0]
    biased = add_bias(clean_samples, bias_pattern)
    run_suite("Range bias (+/-5 mm)", [], samples=biased)

    # Compare every solver with flex enabled/disabled.
    flex_summaries = {}
    for use_flex in (True, False):
        summaries = {}
        for solver in SOLVERS:
            if not use_flex and not SOLVERS[solver]["supports_no_flex"]:
                continue
            results = run_solver(clean_samples, solver, use_flex=use_flex)
            label = solver if use_flex or solver != "pott" else f"{solver} (noflex)"
            summaries[label] = summarise(clean_samples, results)
        print_summary(f"Flex toggle (clean baseline, use_flex={use_flex})", summaries)
        flex_summaries.update(summaries)

    # Performance microbench: mix of clean + larger
    perf_samples = load_samples("clean_baseline_*.jsonl") + load_samples("larger_baseline_*.jsonl")
    perf_samples = perf_samples[:1000]
    perf_summaries = {}
    for solver in SOLVERS:
        results = run_solver(perf_samples, solver, use_flex=True)
        perf_summaries[solver] = summarise(perf_samples, results)
    print_summary("Performance microbench (<=1000 samples)", perf_summaries)

    return 0


if __name__ == "__main__":
    sys.exit(main())
