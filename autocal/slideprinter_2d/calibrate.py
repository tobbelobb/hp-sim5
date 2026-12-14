#!/usr/bin/env python3
from __future__ import annotations

"""Fit fixed-line ellipses from encoder deltas."""

import argparse
import sys
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Optional, Sequence, Union

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from autocal.anchor_format import _anchor_norms, _format_anchor_stats, _pairwise_anchor_distances
from autocal.dataset_roles import _validate_sweep_roles, normalize_dataset_point_roles
from autocal.json_schema import write_json_file
from autocal.observations import load_observations
from autocal.slideprinter_2d.ellipse_solver import format_anchors_gcode, solve_anchors
from autocal.slideprinter_2d.ellipse_visualization import create_calibration_report
from autocal.theoretical_ellipse import canonicalize_anchor_gauge


def _load_json(path: Path) -> dict:
    return load_observations(path)


def _write_json(path: Path, payload: dict) -> None:
    write_json_file(path, payload, schema="calibration_result")


def _print_solution_summary(method: str, anchors: np.ndarray, *, cost: Optional[float] = None) -> None:
    cost_str = "n/a" if cost is None or not np.isfinite(cost) else f"{float(cost):.6g}"
    print(f"; [{method}] cost={cost_str} {_format_anchor_stats(anchors)}")


def _canonicalize_anchors_for_output(machine_type: str, anchors: np.ndarray) -> np.ndarray:
    anchors_arr = np.asarray(anchors, dtype=float)
    if str(machine_type).strip().lower() != "slideprinter":
        return anchors_arr.copy()
    return canonicalize_anchor_gauge(machine_type, anchors_arr)


def calibrate_elliptical(
    input_path: Union[Path, Dict[str, Any]],
    output_path: Optional[Path] = None,
    num_restarts: int = 8,
    max_iterations: int = 1000,
    method: str = "SLSQP",
    robust_loss: bool = False,
    huber_delta: float = 1.0,
    robust_debug: bool = False,
    pointwise_filtering: bool = True,
    pointwise_global_mad: bool = True,
    sweep_wise_filtering: bool = True,
    sweep_metric: str = "outlier_ratio",
    use_noise_mean: bool = True,
    noise_normalized: bool = True,
    sigma_source: str = "auto",
    verbose: bool = False,
    progress_every: int = 10,
    use_parallel: bool = True,
    generate_report: bool = True,
    pointwise_residual_mode: str = "sampson",
    residuals_csv: Optional[Path] = None,
    report_base_path: Optional[Path] = None,
    initial_guess: Optional[np.ndarray] = None,
) -> Dict[str, Any]:
    if isinstance(input_path, dict):
        dataset = input_path
        input_ref = Path(report_base_path) if report_base_path is not None else None
    else:
        input_ref = Path(input_path)
        dataset = _load_json(input_ref)
    if "fitted_ellipses" in dataset:
        raise ValueError("Input appears to contain stored ellipse fits; provide the raw sweep dataset (deltas only).")

    remapped = normalize_dataset_point_roles(dataset)
    if remapped and verbose:
        print(f"[ellipse] normalized {remapped} reversed points", file=sys.stderr)
    _validate_sweep_roles(dataset)
    if verbose:
        sweeps = dataset.get("sweeps", [])
        print(
            "[ellipse] config:",
            f"machine_type={dataset.get('machine_type', '?')}",
            f"anchors={dataset.get('num_anchors', '?')}",
            f"dims={dataset.get('dimensions', '?')}",
            f"sweeps={len(sweeps) if isinstance(sweeps, list) else '?'}",
            f"optimizer={method} restarts={num_restarts} maxiter={max_iterations} progress_every={progress_every}",
        )

    solution = solve_anchors(
        dataset,
        initial_guess=initial_guess,
        method=method,
        max_iterations=max_iterations,
        num_restarts=num_restarts,
        use_parallel=bool(use_parallel) and not bool(verbose),
        progress_every=int(progress_every),
        pointwise_residual_mode=str(pointwise_residual_mode),
        robust_loss=bool(robust_loss),
        huber_delta=float(huber_delta),
        robust_debug=bool(robust_debug),
        pointwise_filtering=bool(pointwise_filtering),
        pointwise_global_mad=bool(pointwise_global_mad),
        sweep_wise_filtering=bool(sweep_wise_filtering),
        sweep_metric=str(sweep_metric),
        use_noise_mean=bool(use_noise_mean),
        noise_normalized=bool(noise_normalized),
        sigma_source=str(sigma_source),
        residuals_csv=residuals_csv,
        verbose=verbose,
    )
    anchors = solution.get("anchors")
    if anchors is None:
        raise RuntimeError("Solver returned no anchors")

    machine_type = str(dataset.get("machine_type", ""))
    anchors_arr = _canonicalize_anchors_for_output(machine_type, np.asarray(anchors, dtype=float))
    if verbose and machine_type == "slideprinter" and anchors_arr.shape == (3, 2):
        print("[ellipse] note: Slideprinter anchors from sweep-length data are only identifiable up to a global rotation/reflection; output is canonicalized for readability.")

    result_payload: Dict[str, Any] = {
        "input_file": str(input_ref) if input_ref is not None else "<in-memory>",
        "timestamp": datetime.now().isoformat(),
        "machine_type": dataset.get("machine_type", "unknown"),
        "anchors": anchors_arr.tolist(),
        "cost": float(solution.get("cost", float("nan"))),
        "success": bool(solution.get("success", False)),
        "trf_fallback_used": bool(solution.get("trf_fallback_used", False)),
        "solver": solution.get("solver"),
        "optimizer_runs": solution.get("optimizer_runs", []),
        "anchor_norms": _anchor_norms(anchors_arr),
        "pairwise_distances": _pairwise_anchor_distances(anchors_arr),
        "gcode": format_anchors_gcode(anchors_arr, machine_type),
    }
    details = solution.get("details")
    if details is not None:
        if hasattr(details, "__dict__"):
            details_dict = asdict(details)  # type: ignore[arg-type]
            if isinstance(details_dict.get("anchor_estimate"), np.ndarray):
                details_dict["anchor_estimate"] = details_dict["anchor_estimate"].tolist()
            result_payload["details"] = details_dict
        elif isinstance(details, dict):
            result_payload["details"] = details

    if output_path is not None:
        _write_json(output_path, result_payload)
    if generate_report:
        base = output_path or input_ref
        if base is not None:
            create_calibration_report(dataset, result_payload, ellipse_fits=None, output_path=str(base.with_name(base.stem + "_report.png")))
    return result_payload


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Unified calibration for cable-driven robots")
    ep = parser.add_subparsers(dest="command", required=True).add_parser("ellipse", help="Elliptical feature calibration")
    ep.add_argument("input", type=Path, help="Sweep data JSON file (deltas from origin)")
    ep.add_argument("-o", "--output", type=Path, help="Output results JSON")
    ep.add_argument("-r", "--restarts", type=int, default=8)
    ep.add_argument("-i", "--iterations", type=int, default=1000)
    ep.add_argument("--pointwise-residual", choices=["sampson", "euclidean"], default="sampson")
    ep.add_argument("--pointwise-filtering", action=argparse.BooleanOptionalAction, default=True)
    ep.add_argument("--pointwise-global-mad", dest="pointwise_global_mad", action="store_true", default=True)
    ep.add_argument("--pointwise-per-sweep-mad", dest="pointwise_global_mad", action="store_false")
    ep.add_argument("--sweep-wise-filtering", action=argparse.BooleanOptionalAction, default=True)
    ep.add_argument("--sweep-metric", choices=["mad", "median_abs", "outlier_ratio"], default="outlier_ratio")
    ep.add_argument("--sigma-source", choices=["auto", "point", "origin", "min"], default="auto")
    g_len = ep.add_mutually_exclusive_group()
    g_len.add_argument("--use-noise-mean", dest="use_noise_mean", action="store_true", default=True)
    g_len.add_argument("--use-raw-lengths", dest="use_noise_mean", action="store_false")
    ep.add_argument("--progress-every", type=int, default=None)
    ep.add_argument("--optimizer", default="L-BFGS-B")
    g_cost = ep.add_mutually_exclusive_group()
    g_cost.add_argument("--huber-loss", dest="huber_loss", action="store_true", default=False)
    g_cost.add_argument("--raw-squared-cost", dest="huber_loss", action="store_false")
    ep.add_argument("--huber-delta", type=float, default=1.0)
    ep.add_argument("--robust-debug", action="store_true")
    ep.add_argument("--residuals-csv", type=Path, default=None)
    ep.add_argument("-v", "--verbose", action="store_true")
    ep.add_argument("--debug", action="store_true")
    ep.add_argument("--parallel", action=argparse.BooleanOptionalAction, default=True)
    ep.add_argument("--no-report", action="store_true")
    args = parser.parse_args(argv)

    result = calibrate_elliptical(
        args.input,
        args.output,
        num_restarts=int(args.restarts),
        max_iterations=args.iterations,
        method=args.optimizer,
        robust_loss=bool(args.huber_loss),
        huber_delta=float(args.huber_delta),
        robust_debug=bool(args.robust_debug),
        pointwise_filtering=bool(args.pointwise_filtering),
        pointwise_global_mad=bool(args.pointwise_global_mad),
        sweep_wise_filtering=bool(args.sweep_wise_filtering),
        sweep_metric=str(args.sweep_metric),
        use_noise_mean=bool(args.use_noise_mean),
        sigma_source=str(args.sigma_source),
        verbose=bool(args.verbose or args.debug),
        use_parallel=bool(args.parallel),
        progress_every=int(args.progress_every) if args.progress_every is not None else (1 if args.debug else 10),
        pointwise_residual_mode=str(args.pointwise_residual),
        generate_report=not args.no_report,
        residuals_csv=args.residuals_csv,
    )
    print(result["gcode"])
    _print_solution_summary("ellipse", np.asarray(result["anchors"], dtype=float), cost=float(result.get("cost", float("nan"))))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
