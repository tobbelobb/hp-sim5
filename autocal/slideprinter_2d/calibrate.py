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

from autocal.dataset_roles import _validate_sweep_roles, normalize_dataset_point_roles
from autocal.slideprinter_2d.ellipse_solver import format_anchors_gcode, solve_anchors
from autocal.slideprinter_2d.ellipse_visualization import create_calibration_report
from autocal.json_schema import write_json_file
from autocal.observations import load_observations
from autocal.anchor_format import _anchor_norms, _pairwise_anchor_distances, _format_anchor_stats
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
    input_ref: Optional[Path] = None
    if isinstance(input_path, dict):
        dataset = input_path
        if report_base_path is not None:
            input_ref = Path(report_base_path)
    else:
        input_ref = Path(input_path)
        dataset = _load_json(input_ref)
    if "fitted_ellipses" in dataset:
        raise ValueError(
            "Input appears to contain stored ellipse fits; provide the raw sweep dataset (deltas only)."
        )

    remapped_points = normalize_dataset_point_roles(dataset)
    if remapped_points and verbose:
        print(f"[ellipse] normalized {remapped_points} reversed points", file=sys.stderr)
    _validate_sweep_roles(dataset)
    if verbose:
        sweeps = dataset.get("sweeps", [])
        print(
            "[ellipse] config:",
            f"machine_type={dataset.get('machine_type','?')}",
            f"anchors={dataset.get('num_anchors','?')}",
            f"dims={dataset.get('dimensions','?')}",
            f"sweeps={len(sweeps) if isinstance(sweeps, list) else '?'}",
            f"optimizer={method}",
            f"restarts={num_restarts}",
            f"maxiter={max_iterations}",
            f"progress_every={progress_every}",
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

    anchors_arr = _canonicalize_anchors_for_output(str(dataset.get("machine_type", "")), np.asarray(anchors, dtype=float))
    if verbose and str(dataset.get("machine_type", "")) == "slideprinter" and anchors_arr.shape == (3, 2):
        print(
            "[ellipse] note: Slideprinter anchors from sweep-length data are only identifiable up to a global "
            "rotation/reflection; output is canonicalized for readability."
        )
    gcode = format_anchors_gcode(anchors_arr, dataset.get("machine_type", ""))

    result_payload: Dict[str, Any] = {
        "input_file": (str(input_ref) if input_ref is not None else "<in-memory>"),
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
        "gcode": gcode,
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
        report_path = None
        if output_path is not None:
            report_path = output_path.with_name(output_path.stem + "_report.png")
        elif input_ref is not None:
            report_path = input_ref.with_name(input_ref.stem + "_report.png")
        if report_path is not None:
            create_calibration_report(dataset, result_payload, ellipse_fits=None, output_path=str(report_path))

    return result_payload


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Unified calibration for cable-driven robots")
    subparsers = parser.add_subparsers(dest="command", required=True)

    ellipse_parser = subparsers.add_parser("ellipse", help="Elliptical feature calibration")
    ellipse_parser.add_argument("input", type=Path, help="Sweep data JSON file (deltas from origin)")
    ellipse_parser.add_argument("-o", "--output", type=Path, help="Output results JSON")
    ellipse_parser.add_argument("-r", "--restarts", type=int, default=8, help="Number of optimization restarts")
    ellipse_parser.add_argument("-i", "--iterations", type=int, default=1000, help="Max iterations per restart")
    ellipse_parser.add_argument(
        "--pointwise-residual",
        choices=["sampson", "euclidean"],
        default="sampson",
        help="Pointwise residual metric (default: sampson).",
    )
    ellipse_parser.add_argument(
        "--pointwise-filtering",
        dest="pointwise_filtering",
        action="store_true",
        help="Enable GNC-IRLS style pointwise filtering (default).",
    )
    ellipse_parser.add_argument(
        "--no-pointwise-filtering",
        dest="pointwise_filtering",
        action="store_false",
        help="Disable pointwise filtering.",
    )
    ellipse_parser.add_argument(
        "--pointwise-global-mad",
        dest="pointwise_global_mad",
        action="store_true",
        help="Use a single global MAD scale for pointwise filtering (default).",
    )
    ellipse_parser.add_argument(
        "--pointwise-per-sweep-mad",
        dest="pointwise_global_mad",
        action="store_false",
        help="Use a per-sweep MAD scale for pointwise filtering.",
    )
    ellipse_parser.add_argument(
        "--sweep-wise-filtering",
        dest="sweep_wise_filtering",
        action="store_true",
        help="Enable sweep-wise outlier rejection (default).",
    )
    ellipse_parser.add_argument(
        "--no-sweep-wise-filtering",
        dest="sweep_wise_filtering",
        action="store_false",
        help="Disable sweep-wise outlier rejection.",
    )
    ellipse_parser.add_argument(
        "--sweep-metric",
        choices=["mad", "median_abs", "outlier_ratio"],
        default="outlier_ratio",
        help="Per-sweep metric used by sweep-wise filtering (default: mad).",
    )
    ellipse_parser.add_argument(
        "--sigma-source",
        choices=["auto", "point", "origin", "min"],
        default="auto",
        help="Sigma source for normalization: per-point, origin, or fallback min (default: auto).",
    )
    ellipse_lengths_group = ellipse_parser.add_mutually_exclusive_group()
    ellipse_lengths_group.add_argument(
        "--use-noise-mean",
        dest="use_noise_mean",
        action="store_true",
        help="Use encoder noise mean lengths when available (default).",
    )
    ellipse_lengths_group.add_argument(
        "--use-raw-lengths",
        dest="use_noise_mean",
        action="store_false",
        help="Use raw l_drive/l_sensor lengths (disable noise-mean datapoints).",
    )
    ellipse_parser.add_argument(
        "--progress-every",
        type=int,
        default=None,
        help="When verbose/debug, print progress every N iterations (default: 1 for --debug, 10 for --verbose).",
    )
    ellipse_parser.set_defaults(
        pointwise_filtering=True,
        pointwise_global_mad=True,
        sweep_wise_filtering=True,
        use_noise_mean=True,
    )
    ellipse_parser.add_argument(
        "--optimizer",
        default="L-BFGS-B",
        help="Optimizer method (default: L-BFGS-B)",
    )
    ellipse_cost_group = ellipse_parser.add_mutually_exclusive_group()
    ellipse_cost_group.add_argument(
        "--huber-loss",
        dest="huber_loss",
        action="store_true",
        help="Use a pseudo-Huber loss to reduce the influence of outlier sweeps.",
    )
    ellipse_cost_group.add_argument(
        "--raw-squared-cost",
        dest="huber_loss",
        action="store_false",
        help="Use the legacy raw squared-cost aggregation (default).",
    )
    ellipse_parser.set_defaults(huber_loss=False)
    ellipse_parser.add_argument(
        "--huber-delta",
        type=float,
        default=1.0,
        help="Pseudo-Huber delta for ellipse cost (dimensionless, used with --huber-loss).",
    )
    ellipse_parser.add_argument(
        "--robust-debug",
        action="store_true",
        help="Print diagnostics for robustness filtering.",
    )
    ellipse_parser.add_argument(
        "--residuals-csv",
        type=Path,
        default=None,
        help="Write pointwise residuals (approx mm) to CSV after the final GNC stage.",
    )
    ellipse_parser.add_argument("-v", "--verbose", action="store_true")
    ellipse_parser.add_argument("--debug", action="store_true", help="Alias for --verbose.")
    ellipse_parallel_group = ellipse_parser.add_mutually_exclusive_group()
    ellipse_parallel_group.add_argument(
        "--parallel",
        dest="parallel",
        action="store_true",
        help="Run restarts in parallel processes (default).",
    )
    ellipse_parallel_group.add_argument(
        "--no-parallel",
        dest="parallel",
        action="store_false",
        help="Run restarts sequentially (useful for debugging).",
    )
    ellipse_parser.set_defaults(parallel=True)
    ellipse_parser.add_argument("--no-report", action="store_true", help="Skip report generation")
    args = parser.parse_args(argv)

    if args.command == "ellipse":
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
            progress_every=(
                int(args.progress_every)
                if args.progress_every is not None
                else (1 if bool(args.debug) else 10)
            ),
            pointwise_residual_mode=str(args.pointwise_residual),
            generate_report=not args.no_report,
            residuals_csv=args.residuals_csv,
        )
        print(result["gcode"])
        _print_solution_summary("ellipse", np.asarray(result["anchors"], dtype=float), cost=float(result.get("cost", float("nan"))))
        return 0

if __name__ == "__main__":
    raise SystemExit(main())
