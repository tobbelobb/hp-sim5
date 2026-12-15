#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from autocal._autocal_common import _float_or_none, _unique_path


def _parse_int(value: object) -> int | None:
    try:
        return int(value) if value is not None else None
    except (TypeError, ValueError):
        return None


def _load_rows(csv_path: Path, *, column: str) -> list[dict[str, object]]:
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        return [
            {**row, "_value": val}
            for row in csv.DictReader(f)
            if column in row and (val := _float_or_none(row.get(column))) is not None
        ]


def _sweep_top_values(rows: list[dict[str, object]], *, top_n: int = 2) -> list[float]:
    by_sweep: dict[str, list[float]] = {}
    for row in rows:
        if row.get("sweep_id") is not None and isinstance(row.get("_value"), (int, float)):
            by_sweep.setdefault(str(row["sweep_id"]), []).append(float(row["_value"]))
    k = max(1, int(top_n))
    return [v for vals in by_sweep.values() for v in sorted(vals, reverse=True)[:k]]


def _subsweep_marker_values(rows: list[dict[str, object]], *, sweep_points: int | None) -> dict[str, list[float]]:
    by_sweep: dict[str, dict[int, float]] = {}
    for row in rows:
        sid, idx = row.get("sweep_id"), _parse_int(row.get("point_idx"))
        if sid is not None and idx is not None:
            by_sweep.setdefault(str(sid), {})[idx] = float(row["_value"])
    res: dict[str, list[float]] = {"first_sub1": [], "last_sub1": [], "first_sub2": [], "last_sub2": []}
    for vals in by_sweep.values():
        total = max(vals, default=-1) + 1
        if total <= 0:
            continue
        pts = int(sweep_points) if (sweep_points is not None and sweep_points > 0) else (total // 2 if total % 2 == 0 and total >= 2 else total)
        for key, idx in (("first_sub1", 0), ("last_sub1", pts - 1)):
            if idx in vals:
                res[key].append(vals[idx])
        if pts > 0 and total >= 2 * pts:
            for key, idx in (("first_sub2", pts), ("last_sub2", 2 * pts - 1)):
                if idx in vals:
                    res[key].append(vals[idx])
    return res


def _gamma_fit(values: list[float]) -> tuple[float, float] | None:
    arr = np.asarray(values, dtype=float)
    arr = arr[np.isfinite(arr) & (arr > 0.0)]
    if not arr.size:
        return None
    mean, var = float(np.mean(arr)), float(np.var(arr, ddof=0))
    if mean <= 0.0 or var <= 0.0:
        return None
    k, theta = (mean * mean) / var, var / mean
    return (k, theta) if (np.isfinite(k) and np.isfinite(theta) and k > 0.0 and theta > 0.0) else None


def _gamma_pdf(x: np.ndarray, k: float, theta: float) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    coef = 1.0 / (math.gamma(k) * (theta**k))
    with np.errstate(divide="ignore", invalid="ignore", over="ignore", under="ignore"):
        y = coef * np.power(x, k - 1.0) * np.exp(-x / theta)
    return np.where(np.isfinite(y) & (x > 0.0), y, 0.0)


def _overlay_hist(
    ax: plt.Axes, values: list[float], *, bins: np.ndarray, label: str, color: str,
    linestyle: str = "-", linewidth: float = 1.6, density: bool, total_count: int,
) -> None:
    if not values:
        return
    if density:
        counts, _ = np.histogram(values, bins=bins)
        ax.stairs(counts / ((float(total_count) or 1.0) * np.diff(bins)), bins, fill=False, color=color, linestyle=linestyle, linewidth=linewidth, label=label)
    else:
        ax.hist(values, bins=bins, histtype="step", linewidth=linewidth, color=color, linestyle=linestyle, label=label, density=False)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Plot a residual histogram from CSV output.")
    parser.add_argument("csv_path", type=Path, help="CSV file produced by --residuals-csv")
    parser.add_argument("--column", default="residual_mm", help="Column to plot (default: residual_mm)")
    parser.add_argument("--bins", type=int, default=60, help="Histogram bins (default: 60)")
    parser.add_argument("--max-mm", type=float, default=None, help="Optional max residual to include (mm)")
    parser.add_argument("--sweep-points", type=int, default=None, help="Points per sub-sweep (used to label subsweep endpoints).")
    parser.add_argument("--density", dest="density", action="store_true", help="Plot a density histogram (default).")
    parser.add_argument("--counts", dest="density", action="store_false", help="Plot histogram counts instead of density.")
    parser.add_argument("--highlight", choices=("subsweeps", "first-last", "top2", "both", "none"), default="subsweeps", help="How to highlight per-sweep points in the histogram")
    parser.add_argument("--highlight-points", default=None, help="Comma-separated point_idx values to highlight (optional).")
    parser.add_argument("--gamma-fit", action=argparse.BooleanOptionalAction, default=True, help="Fit and overlay a gamma distribution (default: enabled).")
    parser.add_argument("--output", type=Path, default=None, help="Optional output PNG path")
    parser.set_defaults(density=True)
    args = parser.parse_args(argv)

    rows = _load_rows(args.csv_path, column=args.column)
    if args.max_mm is not None:
        rows = [r for r in rows if float(r.get("_value", 0.0)) <= args.max_mm]
    if not rows:
        raise SystemExit("No residuals to plot.")

    values = [float(r["_value"]) for r in rows]
    bins = np.histogram_bin_edges(values, bins=int(args.bins))
    fig, ax = plt.subplots(figsize=(8.5, 5.0))
    ax.hist(values, bins=bins, color="#4B5563", alpha=0.6, label=f"all points (n={len(values)})", density=bool(args.density))

    if args.highlight in ("subsweeps", "first-last", "both"):
        sub = _subsweep_marker_values(rows, sweep_points=args.sweep_points)
        for key, desc, color in (
            ("first_sub1", "first point subsweep 1", "#D1495B"), ("last_sub1", "last point subsweep 1", "#2E86AB"),
            ("first_sub2", "first point subsweep 2", "#7C3AED"), ("last_sub2", "last point subsweep 2", "#0EA5E9"),
        ):
            _overlay_hist(ax, sub[key], bins=bins, label=f"{desc} (n={len(sub[key])})", color=color, density=bool(args.density), total_count=len(values))
    if args.highlight in ("top2", "both"):
        top2 = _sweep_top_values(rows, top_n=2)
        _overlay_hist(ax, top2, bins=bins, label=f"top-2 residuals per sweep (n={len(top2)})", color="#E17C05", linewidth=1.8, density=bool(args.density), total_count=len(values))
    if args.highlight_points:
        palette = ("#16A34A", "#7C3AED", "#F97316", "#0EA5E9", "#C026D3", "#4B5563")
        pts = [idx for chunk in str(args.highlight_points).split(",") if (idx := _parse_int(chunk.strip())) is not None]
        for i, pidx in enumerate(pts):
            pvals = [float(r["_value"]) for r in rows if _parse_int(r.get("point_idx")) == pidx]
            _overlay_hist(ax, pvals, bins=bins, label=f"point {pidx} per sweep (n={len(pvals)})", color=palette[i % len(palette)], linestyle="--", density=bool(args.density), total_count=len(values))

    gamma = _gamma_fit(values) if args.gamma_fit else None
    if gamma is not None:
        k, theta = gamma
        pos = [v for v in values if v > 0.0]
        max_v = max(pos) if pos else max(values)
        x_min = max(min(pos) * 0.5, max_v * 1e-6, 1e-6) if pos else max_v * 1e-6
        x = np.linspace(max_v * 1e-6 if x_min >= max_v else x_min, max_v, 240)
        y = _gamma_pdf(x, k, theta) * (1.0 if args.density else len(values) * (float(np.mean(np.diff(bins))) if len(bins) > 1 else 1.0))
        ax.plot(x, y, color="#F97316", linewidth=2.0, label=f"gamma fit (k={k:.2f}, theta={theta:.3f} mm)")

    cutoffs = [v for r in rows if (v := _float_or_none(r.get("cutoff_mm"))) is not None]
    if cutoffs:
        arr = np.asarray(cutoffs, dtype=float)
        c_med, c_p10, c_p90 = float(np.median(arr)), float(np.percentile(arr, 10)), float(np.percentile(arr, 90))
        if c_p90 > c_p10:
            ax.axvspan(c_p10, c_p90, color="#10B981", alpha=0.12, label=f"cutoff 10-90% ({c_p10:.4g}-{c_p90:.4g} mm)")
        ax.axvline(c_med, color="#047857", linestyle="-", linewidth=2.0, label=f"cutoff median ({c_med:.4g} mm)")

    ax.set_xlabel("Residual error (mm)" if str(args.column).endswith("_mm") else str(args.column))
    ax.set_ylabel("Density" if args.density else "Count of points")
    ax.set_title(f"Gamma fit (k={gamma[0]:.2f}, theta={gamma[1]:.3f} mm)" if gamma else f"Residual histogram ({args.column})")
    ax.grid(axis="y", alpha=0.25)
    ax.legend(frameon=False, fontsize=9)
    fig.tight_layout()
    if args.output:
        out = _unique_path(args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out, dpi=150)
    else:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
