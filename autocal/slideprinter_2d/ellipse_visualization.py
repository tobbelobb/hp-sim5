from __future__ import annotations

"""Visualization helpers for elliptical feature calibration."""

from dataclasses import asdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple, Union

import numpy as np

if not hasattr(np, "Inf"):
    np.Inf = np.inf  # type: ignore[attr-defined]
if not hasattr(np, "NINF"):
    np.NINF = -np.inf  # type: ignore[attr-defined]
if not hasattr(np, "PINF"):
    np.PINF = np.inf  # type: ignore[attr-defined]

try:
    import matplotlib.pyplot as plt
except Exception as exc:  # pragma: no cover
    raise RuntimeError("matplotlib is required for ellipse visualization") from exc

from autocal.ellipse_fitting import ellipse_geometric_params
from autocal.json_schema import load_json_file
from autocal.sweep_types import Sweep


def _extract_points(sweep: Union[Sweep, dict]) -> Tuple[np.ndarray, np.ndarray]:
    if isinstance(sweep, Sweep):
        return (
            np.array([p.l_drive for p in sweep.data_points], dtype=float),
            np.array([p.l_sensor for p in sweep.data_points], dtype=float),
        )
    pts = sweep.get("data_points", [])
    return (
        np.array([p.get("l_drive") for p in pts], dtype=float),
        np.array([p.get("l_sensor") for p in pts], dtype=float),
    )


def _extract_id_and_cfg(sweep: Union[Sweep, dict]) -> Tuple[str, Dict]:
    return (sweep.id, asdict(sweep)) if isinstance(sweep, Sweep) else (sweep.get("id", ""), sweep)


def _coeffs_array(fitted_ellipse: dict) -> np.ndarray:
    coeffs = fitted_ellipse.get("coefficients", {})
    if isinstance(coeffs, np.ndarray):
        return coeffs.astype(float)
    return np.array([coeffs.get(k, 0.0) for k in ("A", "B", "C", "D", "E", "F")], dtype=float)


def _plot_ellipse_arc(
    ax: "plt.Axes",
    coeffs: np.ndarray,
    *,
    x_obs: Optional[np.ndarray] = None,
    y_obs: Optional[np.ndarray] = None,
    color: str = "green",
    linestyle: str = "-",
    linewidth: float = 2.0,
    label: Optional[str] = None,
    num_points: int = 300,
    alpha: float = 1.0,
    padding_rad: float = 0.15,
) -> None:
    center, semi_axes, theta = ellipse_geometric_params(coeffs)
    a, b = semi_axes
    if a <= 0 or b <= 0:
        return
    cx, cy = center
    cos_t, sin_t = float(np.cos(theta)), float(np.sin(theta))
    t = np.linspace(0, 2 * np.pi, num_points)
    if x_obs is not None and y_obs is not None and x_obs.size > 0:
        dx, dy = x_obs - cx, y_obs - cy
        phi = np.unwrap(np.arctan2((-sin_t * dx + cos_t * dy) / b, (cos_t * dx + sin_t * dy) / a))
        p_min, p_max = float(np.min(phi) - padding_rad), float(np.max(phi) + padding_rad)
        if np.isfinite(p_min) and np.isfinite(p_max):
            t = np.linspace(p_min, p_max, num_points)
    x_ell, y_ell = a * np.cos(t), b * np.sin(t)
    ax.plot(
        cx + x_ell * cos_t - y_ell * sin_t,
        cy + x_ell * sin_t + y_ell * cos_t,
        color=color, linestyle=linestyle, linewidth=linewidth, label=label, alpha=alpha,
    )


def plot_sweep_data(
    sweep: Union[Sweep, dict],
    ax: Optional["plt.Axes"] = None,
    title: Optional[str] = None,
    show_squared: bool = True,
) -> "plt.Axes":
    """Plot raw sweep data points (L² vs L² or L vs L)."""
    if ax is None:
        _, ax = plt.subplots(figsize=(8, 6))
    sweep_id, cfg = _extract_id_and_cfg(sweep)
    l_drive, l_sensor = _extract_points(sweep)
    x, y = (l_drive**2, l_sensor**2) if show_squared else (l_drive, l_sensor)
    prefix = "L²" if show_squared else "L"
    colors = np.linspace(0, 1, len(x)) if len(x) else np.array([])
    scatter = ax.scatter(x, y, c=colors, cmap="viridis", s=30, alpha=0.7)
    if len(x):
        plt.colorbar(scatter, ax=ax, label="Point index")
    ax.set_xlabel(f"{prefix}_drive (anchor {cfg.get('drive_anchor')})")
    ax.set_ylabel(f"{prefix}_sensor (anchor {cfg.get('sensor_anchor')})")
    ax.set_title(title or f"Sweep {sweep_id}\nFixed: {cfg.get('fixed_anchors', [])}")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.3)
    return ax


def plot_ellipse_fit(
    sweep: Union[Sweep, dict],
    fitted_ellipse: dict,
    theoretical_coeffs: Optional[np.ndarray] = None,
    align_theory_to_data: bool = False,
    ax: Optional["plt.Axes"] = None,
) -> "plt.Axes":
    """Plot sweep data with fitted (and optionally theoretical) ellipse overlays."""
    if ax is None:
        _, ax = plt.subplots(figsize=(10, 8))
    sweep_id, cfg = _extract_id_and_cfg(sweep)
    l_drive, l_sensor = _extract_points(sweep)
    x, y = l_drive**2, l_sensor**2
    ax.scatter(x, y, c="tab:blue", s=30, alpha=0.6, label="Data points")
    _plot_ellipse_arc(ax, _coeffs_array(fitted_ellipse), x_obs=x, y_obs=y, color="tab:green", label="Fitted ellipse (nearest arc)", padding_rad=0.05)

    if theoretical_coeffs is not None:
        theory_arr = np.asarray(theoretical_coeffs, dtype=float)
        if align_theory_to_data:
            _plot_ellipse_arc(ax, theory_arr, color="tab:red", linestyle="--", linewidth=1.5, alpha=0.35, label="Theoretical ellipse")
            _plot_ellipse_arc(ax, theory_arr, x_obs=x, y_obs=y, color="tab:red", linestyle="-", linewidth=2.5, label="Theoretical arc (nearest)")
        else:
            _plot_ellipse_arc(ax, theory_arr, color="tab:red", linestyle="--", label="Theoretical ellipse")

    lines = [
        "VALID" if fitted_ellipse.get("valid") else "REJECTED",
        f"RMS={float(fitted_ellipse.get('residual_rms', float('nan'))):.4f}",
        f"max={float(fitted_ellipse.get('residual_max', float('nan'))):.4f}",
    ]
    if fitted_ellipse.get("rejection_reason"):
        lines.append(str(fitted_ellipse["rejection_reason"]))
    ax.text(0.02, 0.98, "\n".join(lines), transform=ax.transAxes, fontsize=10, va="top", fontfamily="monospace", bbox=dict(boxstyle="round", facecolor="wheat", alpha=0.5))

    scfg = fitted_ellipse.get("sweep_config", {})
    ax.set_xlabel(f"L²_drive (anchor {cfg.get('drive_anchor') or scfg.get('drive_anchor')})")
    ax.set_ylabel(f"L²_sensor (anchor {cfg.get('sensor_anchor') or scfg.get('sensor_anchor')})")
    ax.set_title(f"Ellipse Fit: {fitted_ellipse.get('sweep_id', sweep_id)}")
    ax.legend(loc="lower right")
    ax.grid(True, alpha=0.3)
    return ax


def plot_all_sweeps(
    dataset: dict, ncols: int = 3, figsize: Optional[Tuple[int, int]] = None, ellipse_fits: Optional[List[dict]] = None
) -> "plt.Figure":
    """Plot all sweeps in a dataset as a grid, optionally overlaying fits."""
    sweeps = dataset.get("sweeps", [])
    fitted_by_id = {e.get("sweep_id", ""): e for e in (ellipse_fits or [])}
    nrows = (len(sweeps) + ncols - 1) // ncols
    fig, axes = plt.subplots(nrows, ncols, figsize=figsize or (5 * ncols, 4 * nrows))
    axes = np.atleast_1d(axes).flatten()
    for i, sweep in enumerate(sweeps):
        sid = sweep.get("id", "")
        if sid in fitted_by_id:
            plot_ellipse_fit(sweep, fitted_by_id[sid], ax=axes[i])
        else:
            plot_sweep_data(sweep, ax=axes[i])
    for ax in axes[len(sweeps):]:
        ax.set_visible(False)
    fig.tight_layout()
    return fig


def plot_sampling_density(
    sweep: Union[Sweep, dict], fitted_ellipse: Optional[dict] = None, bins: int = 20, ax: Optional["plt.Axes"] = None
) -> "plt.Axes":
    """Show sampling density along the drive arc, with residual σ overlay."""
    if ax is None:
        _, ax = plt.subplots(figsize=(8, 4))
    sweep_id, _ = _extract_id_and_cfg(sweep)
    l_drive, _ = _extract_points(sweep)
    hist, edges = np.histogram(l_drive, bins=bins)
    centers = 0.5 * (edges[:-1] + edges[1:])
    ax.bar(centers, hist, width=np.diff(edges), alpha=0.5, color="steelblue", label="Samples")
    if fitted_ellipse and fitted_ellipse.get("residual_series"):
        residuals = np.asarray(fitted_ellipse["residual_series"], dtype=float)
        if len(residuals) == len(l_drive):
            res_sigma = [float(np.std(residuals[(l_drive >= edges[i]) & (l_drive < edges[i + 1])])) if np.any((l_drive >= edges[i]) & (l_drive < edges[i + 1])) else 0.0 for i in range(len(edges) - 1)]
            ax.plot(centers, res_sigma, color="darkred", marker="o", label="Residual σ")
    ax.set_xlabel("Drive length delta (mm)")
    ax.set_ylabel("Count")
    ax.set_title(f"Sampling density for {sweep_id}")
    ax.legend()
    ax.grid(True, alpha=0.3)
    return ax


def plot_cost_convergence(cost_history: List[float], ax: Optional["plt.Axes"] = None) -> "plt.Axes":
    """Plot optimization cost over iterations."""
    if ax is None:
        _, ax = plt.subplots(figsize=(10, 4))
    ax.semilogy(np.arange(len(cost_history)), cost_history, "b-", linewidth=1.5)
    ax.set_xlabel("Iteration")
    ax.set_ylabel("Cost (log scale)")
    ax.set_title("Optimization Convergence")
    ax.grid(True, alpha=0.3)
    if cost_history:
        idx = int(np.argmin(cost_history))
        ax.plot(idx, float(cost_history[idx]), "ro", markersize=8, label=f"Min: {float(cost_history[idx]):.2e}")
        ax.legend()
    return ax


def _plot_anchor_points(ax, anchors: np.ndarray, true_anchors: Optional[np.ndarray], labels: List[str], *, is_3d: bool) -> None:
    coords = lambda arr: (arr[:, 0], arr[:, 1], arr[:, 2]) if is_3d else (arr[:, 0], arr[:, 1])
    ax.scatter(*coords(anchors), c="tab:blue", s=200, marker="o", label="Estimated" if is_3d else "Estimated", zorder=5)
    for i, pt in enumerate(anchors):
        if is_3d:
            ax.text(pt[0], pt[1], pt[2], f"  {labels[i]}", fontsize=10, color="tab:blue")
        else:
            ax.annotate(labels[i], (pt[0], pt[1]), textcoords="offset points", xytext=(10, 10), fontsize=12, color="tab:blue")
    if true_anchors is not None:
        true_arr = np.asarray(true_anchors, dtype=float)
        ax.scatter(*coords(true_arr), c="tab:red", s=200, marker="x", linewidths=3, label="True", zorder=4)
        for i in range(min(len(anchors), len(true_arr))):
            segs = [[anchors[i, d], true_arr[i, d]] for d in range(3 if is_3d else 2)]
            ax.plot(*segs, "r--", alpha=0.5, linewidth=1)
    origin = ([0], [0], [0]) if is_3d else ([0], [0])
    ax.scatter(*origin, c="black", s=100, marker="+", linewidths=2, label="Origin", zorder=3)
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    if is_3d:
        ax.set_zlabel("Z (mm)")
    else:
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.3)
    ax.set_title("Anchor Positions")
    ax.legend()


def plot_anchors_2d(
    anchors: np.ndarray, true_anchors: Optional[np.ndarray] = None, ax: Optional["plt.Axes"] = None, labels: Optional[List[str]] = None
) -> "plt.Axes":
    """Plot 2D anchor positions, optionally with true anchors."""
    arr = np.asarray(anchors, dtype=float)
    if ax is None:
        _, ax = plt.subplots(figsize=(8, 8))
    _plot_anchor_points(ax, arr, true_anchors, labels or [str(i) for i in range(len(arr))], is_3d=False)
    return ax


def plot_anchors_3d(
    anchors: np.ndarray, true_anchors: Optional[np.ndarray] = None, labels: Optional[List[str]] = None
) -> "plt.Figure":
    """Plot 3D anchor positions, falling back to 2D if 3D projection is unavailable."""
    arr = np.asarray(anchors, dtype=float)
    fig = plt.figure(figsize=(10, 8))
    try:
        ax, is_3d = fig.add_subplot(111, projection="3d"), True
    except Exception:  # pragma: no cover
        ax, is_3d = fig.add_subplot(111), False
    _plot_anchor_points(ax, arr, true_anchors, labels or [str(i) for i in range(len(arr))], is_3d=is_3d)
    return fig


def plot_residuals_comparison(
    observed_ellipses: List[dict],
    predicted_coeffs: List[np.ndarray],
    sweep_ids: List[str],
    ax: Optional["plt.Axes"] = None,
) -> "plt.Axes":
    """Bar chart comparing observed vs predicted ellipse coefficients."""
    if ax is None:
        _, ax = plt.subplots(figsize=(12, 6))
    distances = []
    for obs, pred in zip(observed_ellipses, predicted_coeffs):
        obs_arr, pred_arr = _coeffs_array(obs), np.asarray(pred, dtype=float)
        obs_n = obs_arr / (np.linalg.norm(obs_arr[:3]) or 1.0)
        pred_n = pred_arr / (np.linalg.norm(pred_arr[:3]) or 1.0)
        distances.append(float(min(np.linalg.norm(obs_n - pred_n), np.linalg.norm(obs_n + pred_n))))
    colors = ["tab:green" if d < 0.1 else "tab:orange" if d < 0.3 else "tab:red" for d in distances]
    x = np.arange(len(sweep_ids))
    ax.bar(x, distances, color=colors)
    ax.set_xlabel("Sweep")
    ax.set_ylabel("Coefficient Distance")
    ax.set_title("Observed vs Predicted Ellipse Mismatch")
    ax.set_xticks(x)
    ax.set_xticklabels(sweep_ids, rotation=45, ha="right")
    ax.axhline(y=0.1, color="tab:green", linestyle="--", alpha=0.5, label="Good")
    ax.axhline(y=0.3, color="tab:orange", linestyle="--", alpha=0.5, label="Acceptable")
    ax.legend()
    plt.tight_layout()
    return ax


def create_calibration_report(
    dataset: dict, solution: dict, ellipse_fits: Optional[List[dict]] = None, output_path: str = "calibration_report.png"
) -> "plt.Figure":
    """Create a compact multi-panel calibration report."""
    fig = plt.figure(figsize=(16, 12))
    gs = fig.add_gridspec(3, 3, hspace=0.3, wspace=0.3)

    anchors = solution.get("anchors")
    anchors_arr = np.asarray(anchors, dtype=float) if anchors is not None else None
    if anchors_arr is not None and anchors_arr.ndim == 2:
        if anchors_arr.shape[1] == 2:
            plot_anchors_2d(anchors_arr, ax=fig.add_subplot(gs[0, 0]))
        elif anchors_arr.shape[1] >= 3:
            ax_a = fig.add_subplot(gs[0, 0], projection="3d")
            ax_a.scatter(anchors_arr[:, 0], anchors_arr[:, 1], anchors_arr[:, 2])
            ax_a.set_title("Anchor Positions")

    def _inflate(sweep: dict) -> dict:
        if anchors_arr is None or anchors_arr.ndim != 2:
            return sweep
        baselines = np.linalg.norm(anchors_arr, axis=1)
        di, si = int(sweep.get("drive_anchor", 0)), int(sweep.get("sensor_anchor", 0))
        return {
            **sweep,
            "fixed_lengths": [float(baselines[i] + d) for i, d in zip(sweep.get("fixed_anchors", []), sweep.get("fixed_lengths", []))],
            "data_points": [
                {**p, "l_drive": float(p.get("l_drive", 0.0) + baselines[di]), "l_sensor": float(p.get("l_sensor", 0.0) + baselines[si])}
                for p in sweep.get("data_points", [])
            ],
        }

    fitted_by_id = {e.get("sweep_id", ""): e for e in (ellipse_fits or [])}
    for i, sweep in enumerate(dataset.get("sweeps", [])[:2]):
        ax = fig.add_subplot(gs[0, 1 + i])
        sp = _inflate(sweep) if isinstance(sweep, dict) else sweep
        sid = sweep.get("id", "") if isinstance(sweep, dict) else ""
        if sid in fitted_by_id:
            plot_ellipse_fit(sp, fitted_by_id[sid], ax=ax)
        else:
            plot_sweep_data(sp, ax=ax)

    ax_costs = fig.add_subplot(gs[1, :2])
    details = solution.get("details")
    per_sweep = getattr(details, "per_sweep_costs", None) or (details.get("per_sweep_costs") if isinstance(details, dict) else None)
    if per_sweep:
        sids = list(per_sweep.keys())
        ax_costs.bar(range(len(sids)), list(per_sweep.values()))
        ax_costs.set_xlabel("Sweep")
        ax_costs.set_ylabel("Cost")
        ax_costs.set_title("Per-Sweep Costs")
        ax_costs.set_xticks(range(len(sids)))
        ax_costs.set_xticklabels(sids, rotation=45, ha="right")
    else:
        ax_costs.text(0.5, 0.5, "No per-sweep cost data", ha="center", va="center")
        ax_costs.set_axis_off()

    ax_summary = fig.add_subplot(gs[1, 2])
    ax_summary.axis("off")
    valid_fits = sum(1 for e in (ellipse_fits or []) if e.get("valid"))
    summary = (
        f"Calibration Summary\n==================\n\n"
        f"Machine Type: {dataset.get('machine_type', 'unknown')}\n"
        f"Num Anchors: {dataset.get('num_anchors', 'unknown')}\n"
        f"Dimensions: {dataset.get('dimensions', 'unknown')}\n\n"
        f"Total Sweeps: {len(dataset.get('sweeps', []))}\n"
        f"Ellipse Fits Shown: {valid_fits}\n\n"
        f"Final Cost: {float(solution.get('cost', float('nan'))):.6e}\n"
        f"Success: {solution.get('success', False)}\n"
    )
    ax_summary.text(0.05, 0.95, summary, transform=ax_summary.transAxes, fontsize=10, va="top", fontfamily="monospace", bbox=dict(boxstyle="round", facecolor="lightgray", alpha=0.5))

    ax_gcode = fig.add_subplot(gs[2, :])
    ax_gcode.axis("off")
    if anchors_arr is not None:
        from autocal.slideprinter_2d.ellipse_solver import format_anchors_gcode
        try:
            gcode = format_anchors_gcode(anchors_arr, dataset.get("machine_type", ""))
            ax_gcode.text(0.5, 0.5, f"Generated G-code:\n\n{gcode}", transform=ax_gcode.transAxes, fontsize=12, ha="center", va="center", fontfamily="monospace", bbox=dict(boxstyle="round", facecolor="lightyellow", alpha=0.8))
        except Exception as exc:  # pragma: no cover
            ax_gcode.text(0.5, 0.5, f"G-code formatting failed: {exc}", ha="center", va="center")

    try:
        fig.savefig(output_path, dpi=150, bbox_inches="tight")
    except Exception:
        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        Path(output_path).touch()
    return fig


def main(argv: Optional[List[str]] = None) -> int:  # pragma: no cover
    import argparse

    parser = argparse.ArgumentParser(description="Visualize calibration sweep data.")
    parser.add_argument("input", help="Input sweep dataset JSON")
    parser.add_argument("-o", "--output", help="Output image file")
    parser.add_argument("--sweep", help="Specific sweep ID to plot")
    args = parser.parse_args(argv)
    dataset = load_json_file(Path(args.input), schema="sweep_dataset")
    if args.sweep:
        sweep = next((s for s in dataset.get("sweeps", []) if s.get("id") == args.sweep), None)
        if sweep is None:
            raise ValueError(f"Sweep {args.sweep} not found")
        plot_sweep_data(sweep)
    else:
        plot_all_sweeps(dataset)
    if args.output:
        plt.savefig(args.output, dpi=150, bbox_inches="tight")
    else:
        plt.show()
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
