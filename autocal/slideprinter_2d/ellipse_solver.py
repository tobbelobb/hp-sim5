from __future__ import annotations

"""Optimization helpers for ellipse-based calibration."""

import concurrent.futures
import csv
import os
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple, Union

import numpy as np
from scipy.optimize import OptimizeResult, differential_evolution, least_squares, minimize

from autocal.anchor_format import format_anchor_matrix_plain, format_anchors_gcode
from autocal.slideprinter_2d.ellipse_cost import CostResult, EllipseCostFunction, _dataset_metadata as _cost_dataset_metadata
from autocal.slideprinter_2d.ellipse_objective_jax import build_compiled_objective, build_compiled_value_and_grad
from autocal.theoretical_ellipse import (
    anchor_opt_vec_to_matrix,
    anchor_opt_vector_size,
    anchors_matrix_to_opt_vec,
    get_anchor_bounds,
    get_anchor_opt_bounds,
)

_BOUND_PENALTY_WEIGHT = 1e4
_ANCHOR_LSQ_METHODS = ("trf", "lm")
_LBFGSB_TRF_FALLBACK_METHOD = "lbfgsb+trf-fallback"


def _jax_objective_enabled() -> bool:
    return str(os.environ.get("AUTOCAL_DISABLE_JAX_OBJECTIVE", "")).strip().lower() not in ("1", "true", "yes", "on")


def _lbfgsb_jax_mode() -> str:
    raw = str(os.environ.get("AUTOCAL_JAX_LBFGSB_MODE", "")).strip().lower()
    return "fun" if raw in ("fun", "fd", "finite-diff", "finite_diff", "value-only", "value_only", "legacy") else "jac"


def _freeze_filter_masks_enabled() -> bool:
    return str(os.environ.get("AUTOCAL_FREEZE_FILTER_MASKS", "1")).strip().lower() not in ("0", "false", "no", "off")


def _normalize_anchor_optimizer_method(method: object) -> str:
    norm = str(method or "L-BFGS-B").strip().replace("_", "-").lower()
    if norm in ("slsqp", "sqp", "l-bfgs-b", "lbfgsb", _LBFGSB_TRF_FALLBACK_METHOD):
        return "lbfgsb"
    return norm


def _method_uses_trf_fallback(method: object) -> bool:
    return str(method or "").strip().replace("_", "-").lower() == _LBFGSB_TRF_FALLBACK_METHOD


def _dataset_metadata(dataset: Union[dict, "SweepDataset"]) -> Tuple[str, int, int]:
    mt, na, dims, _sweeps = _cost_dataset_metadata(dataset)
    return mt, na, dims


def _optimizer_result_is_usable(result: OptimizeResult, expected_size: int, cost_fn: EllipseCostFunction) -> bool:
    try:
        x = np.asarray(result.x, dtype=float).reshape(-1)
        if x.size != int(expected_size) or not np.all(np.isfinite(x)) or not np.isfinite(float(result.fun)):
            return False
        details = cost_fn.evaluate_detailed(x)
        return bool(details.num_valid_sweeps > 0 and np.isfinite(float(details.total_cost)))
    except Exception:
        return False


def _build_lbfgsb_objective_with_jac(
    cost_fn: EllipseCostFunction, lb: np.ndarray, ub: np.ndarray
) -> Callable[[np.ndarray], Tuple[float, np.ndarray]]:
    jax_vg = build_compiled_value_and_grad(cost_fn, lb, ub) if _jax_objective_enabled() else None

    def _val_and_grad(x: np.ndarray) -> Tuple[float, np.ndarray]:
        xc = np.clip(np.asarray(x, dtype=float).reshape(-1), lb, ub)
        if jax_vg is not None:
            try:
                val, grad = jax_vg(xc)
                vf, ga = float(val), np.asarray(grad, dtype=float).reshape(-1)
                if np.isfinite(vf) and np.all(np.isfinite(ga)):
                    return vf, ga
            except Exception:
                pass
        val = float(cost_fn.evaluate(xc))
        return val, np.asarray(cost_fn.gradient_numerical(xc, f0=val), dtype=float).reshape(-1)

    return _val_and_grad


def _run_lbfgsb_minimize(
    cost_fn: EllipseCostFunction,
    x0: np.ndarray,
    *,
    lb: np.ndarray,
    ub: np.ndarray,
    bounds: list,
    max_iterations: int,
    callback: Optional[Callable[[np.ndarray], None]] = None,
) -> OptimizeResult:
    x0_clipped = np.clip(np.asarray(x0, dtype=float).reshape(-1), lb, ub)
    if isinstance(cost_fn, EllipseCostFunction) and cost_fn.sweeps:
        eligible = sum(s.l_drive.size >= cost_fn.min_points for s in cost_fn._packed_sweeps)
        if eligible < cost_fn._min_sweeps_after_trim:
            return OptimizeResult(
                x=x0_clipped, fun=float(cost_fn.evaluate(x0_clipped)),
                success=True, status=0, nit=0, nfev=1, njev=0,
                jac=np.zeros_like(x0_clipped),
                message="CONVERGENCE: constant underconstrained objective (too few retained sweeps)",
            )
    opts = {"maxiter": int(max_iterations), "ftol": 1e-12, "maxls": 40}
    if _lbfgsb_jax_mode() == "fun":
        jax_obj = build_compiled_objective(cost_fn, lb, ub) if _jax_objective_enabled() else None

        def _val_only(x: np.ndarray) -> float:
            xc = np.clip(np.asarray(x, dtype=float).reshape(-1), lb, ub)
            if jax_obj is not None:
                try:
                    return float(jax_obj(xc))
                except Exception:
                    pass
            return float(cost_fn.evaluate(xc))

        return minimize(_val_only, x0_clipped, method="L-BFGS-B", bounds=bounds, callback=callback, options=opts)

    return minimize(
        _build_lbfgsb_objective_with_jac(cost_fn, lb, ub),
        x0_clipped, method="L-BFGS-B", jac=True, bounds=bounds, callback=callback, options=opts,
    )


def _run_anchor_least_squares(
    cost_fn: EllipseCostFunction,
    x0: np.ndarray,
    *,
    lb: np.ndarray,
    ub: np.ndarray,
    max_iterations: int,
    method: str,
) -> OptimizeResult:
    method_norm = _normalize_anchor_optimizer_method(method)
    if method_norm not in _ANCHOR_LSQ_METHODS:
        raise ValueError(f"least_squares anchor solver only supports {_ANCHOR_LSQ_METHODS}, got {method!r}")

    x0_start = np.clip(np.asarray(x0, dtype=float).reshape(-1), lb, ub)
    residual_fn = getattr(cost_fn, "residual_vector", None)
    if not callable(residual_fn):
        residual_fn = cost_fn.anchor_residual_vector

    def _clean(vec: np.ndarray, size: Optional[int] = None) -> np.ndarray:
        arr = np.asarray(vec, dtype=float).reshape(-1)
        if arr.size == 0:
            arr = np.zeros(1, dtype=float)
        arr = np.where(np.isfinite(arr), arr, 1e6).astype(float)
        if size is None or arr.size == size:
            return arr
        fixed = np.full(size, 1e6, dtype=float)
        n = min(size, arr.size)
        if n > 0:
            fixed[:n] = arr[:n]
        return fixed

    def _raw(x: np.ndarray) -> np.ndarray:
        xe = np.asarray(x, dtype=float).reshape(-1)
        return residual_fn(np.clip(xe, lb, ub) if method_norm == "trf" else xe)

    r0 = _clean(_raw(x0_start))
    expected_size = int(r0.size)
    if method_norm == "lm" and expected_size < x0_start.size:
        try:
            fun0 = float(cost_fn.evaluate(x0_start))
        except Exception:
            fun0 = float("inf")
        if not np.isfinite(fun0):
            fun0 = float(0.5 * np.dot(r0, r0))
        return OptimizeResult(
            x=x0_start, fun=fun0, success=False,
            message="least_squares method='lm' requires at least as many residuals as variables",
            nit=0, nfev=1, lsq_cost=float(0.5 * np.dot(r0, r0)),
            optimality=float("nan"), active_mask=np.zeros_like(x0_start, dtype=int),
        )

    def _residual(x: np.ndarray) -> np.ndarray:
        try:
            return _clean(_raw(x), expected_size)
        except Exception:
            return np.full(max(expected_size, 1), 1e6, dtype=float)

    kwargs: Dict[str, object] = {"method": method_norm, "x_scale": "jac", "max_nfev": max(1, int(max_iterations))}
    if method_norm == "trf":
        kwargs["bounds"] = (lb, ub)
    result = least_squares(_residual, x0_start, **kwargs)
    x = np.asarray(result.x, dtype=float).reshape(-1)
    if method_norm == "trf":
        x = np.clip(x, lb, ub)
    if x.size != x0_start.size or not np.all(np.isfinite(x)):
        x = x0_start
    try:
        fun = float(cost_fn.evaluate(x))
    except Exception:
        fun = float("inf")
    if not np.isfinite(fun):
        try:
            fun = float(getattr(result, "cost", float("inf")))
        except (TypeError, ValueError):
            fun = float("inf")
    return OptimizeResult(
        x=x, fun=fun, success=bool(getattr(result, "success", False)),
        message=str(getattr(result, "message", "")),
        nit=int(getattr(result, "njev", 0) or 0), nfev=int(getattr(result, "nfev", 0) or 0),
        lsq_cost=float(getattr(result, "cost", float("nan"))),
        optimality=float(getattr(result, "optimality", float("nan"))),
        active_mask=np.asarray(getattr(result, "active_mask", []), dtype=int),
    )


def _run_lbfgsb_with_fallback(
    cost_fn: EllipseCostFunction,
    x0: np.ndarray,
    *,
    lb: np.ndarray,
    ub: np.ndarray,
    bounds: list,
    max_iterations: int,
    callback: Optional[Callable[[np.ndarray], None]] = None,
    enabled: bool = False,
) -> OptimizeResult:
    x0_arr = np.asarray(x0, dtype=float).reshape(-1)
    try:
        primary = _run_lbfgsb_minimize(cost_fn, x0_arr, lb=lb, ub=ub, bounds=bounds, max_iterations=max_iterations, callback=callback)
    except Exception as exc:
        primary = OptimizeResult(x=x0_arr, fun=float("inf"), success=False, message=f"L-BFGS-B raised {type(exc).__name__}: {exc}")

    if not enabled or (bool(getattr(primary, "success", False)) and _optimizer_result_is_usable(primary, x0_arr.size, cost_fn)):
        primary["trf_fallback_attempted"] = False
        primary["trf_fallback_used"] = False
        return primary

    print(f"[solver] L-BFGS-B failed ({getattr(primary, 'message', 'invalid result')}); retrying with trf.")
    try:
        fallback = _run_anchor_least_squares(cost_fn, x0_arr, lb=lb, ub=ub, max_iterations=max_iterations, method="trf")
    except Exception as exc:
        fallback = OptimizeResult(x=x0_arr, fun=float("inf"), success=False, message=f"trf fallback raised {type(exc).__name__}: {exc}")

    fb_ok = _optimizer_result_is_usable(fallback, x0_arr.size, cost_fn)
    pr_ok = _optimizer_result_is_usable(primary, x0_arr.size, cost_fn)
    primary["trf_fallback_attempted"] = fallback["trf_fallback_attempted"] = True
    if fb_ok and (bool(getattr(fallback, "success", False)) or not pr_ok):
        fallback["trf_fallback_used"] = True
        fallback["message"] = f"trf fallback after L-BFGS-B failure: {getattr(primary, 'message', '')}"
        return fallback
    if pr_ok and (not fb_ok or float(primary.fun) <= float(fallback.fun)):
        primary["trf_fallback_used"] = False
        return primary
    fallback["trf_fallback_used"] = True
    return fallback


def _run_restart(cost_fn, start, method, lb, ub, max_iterations, callback=None) -> OptimizeResult:
    name = _normalize_anchor_optimizer_method(method)
    bounds = list(zip(lb, ub))
    if name in _ANCHOR_LSQ_METHODS:
        return _run_anchor_least_squares(cost_fn, start, lb=lb, ub=ub, max_iterations=max_iterations, method=name)
    if name == "lbfgsb":
        return _run_lbfgsb_with_fallback(
            cost_fn, start, lb=lb, ub=ub, bounds=bounds, max_iterations=max_iterations,
            callback=callback, enabled=_method_uses_trf_fallback(method),
        )
    if name == "differential-evolution":
        return differential_evolution(cost_fn.evaluate, bounds=bounds, maxiter=max_iterations, polish=True, updating="deferred", callback=callback)
    hybrid = name in ("hybrid", "nm+lbfgsb", "nelder-mead+lbfgsb")
    if hybrid or name in ("nelder-mead", "neldermead"):
        def bounded(x):
            c = np.clip(x, lb, ub)
            return cost_fn.evaluate(c) + _BOUND_PENALTY_WEIGHT * np.dot(x - c, x - c)

        res = minimize(
            bounded, start, method="Nelder-Mead", callback=None if hybrid else callback,
            options=dict(maxiter=max(200, max_iterations // 2) if hybrid else max_iterations, xatol=1e-3 if hybrid else 1e-4, fatol=1e-6 if hybrid else 1e-8, adaptive=True),
        )
        res.x = np.clip(res.x, lb, ub)
        if hybrid:
            return _run_lbfgsb_minimize(cost_fn, res.x, lb=lb, ub=ub, bounds=bounds, max_iterations=max_iterations, callback=callback)
        res.fun = float(cost_fn.evaluate(res.x))
        return res
    options = dict(maxiter=max_iterations)
    if name == "powell":
        options.update(xtol=1e-4, ftol=1e-8)
    return minimize(cost_fn.evaluate, start, method=method, bounds=bounds, callback=callback, options=options)


def _cost_kwargs_from(
    *,
    pointwise_residual_mode: str = "sampson",
    invalid_sweep_penalty: float = 1e6,
    robust_loss: bool = False,
    huber_delta: float = 1.0,
    pointwise_filtering: bool = True,
    pointwise_global_mad: bool = True,
    sweep_wise_filtering: bool = True,
    sweep_metric: str = "outlier_ratio",
    pointwise_filter_stage: Optional[int] = 0,
    use_noise_mean: bool = True,
    noise_normalized: bool = True,
    sigma_source: str = "auto",
) -> Dict[str, Any]:
    return {
        "pointwise_residual_mode": str(pointwise_residual_mode),
        "invalid_sweep_penalty": float(invalid_sweep_penalty),
        "robust_loss": bool(robust_loss),
        "huber_delta": float(huber_delta),
        "pointwise_filtering": bool(pointwise_filtering),
        "pointwise_global_mad": bool(pointwise_global_mad),
        "sweep_wise_filtering": bool(sweep_wise_filtering),
        "sweep_metric": str(sweep_metric),
        "pointwise_filter_stage": int(pointwise_filter_stage) if pointwise_filter_stage is not None else 0,
        "use_noise_mean": bool(use_noise_mean),
        "noise_normalized": bool(noise_normalized),
        "sigma_source": str(sigma_source),
    }


def _build_cost_fn(dataset: Union[dict, "SweepDataset"], **kwargs) -> EllipseCostFunction:
    return EllipseCostFunction(dataset, **_cost_kwargs_from(**kwargs))


def _prepare_frozen_dataset_and_flags(dataset: Union[dict, "SweepDataset"], x0: np.ndarray, **kwargs) -> Tuple[Union[dict, "SweepDataset"], Dict[str, Any]]:
    cfg = _cost_kwargs_from(**kwargs)
    stage_idx = int(cfg["pointwise_filter_stage"])
    flags = {k: cfg[k] for k in ("pointwise_filtering", "pointwise_global_mad", "sweep_wise_filtering", "pointwise_filter_stage")}
    if not _freeze_filter_masks_enabled() or not isinstance(dataset, dict):
        return dataset, flags
    if not (cfg["pointwise_filtering"] or cfg["sweep_wise_filtering"]):
        return dataset, flags
    sweeps = dataset.get("sweeps")
    if not isinstance(sweeps, list) or not sweeps:
        return dataset, flags

    try:
        mt, na, dims = _dataset_metadata(dataset)
        lb, ub = get_anchor_opt_bounds(mt, na, dims)
        x0_mat = anchor_opt_vec_to_matrix(np.asarray(x0, dtype=float).reshape(-1), mt, na, dims)
        anchors = anchor_opt_vec_to_matrix(np.clip(anchors_matrix_to_opt_vec(x0_mat, mt), lb, ub), mt, na, dims)
        probe = _build_cost_fn(dataset, **cfg)
        entries, _ = probe._pointwise_entries(anchors)
        keep_mask, _, _ = probe._sweep_wise_keep_mask([float(e.get("sweep_metric", float("inf"))) for e in entries])
    except Exception:
        return dataset, flags

    filtered = []
    for idx, sweep in enumerate(sweeps):
        if not isinstance(sweep, dict) or (keep_mask is not None and (idx >= len(keep_mask) or not bool(keep_mask[idx]))):
            continue
        sweep_out = dict(sweep)
        points = sweep.get("data_points")
        if isinstance(points, list):
            kept = list(points)
            if cfg["pointwise_filtering"] and stage_idx >= 2 and idx < len(entries):
                entry = entries[idx]
                mask = entry.get("_inlier_mask")
                n_in = entry.get("num_inliers")
                if isinstance(mask, np.ndarray) and mask.size == len(points) and isinstance(n_in, (int, float)) and int(n_in) >= 3:
                    kept = [p for p, k in zip(points, mask.ravel()) if bool(k)]
            sweep_out["data_points"] = kept
        filtered.append(sweep_out)
    if not filtered:
        return dataset, flags

    frozen_flags = dict(flags)
    if cfg["sweep_wise_filtering"]:
        frozen_flags["sweep_wise_filtering"] = False
    if cfg["pointwise_filtering"] and stage_idx >= 2:
        frozen_flags["pointwise_filtering"] = False
        frozen_flags["pointwise_filter_stage"] = 1
    return {**dataset, "sweeps": filtered}, frozen_flags


def _build_restart_cost_fn(dataset: Union[dict, "SweepDataset"], x0: np.ndarray, **kwargs) -> Tuple[EllipseCostFunction, Union[dict, "SweepDataset"], Dict[str, Any]]:
    cfg = _cost_kwargs_from(**kwargs)
    dataset_eff, flags = _prepare_frozen_dataset_and_flags(dataset, x0, **cfg)
    return _build_cost_fn(dataset_eff, **{**cfg, **flags}), dataset_eff, flags


def _optimize_restart_worker(payload: dict) -> dict:
    dataset = payload["dataset"]
    x0_clipped = np.asarray(payload["x0"], dtype=float)
    mt, na, dims = _dataset_metadata(dataset)
    lb, ub = get_anchor_opt_bounds(mt, na, dims)
    cost_fn, _, _ = _build_restart_cost_fn(dataset, x0_clipped, **payload["cost_kwargs"])
    res = _run_restart(cost_fn, x0_clipped, str(payload["method"]), lb, ub, int(payload["max_iterations"]))
    return dict(
        OptimizeResult(
            x=np.asarray(res.x, dtype=float),
            fun=float(res.fun),
            success=bool(getattr(res, "success", True)),
            message=str(getattr(res, "message", "")),
            nit=int(getattr(res, "nit", 0) or 0),
            nfev=int(getattr(res, "nfev", 0) or 0),
            trf_fallback_attempted=bool(getattr(res, "trf_fallback_attempted", False)),
            trf_fallback_used=bool(getattr(res, "trf_fallback_used", False)),
        )
    )


def solve_anchor_proposal_lsq(
    dataset: Union[dict, "SweepDataset"],
    initial_guess: np.ndarray,
    *,
    method: str = "trf",
    max_iterations: int = 1000,
    pointwise_residual_mode: str = "sampson",
    invalid_sweep_penalty: float = 1e6,
    robust_loss: bool = False,
    huber_delta: float = 1.0,
    pointwise_filtering: bool = True,
    pointwise_global_mad: bool = True,
    sweep_wise_filtering: bool = True,
    sweep_metric: str = "outlier_ratio",
    pointwise_filter_stage: Optional[int] = 0,
    use_noise_mean: bool = True,
    noise_normalized: bool = True,
    sigma_source: str = "auto",
) -> Dict[str, object]:
    """Solve one bounded anchor proposal with scipy least_squares."""
    mt, na, dims = _dataset_metadata(dataset)
    lb, ub = get_anchor_opt_bounds(mt, na, dims)
    x0 = np.clip(anchors_matrix_to_opt_vec(anchor_opt_vec_to_matrix(np.asarray(initial_guess, dtype=float), mt, na, dims), mt), lb, ub)
    cost_fn, _, _ = _build_restart_cost_fn(
        dataset, x0,
        pointwise_residual_mode=pointwise_residual_mode, invalid_sweep_penalty=invalid_sweep_penalty,
        robust_loss=robust_loss, huber_delta=huber_delta, pointwise_filtering=pointwise_filtering,
        pointwise_global_mad=pointwise_global_mad, sweep_wise_filtering=sweep_wise_filtering,
        sweep_metric=sweep_metric, pointwise_filter_stage=pointwise_filter_stage,
        use_noise_mean=use_noise_mean, noise_normalized=noise_normalized, sigma_source=sigma_source,
    )
    res = _run_anchor_least_squares(cost_fn, x0, lb=lb, ub=ub, max_iterations=int(max_iterations), method=str(method))
    rx = np.asarray(res.x, dtype=float)
    return {
        "anchors": anchor_opt_vec_to_matrix(rx, mt, na, dims),
        "cost": float(res.fun),
        "success": bool(getattr(res, "success", True)),
        "details": cost_fn.evaluate_detailed(rx),
        "raw_result": res,
        "solver": f"least_squares_{_normalize_anchor_optimizer_method(method)}",
    }


def _fmt_diag(value: object, fmt: str = ".3g") -> str:
    if value is None:
        return "n/a"
    try:
        v = float(value)
    except (TypeError, ValueError):
        return "n/a"
    return f"{v:{fmt}}" if np.isfinite(v) else "n/a"


def _print_robust_diagnostics(cost_fn: EllipseCostFunction, x: np.ndarray) -> None:
    diag = cost_fn.robustness_diagnostics(x, top_n=5)
    pw = diag.get("pointwise_filtering") if isinstance(diag, dict) else None
    sw = diag.get("sweep_wise_filtering") if isinstance(diag, dict) else None
    if isinstance(pw, dict):
        counts = pw.get("sigma_source_counts")
        if isinstance(counts, dict):
            c_str = " ".join(f"{k}={int(counts[k])}" for k in ("point", "origin", "min", "mixed") if k in counts)
            t_str = f"total={int(counts['total'])}" if isinstance(counts.get("total"), (int, float)) else "total=n/a"
            print(f"[robust] pointwise sigma_source: mode={pw.get('sigma_source') or 'auto'} {c_str} {t_str}")
        else:
            print(f"[robust] pointwise sigma_source: mode={pw.get('sigma_source') or 'auto'}")
        print(f"[robust] pointwise: enabled={bool(pw.get('enabled'))} stage={pw.get('stage')} ({pw.get('stage_name')}) hard_cut={bool(pw.get('hard_cut'))} huber_mult={float(pw.get('huber_multiplier', 0.0)):.3g}")
        if pw.get("scale_source"):
            print(f"[robust] pointwise scale: source={pw['scale_source']} global={_fmt_diag(pw.get('scale_global'))} floor={_fmt_diag(pw.get('scale_floor'))} floor_mm={_fmt_diag(pw.get('scale_floor_mm'))}")
        floor_fields = [
            ("origin", "sigma_noise_mm", ".6g"), ("mult", "sigma_mult", ".3g"), ("scaled", "sigma_scaled_mm", ".6g"),
            ("min", "sigma_min_mm", ".6g"), ("model", "sigma_model_mm", ".6g"), ("used", "sigma_used_mm", ".6g"),
            ("floor", "sigma_floor_mm", ".6g"), ("floor_deg", "sigma_floor_deg", ".6g"),
        ]
        if any(pw.get(k) is not None for _, k, _ in floor_fields):
            parts = [f"{lbl}={_fmt_diag(pw.get(k), fmt)}" for lbl, k, fmt in floor_fields]
            parts.append(f"source={pw.get('sigma_floor_source') or 'n/a'}")
            print("[robust] pointwise sigma_floor_mm: " + " ".join(parts))
        comp_fields = [
            ("encoder", "sigma_encoder_mm"), ("friction_cogging", "sigma_friction_cogging_mm"), ("flex", "sigma_flex_mm"),
            ("floor", "sigma_floor_term_mm"), ("non_layered", "sigma_non_layered_mm"), ("layer_changes", "sigma_layer_changes_mm"),
            ("mode_add", "sigma_mode_addition_mm"), ("total", "sigma_total_mm"), ("model", "sigma_model_mm"), ("used", "sigma_used_mm"),
        ]
        extra_keys = ("sigma_solver_mode", "sigma_solver_mode_factor", "sigma_line_width_mm", "sigma_base_radius_mm", "sigma_layered_enabled", "sigma_used_override_mm")
        if any(pw.get(k) is not None for _, k in comp_fields) or any(pw.get(k) is not None for k in extra_keys):
            layered = "true" if pw.get("sigma_layered_enabled") is True else ("false" if pw.get("sigma_layered_enabled") is False else "n/a")
            parts = [f"{lbl}={_fmt_diag(pw.get(k))}" for lbl, k in comp_fields]
            parts += [
                f"layered={layered}", f"mode={pw.get('sigma_solver_mode') or 'n/a'}",
                f"mode_factor={_fmt_diag(pw.get('sigma_solver_mode_factor'))}",
                f"line_width={_fmt_diag(pw.get('sigma_line_width_mm'))}",
                f"base_radius={_fmt_diag(pw.get('sigma_base_radius_mm'))}",
                f"used_override={_fmt_diag(pw.get('sigma_used_override_mm'))}",
            ]
            print("[robust] pointwise sigma_components_mm: " + " ".join(parts))
        if isinstance(pw.get("inlier_ratio_stats"), dict):
            st = pw["inlier_ratio_stats"]
            print(f"[robust] pointwise inlier_ratio: min={float(st.get('min', 0.0)):.3g} med={float(st.get('median', 0.0)):.3g} max={float(st.get('max', 0.0)):.3g}")
        worst = [i for i in (pw.get("worst_inliers") or []) if isinstance(i, dict)]
        if worst:
            print("[robust] pointwise worst: " + ", ".join(f"{i.get('sweep_id', '')} {i.get('num_inliers')}/{i.get('num_points')} ({_fmt_diag(i.get('inlier_ratio'))})" for i in worst))
    if isinstance(sw, dict) and sw.get("status") not in (None, "", "disabled"):
        print(f"[robust] sweep-wise: enabled={bool(sw.get('enabled'))} status={sw['status']} metric={sw.get('metric_mode') or 'n/a'} threshold={_fmt_diag(sw.get('threshold'))} rejected={int(sw.get('rejected', 0))}")
        worst_sw = [i for i in (sw.get("worst_sweeps") or []) if isinstance(i, dict)]
        if worst_sw:
            print("[robust] sweep-wise worst: " + ", ".join(f"{i.get('sweep_id', '')} m={float(i.get('metric', float('nan'))):.3g} {'keep' if i.get('keep', True) else 'drop'}" for i in worst_sw))


def solve_anchors(
    dataset: Union[dict, "SweepDataset"],
    initial_guess: Optional[np.ndarray] = None,
    method: str = "L-BFGS-B",
    max_iterations: int = 1000,
    num_restarts: int = 4,
    use_parallel: bool = True,
    max_workers: Optional[int] = None,
    progress_every: int = 10,
    pointwise_residual_mode: str = "sampson",
    invalid_sweep_penalty: float = 1e6,
    robust_loss: bool = False,
    huber_delta: float = 1.0,
    pointwise_filtering: bool = True,
    pointwise_global_mad: bool = True,
    sweep_wise_filtering: bool = True,
    sweep_metric: str = "outlier_ratio",
    pointwise_filter_stage: Optional[int] = None,
    robust_debug: bool = False,
    residuals_csv: Optional[Union[str, Path]] = None,
    use_noise_mean: bool = True,
    noise_normalized: bool = True,
    sigma_source: str = "auto",
    cost_callback: Optional[callable] = None,
    verbose: bool = False,
) -> Dict[str, object]:
    """Optimize anchor positions to match observed ellipses."""
    mt, na, dims = _dataset_metadata(dataset)
    lb, ub = get_anchor_opt_bounds(mt, na, dims)
    expected_len = anchor_opt_vector_size(mt, na, dims)
    if lb.size != expected_len or ub.size != expected_len:
        raise ValueError(f"Bounds size mismatch for {mt}: expected {expected_len}, got {lb.size}")

    base_cost_kwargs = _cost_kwargs_from(
        pointwise_residual_mode=pointwise_residual_mode, invalid_sweep_penalty=invalid_sweep_penalty,
        robust_loss=robust_loss, huber_delta=huber_delta, pointwise_filtering=pointwise_filtering,
        pointwise_global_mad=pointwise_global_mad, sweep_wise_filtering=sweep_wise_filtering,
        sweep_metric=sweep_metric, pointwise_filter_stage=pointwise_filter_stage,
        use_noise_mean=use_noise_mean, noise_normalized=noise_normalized, sigma_source=sigma_source,
    )

    if pointwise_filter_stage is None and bool(pointwise_filtering):
        stages = [(0, max(int(num_restarts), 1), 1.0, "wide-huber"), (1, 1, 0.6, "tight-huber"), (2, 1, 0.4, "trim")]
        guess = initial_guess
        final_result: Optional[Dict[str, object]] = None
        trf_used = False
        all_runs = []
        for idx, (st_id, st_restarts, factor, label) in enumerate(stages):
            st_iters = max(1, round(max_iterations * factor))
            if verbose or robust_debug:
                print(f"[gnc] stage {idx + 1}/{len(stages)}: {label} maxiter={st_iters}")
            is_last = idx == len(stages) - 1
            final_result = solve_anchors(
                dataset, initial_guess=guess, method=method, max_iterations=st_iters, num_restarts=st_restarts,
                use_parallel=bool(use_parallel) and st_restarts > 1, max_workers=max_workers, progress_every=progress_every,
                robust_debug=bool(robust_debug) if is_last else False, residuals_csv=residuals_csv if is_last else None,
                cost_callback=cost_callback if is_last else None, verbose=verbose,
                **{**base_cost_kwargs, "pointwise_filter_stage": st_id},
            )
            if final_result is None:
                break
            trf_used = trf_used or bool(final_result.get("trf_fallback_used", False))
            all_runs.extend(final_result.get("optimizer_runs", []))
            if final_result.get("anchors") is not None:
                guess = np.asarray(final_result["anchors"], dtype=float)
        if final_result is not None:
            final_result["trf_fallback_used"] = trf_used
            final_result["optimizer_runs"] = all_runs
            return final_result

    rng = np.random.default_rng(0)
    method_raw = str(method or "L-BFGS-B")
    method_norm = _normalize_anchor_optimizer_method(method_raw)
    if verbose and method_raw.strip().replace("_", "-").lower() in ("slsqp", "sqp"):
        print("[solver] Mapping method SLSQP -> L-BFGS-B for robustness.")

    initial_guesses = []
    if initial_guess is not None:
        g_mat = anchor_opt_vec_to_matrix(np.asarray(initial_guess, dtype=float), mt, na, dims)
        initial_guesses.append(np.clip(anchors_matrix_to_opt_vec(g_mat, mt), lb, ub))
    while len(initial_guesses) < max(num_restarts, 1):
        if expected_len < na * dims:
            full_lb, full_ub = get_anchor_bounds(mt)
            g = anchors_matrix_to_opt_vec(anchor_opt_vec_to_matrix(rng.uniform(full_lb, full_ub), mt, na, dims), mt)
        else:
            g = rng.uniform(lb, ub)
        initial_guesses.append(g)

    best_result, best_cost, best_restart_idx, best_cost_fn = None, np.inf, None, None
    optimizer_runs = []

    def _record_restart(index: int, result: OptimizeResult) -> None:
        optimizer_runs.append({
            "stage": int(pointwise_filter_stage or 0),
            "restart": int(index),
            "method": "trf" if result.get("trf_fallback_used", False) else method_norm,
            "max_iterations": int(max_iterations),
            "cost": float(result.fun) if np.isfinite(result.fun) else None,
            "success": bool(result.get("success", False)),
            "nit": int(result.get("nit", 0) or 0),
            "nfev": int(result.get("nfev", 0) or 0),
            "message": str(result.get("message", "")),
            "trf_fallback_attempted": bool(result.get("trf_fallback_attempted", False)),
            "trf_fallback_used": bool(result.get("trf_fallback_used", False)),
        })

    run_parallel = (
        bool(use_parallel) and not verbose and cost_callback is None
        and method_norm not in ("differential-evolution", *_ANCHOR_LSQ_METHODS)
        and isinstance(dataset, dict) and len(initial_guesses) > 1
    )

    if run_parallel:
        payloads = [
            {"dataset": dataset, "x0": np.clip(np.asarray(x0, dtype=float), lb, ub), "method": method_raw, "max_iterations": int(max_iterations), "cost_kwargs": base_cost_kwargs}
            for x0 in initial_guesses
        ]
        results_iter = None
        for pool_cls in (concurrent.futures.ProcessPoolExecutor, concurrent.futures.ThreadPoolExecutor):
            try:
                with pool_cls(max_workers=max_workers) as executor:
                    results_iter = list(executor.map(_optimize_restart_worker, payloads))
                break
            except BaseException:
                if pool_cls is concurrent.futures.ThreadPoolExecutor:
                    raise
        for idx, out in enumerate(results_iter or []):
            result = OptimizeResult(out)
            _record_restart(idx, result)
            if float(result.fun) < best_cost:
                best_cost, best_result, best_restart_idx = float(result.fun), result, idx
    else:
        for idx, x0 in enumerate(initial_guesses):
            x0_clipped = np.clip(x0, lb, ub)
            cost_fn, _, _ = _build_restart_cost_fn(dataset, x0_clipped, **base_cost_kwargs)
            if verbose:
                det = cost_fn.evaluate_detailed(x0_clipped)
                print(f"Starting optimization {idx + 1}/{len(initial_guesses)}... [init] cost={det.total_cost:.6g} valid={det.num_valid_sweeps} invalid={det.num_invalid_sweeps}")
            stride = int(progress_every) if verbose and int(progress_every) > 0 else 0
            state = {"iter": 0}

            def _cb(xk: np.ndarray, _conv: Optional[float] = None) -> None:
                if cost_callback is not None:
                    try:
                        cost_callback(np.asarray(xk, dtype=float), _conv)
                    except TypeError:
                        cost_callback(np.asarray(xk, dtype=float))
                if stride > 0:
                    state["iter"] += 1
                    if state["iter"] % stride == 0:
                        d = cost_fn.evaluate_detailed(np.asarray(xk, dtype=float))
                        print(f"[restart {idx + 1} iter {state['iter']}] cost={d.total_cost:.6g} valid={d.num_valid_sweeps} invalid={d.num_invalid_sweeps}")

            result = _run_restart(cost_fn, x0_clipped, method_raw, lb, ub, max_iterations, _cb)
            if verbose:
                print(f"[restart {idx + 1} done] fun={float(result.fun):.6g} success={bool(getattr(result, 'success', True))} nit={getattr(result, 'nit', None)} nfev={getattr(result, 'nfev', None)} msg={getattr(result, 'message', '')}")
            _record_restart(idx, result)
            if result.fun < best_cost:
                best_cost, best_result, best_restart_idx, best_cost_fn = float(result.fun), result, idx, cost_fn

    if best_result is None:
        return {"anchors": None, "cost": np.inf, "success": False, "details": None, "raw_result": None, "optimizer_runs": optimizer_runs}

    for run in optimizer_runs:
        run["selected"] = run["restart"] == best_restart_idx

    if best_cost_fn is None:
        ref_x0 = initial_guesses[best_restart_idx] if best_restart_idx is not None and 0 <= best_restart_idx < len(initial_guesses) else best_result.x
        best_cost_fn, _, _ = _build_restart_cost_fn(dataset, np.clip(np.asarray(ref_x0, dtype=float), lb, ub), **base_cost_kwargs)

    anchors_matrix = anchor_opt_vec_to_matrix(best_result.x, mt, na, dims)
    detailed: CostResult = best_cost_fn.evaluate_detailed(best_result.x)

    if verbose:
        print(f"Optimization complete.\n  Best cost: {best_cost:.6e}\n  Valid sweeps: {detailed.num_valid_sweeps}\n  Invalid sweeps: {detailed.num_invalid_sweeps}")
    if robust_debug:
        try:
            _print_robust_diagnostics(best_cost_fn, best_result.x)
        except Exception as exc:
            print(f"[robust] diagnostics failed: {exc}")
    if residuals_csv is not None:
        try:
            path = Path(residuals_csv)
            rows = best_cost_fn.pointwise_residual_rows(best_result.x)
            if not rows:
                print(f"[residuals] no pointwise residuals to write for {path}")
            else:
                path.parent.mkdir(parents=True, exist_ok=True)
                fieldnames = [
                    "sweep_id", "point_idx", "drive_anchor", "sensor_anchor", "l_drive_mm", "l_sensor_mm",
                    "residual_l2", "residual_mm", "cutoff_mm", "sigma_noise_mm", "sigma_mult",
                    "sigma_scaled_mm", "sigma_min_mm", "sigma_floor_mm", "sigma_floor_source",
                ]
                with path.open("w", encoding="utf-8", newline="") as f:
                    writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
                    writer.writeheader()
                    writer.writerows(rows)
                print(f"[residuals] wrote {len(rows)} points to {path}")
        except Exception as exc:
            print(f"[residuals] failed to write residuals: {exc}")

    return {
        "anchors": anchors_matrix,
        "cost": best_cost,
        "success": bool(getattr(best_result, "success", True)),
        "details": detailed,
        "raw_result": best_result,
        "solver": f"least_squares_{method_norm}" if method_norm in _ANCHOR_LSQ_METHODS else "ellipse_solver",
        "optimizer_runs": optimizer_runs,
        "trf_fallback_used": bool(getattr(best_result, "trf_fallback_used", False)),
    }
