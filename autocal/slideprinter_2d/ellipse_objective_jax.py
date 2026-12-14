from __future__ import annotations

"""JAX-native objective for ellipse anchor optimization."""

from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Tuple
import logging
import os

import numpy as np

from autocal.slideprinter_2d.ellipse_cost import (
    EllipseCostFunction,
    _EPS_LEN_MM,
    _MAD_SCALE,
    _POINTWISE_MIN_INLIERS,
    _POINTWISE_TRIM_K,
    _SWEEP_WISE_K,
    _SWEEP_WISE_MIN_KEEP,
    _SWEEP_WISE_MIN_KEEP_RATIO,
    _UNDERCONSTRAINED_PENALTY,
)
from autocal.theoretical_ellipse import (
    _ANCHOR_OPT_MODE_FULL,
    _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP,
    _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0,
    anchor_opt_constraint_mode,
    anchor_opt_vector_size,
)

# Force CPU backend and persistent cache; respect explicit user cache settings.
os.environ["JAX_PLATFORMS"] = "cpu"
os.environ["JAX_PLATFORM_NAME"] = "cpu"
os.environ["CUDA_VISIBLE_DEVICES"] = ""
os.environ.setdefault("JAX_COMPILATION_CACHE_DIR", str(Path(__file__).resolve().parents[2] / "output" / "autocal-jax-cache"))
os.environ.setdefault("JAX_PERSISTENT_CACHE_MIN_COMPILE_TIME_SECS", "0")
os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "2")
logging.getLogger("jax._src.xla_bridge").setLevel(logging.CRITICAL)

try:
    import jax
    import jax.numpy as jnp
    try:
        from jax._src import xla_bridge as _xla_bridge
        _xla_bridge.discover_pjrt_plugins = lambda: None
    except Exception:
        pass
    for _k, _v in (("jax_platform_name", "cpu"), ("jax_enable_x64", True)):
        try:
            jax.config.update(_k, _v)
        except Exception:
            pass
    _JAX_AVAILABLE = True
except Exception:  # pragma: no cover - optional dependency
    jax = None  # type: ignore[assignment]
    jnp = None  # type: ignore[assignment]
    _JAX_AVAILABLE = False

_SMOOTH_POINT_TRIM_BAND = 0.10
_SMOOTH_INLIER_BLEND_BAND = 0.50
_SAFE_NORM_EPS = 1e-12
_STATIC_ARGNAMES = (
    "num_anchors", "dimensions", "constraint_mode", "pointwise_filtering",
    "pointwise_global_mad", "sweep_wise_filtering", "noise_norm_available",
    "robust_loss_unfiltered", "hard_cut", "metric_mode", "pointwise_cost_weight",
    "l2_scale", "min_points", "min_sweeps_after_trim", "huber_delta_unfiltered",
    "floor_norm", "huber_mult",
)


@dataclass(frozen=True)
class _PackedSweeps:
    fixed_anchor_primary: np.ndarray
    fixed_delta_primary: np.ndarray
    fixed_anchor_secondary: np.ndarray
    fixed_delta_secondary: np.ndarray
    drive_anchor: np.ndarray
    sensor_anchor: np.ndarray
    l_drive: np.ndarray
    l_sensor: np.ndarray
    sigma_drive: np.ndarray
    sigma_sensor: np.ndarray
    point_mask: np.ndarray
    has_sigma: np.ndarray
    num_points: np.ndarray


def _metric_mode_code(mode: str) -> int:
    out = str(mode or "").strip().lower()
    if out in ("outlier_ratio", "outlier-ratio", "outliers"):
        return 1
    if out in ("mad", "median_abs_dev", "median-abs-dev"):
        return 2
    return 0


def _can_use_jax_objective(cost_fn: EllipseCostFunction) -> bool:
    if not _JAX_AVAILABLE:
        return False
    dims = int(cost_fn.dimensions)
    mt = str(cost_fn.machine_type or "").strip().lower()
    supported = (dims == 2 and mt == "slideprinter") or (
        dims == 3 and mt in ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced")
    )
    return supported and str(cost_fn.pointwise_residual_mode or "").strip().lower() in ("sampson", "")


def _prepare_sweeps(cost_fn: EllipseCostFunction) -> Optional[_PackedSweeps]:
    expected_fixed = 1 if int(cost_fn.dimensions) == 2 else (2 if int(cost_fn.dimensions) == 3 else 0)
    if expected_fixed <= 0 or not cost_fn._packed_sweeps:
        return None
    sweeps = cost_fn._packed_sweeps
    max_points = 0
    for s in sweeps:
        if len(s.fixed_indices) != expected_fixed or len(s.fixed_deltas) != expected_fixed or s.l_drive.size != s.l_sensor.size:
            return None
        max_points = max(max_points, int(s.l_drive.size))
    if max_points <= 0:
        return None

    n_sweeps = len(sweeps)
    f_a1, f_a2 = np.zeros(n_sweeps, dtype=np.int32), np.zeros(n_sweeps, dtype=np.int32)
    f_d1, f_d2 = np.zeros(n_sweeps, dtype=float), np.zeros(n_sweeps, dtype=float)
    d_a, s_a, n_pts = np.zeros(n_sweeps, dtype=np.int32), np.zeros(n_sweeps, dtype=np.int32), np.zeros(n_sweeps, dtype=np.int32)
    l_d, l_s = np.zeros((n_sweeps, max_points), dtype=float), np.zeros((n_sweeps, max_points), dtype=float)
    s_d, s_s = np.full((n_sweeps, max_points), np.nan, dtype=float), np.full((n_sweeps, max_points), np.nan, dtype=float)
    p_mask = np.zeros((n_sweeps, max_points), dtype=bool)
    has_sig = np.zeros(n_sweeps, dtype=bool)

    for i, s in enumerate(sweeps):
        n = int(s.l_drive.size)
        f_a1[i], f_d1[i] = int(s.fixed_indices[0]), float(s.fixed_deltas[0])
        if expected_fixed > 1:
            f_a2[i], f_d2[i] = int(s.fixed_indices[1]), float(s.fixed_deltas[1])
        d_a[i], s_a[i], n_pts[i] = int(s.drive_idx), int(s.sensor_idx), n
        if n > 0:
            l_d[i, :n], l_s[i, :n], p_mask[i, :n] = s.l_drive.ravel(), s.l_sensor.ravel(), True
            if (
                s.sigma_drive_mm is not None and s.sigma_sensor_mm is not None
                and s.sigma_drive_mm.size == n and s.sigma_sensor_mm.size == n
                and np.all(np.isfinite(s.sigma_drive_mm)) and np.all(np.isfinite(s.sigma_sensor_mm))
            ):
                s_d[i, :n], s_s[i, :n], has_sig[i] = s.sigma_drive_mm.ravel(), s.sigma_sensor_mm.ravel(), True
    return _PackedSweeps(f_a1, f_d1, f_a2, f_d2, d_a, s_a, l_d, l_s, s_d, s_s, p_mask, has_sig, n_pts)


def _pseudo_huber_loss_jax(residuals: "jnp.ndarray", delta: "jnp.ndarray") -> "jnp.ndarray":
    d = jnp.where(jnp.isfinite(delta) & (delta > 0.0), delta, 1.0)
    scaled = residuals / d
    return 2.0 * (d**2) * (jnp.sqrt(1.0 + scaled * scaled) - 1.0)


def _weighted_mean_axis1(values: "jnp.ndarray", weights: "jnp.ndarray", min_denom: float = 1.0) -> "jnp.ndarray":
    w = jnp.where(jnp.isfinite(weights), weights, 0.0)
    v = jnp.where(jnp.isfinite(values), values, 0.0)
    return jnp.sum(v * w, axis=1) / jnp.maximum(jnp.sum(w, axis=1), min_denom)


def _nanmedian(values: "jnp.ndarray", *, axis: Optional[int] = None) -> "jnp.ndarray":
    arr = jnp.asarray(values)
    if axis is None:
        arr = arr.reshape(-1)
        n = int(arr.shape[0])
        if n <= 0:
            return jnp.asarray(jnp.nan)
        finite = jnp.isfinite(arr)
        count = jnp.sum(finite.astype(jnp.int32))
        s = jnp.sort(jnp.where(finite, arr, jnp.inf))
        med = 0.5 * (s[jnp.clip((count - 1) // 2, 0, n - 1)] + s[jnp.clip(count // 2, 0, n - 1)])
        return jnp.where(count > 0, med, jnp.asarray(jnp.nan))
    n_rows, n_cols = int(arr.shape[0]), int(arr.shape[1])
    if n_rows <= 0:
        return jnp.asarray([], dtype=arr.dtype)
    if n_cols <= 0:
        return jnp.full((n_rows,), jnp.nan, dtype=arr.dtype)
    finite = jnp.isfinite(arr)
    count = jnp.sum(finite.astype(jnp.int32), axis=1)
    s = jnp.sort(jnp.where(finite, arr, jnp.inf), axis=1)
    rows = jnp.arange(n_rows, dtype=jnp.int32)
    med = 0.5 * (s[rows, jnp.clip((count - 1) // 2, 0, n_cols - 1)] + s[rows, jnp.clip(count // 2, 0, n_cols - 1)])
    return jnp.where(count > 0, med, jnp.full_like(med, jnp.nan))


def _mad_scale(values: "jnp.ndarray", *, axis: Optional[int] = None) -> "jnp.ndarray":
    med = _nanmedian(values, axis=axis)
    diff = values - (med[:, None] if axis == 1 else med)
    scale = _MAD_SCALE * _nanmedian(jnp.abs(diff), axis=axis)
    abs_med = _nanmedian(jnp.abs(values), axis=axis)
    return jnp.where((~jnp.isfinite(scale)) | (scale <= 0.0), abs_med, scale)


def _pointwise_scale(values: "jnp.ndarray", *, floor_norm: float, override_scale: "jnp.ndarray", axis: Optional[int] = None) -> "jnp.ndarray":
    scale = jnp.where(jnp.isfinite(override_scale), override_scale, _mad_scale(values, axis=axis))
    floor = jnp.asarray(max(float(floor_norm), 1e-12), dtype=scale.dtype)
    scale = jnp.where((~jnp.isfinite(scale)) | (scale <= 0.0), floor, scale)
    return jnp.maximum(scale, floor)


def _safe_positive_sqrt(values: "jnp.ndarray", *, eps: float, fallback: float = 0.0) -> Tuple["jnp.ndarray", "jnp.ndarray"]:
    arr = jnp.asarray(values)
    positive = arr > float(eps)
    return jnp.where(positive, jnp.sqrt(jnp.where(positive, arr, 1.0)), fallback), positive


def _safe_vector_norm(values: "jnp.ndarray", *, eps: float) -> Tuple["jnp.ndarray", "jnp.ndarray", "jnp.ndarray"]:
    arr = jnp.asarray(values)
    norm, positive = _safe_positive_sqrt(jnp.sum(arr * arr, axis=1), eps=float(eps) ** 2, fallback=0.0)
    return norm, jnp.where(positive, norm, 1.0), positive


def _anchors_from_opt_vec(
    anchor_vec: "jnp.ndarray", lb: "jnp.ndarray", ub: "jnp.ndarray", *, num_anchors: int, dimensions: int, constraint_mode: int
) -> "jnp.ndarray":
    x = jnp.clip(jnp.asarray(anchor_vec).reshape(-1), lb, ub)
    if constraint_mode == _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0:
        return jnp.concatenate([jnp.zeros((1,), dtype=x.dtype), x], axis=0).reshape((num_anchors, dimensions))
    if constraint_mode == _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP:
        zero = jnp.zeros((1,), dtype=x.dtype)
        first = jnp.concatenate([zero, x[:2]])[None, :]
        top = jnp.concatenate([zero, zero, x[-1:]])[None, :]
        return jnp.concatenate([first, x[2:-1].reshape((num_anchors - 2, 3)), top], axis=0)
    return x.reshape((num_anchors, dimensions))


def _parametric_to_algebraic_coeffs(k_d, m_d, n_d, k_s, m_s, n_s) -> "jnp.ndarray":
    det = m_d * n_s - n_d * m_s
    c1, c2 = jnp.stack([m_s, -m_d], axis=1), jnp.stack([n_s, -n_d], axis=1)
    use_c2 = jnp.sum(c2 * c2, axis=1) > jnp.sum(c1 * c1, axis=1)
    p, q = jnp.where(use_c2, c2[:, 0], c1[:, 0]), jnp.where(use_c2, c2[:, 1], c1[:, 1])
    valid_pq = jnp.isfinite(p) & jnp.isfinite(q) & ((jnp.abs(p) + jnp.abs(q)) >= 1e-12)
    p, q = jnp.where(valid_pq, p, 1.0), jnp.where(valid_pq, q, 0.0)
    norm_pq = jnp.hypot(p, q)
    norm_safe = jnp.where(norm_pq > 1e-12, norm_pq, 1.0)
    p, q = p / norm_safe, q / norm_safe
    zeros = jnp.zeros_like(p)
    coeff_line = jnp.stack([zeros, zeros, zeros, p, q, -(p * k_d + q * k_s)], axis=1)

    a, b, c = n_s * n_s + m_s * m_s, -2.0 * (n_s * n_d + m_s * m_d), n_d * n_d + m_d * m_d
    d, e = -2.0 * a * k_d - b * k_s, -2.0 * c * k_s - b * k_d
    f = a * k_d * k_d + b * k_d * k_s + c * k_s * k_s - det * det
    coeff_ellipse = jnp.stack([a, b, c, d, e, f], axis=1)
    _, norm_div, _ = _safe_vector_norm(coeff_ellipse[:, :3], eps=1e-10)
    return jnp.where((jnp.abs(det) < 1e-10)[:, None], coeff_line, coeff_ellipse / norm_div[:, None])


def _objective_core(
    anchor_vec, fixed_anchor_primary, fixed_delta_primary, fixed_anchor_secondary, fixed_delta_secondary,
    drive_anchor, sensor_anchor, l_drive, l_sensor, sigma_drive, sigma_sensor, point_mask, has_sigma,
    num_points, lb, ub, *, num_anchors: int, dimensions: int, constraint_mode: int, pointwise_filtering: bool,
    pointwise_global_mad: bool, sweep_wise_filtering: bool, noise_norm_available: bool, robust_loss_unfiltered: bool,
    hard_cut: bool, metric_mode: int, pointwise_cost_weight: float, l2_scale: float, min_points: int,
    min_sweeps_after_trim: int, huber_delta_unfiltered: float, floor_norm: float, huber_mult: float,
) -> "jnp.ndarray":
    anchors = _anchors_from_opt_vec(anchor_vec, lb, ub, num_anchors=num_anchors, dimensions=dimensions, constraint_mode=constraint_mode)
    dtype = anchors.dtype
    anchor_norms = jnp.linalg.norm(anchors, axis=1)

    fixed_p = anchor_norms[fixed_anchor_primary] + fixed_delta_primary
    fixed_s = anchor_norms[fixed_anchor_secondary] + fixed_delta_secondary
    drive_abs = l_drive + anchor_norms[drive_anchor][:, None]
    sensor_abs = l_sensor + anchor_norms[sensor_anchor][:, None]

    neg_p, neg_s = jnp.maximum(_EPS_LEN_MM - fixed_p, 0.0), jnp.maximum(_EPS_LEN_MM - fixed_s, 0.0)
    neg_d, neg_se = jnp.maximum(_EPS_LEN_MM - drive_abs, 0.0), jnp.maximum(_EPS_LEN_MM - sensor_abs, 0.0)
    fixed_p, fixed_s = jnp.maximum(fixed_p, _EPS_LEN_MM), jnp.maximum(fixed_s, _EPS_LEN_MM)
    drive_abs, sensor_abs = jnp.maximum(drive_abs, _EPS_LEN_MM), jnp.maximum(sensor_abs, _EPS_LEN_MM)

    penalties = neg_p**2 + jnp.sum(jnp.where(point_mask, neg_d**2 + neg_se**2, 0.0), axis=1)
    typical = jnp.maximum(
        jnp.maximum(_weighted_mean_axis1(drive_abs, point_mask.astype(dtype)), _weighted_mean_axis1(sensor_abs, point_mask.astype(dtype))),
        jnp.maximum(fixed_p, 1.0),
    )
    if dimensions == 3:
        typical = jnp.maximum(typical, fixed_s)
        penalties = penalties + neg_s**2
    penalties = penalties / (typical * typical)

    center, radius = anchors[fixed_anchor_primary], fixed_p
    if dimensions == 2:
        u = jnp.broadcast_to(jnp.asarray([1.0, 0.0], dtype=dtype), center.shape)
        v = jnp.broadcast_to(jnp.asarray([0.0, 1.0], dtype=dtype), center.shape)
        geom_valid = jnp.ones_like(radius, dtype=bool)
    else:
        delta_c = anchors[fixed_anchor_secondary] - center
        dist, dist_safe, dist_ok = _safe_vector_norm(delta_c, eps=1e-10)
        h = (dist * dist + radius * radius - fixed_s * fixed_s) / (2.0 * dist_safe)
        radius_sq = radius * radius - h * h
        radius, _ = _safe_positive_sqrt(radius_sq, eps=_SAFE_NORM_EPS, fallback=0.0)
        normal = delta_c / dist_safe[:, None]
        center = center + h[:, None] * normal
        temp = jnp.where(jnp.abs(normal[:, :1]) < 0.9, jnp.asarray([[1.0, 0.0, 0.0]], dtype=dtype), jnp.asarray([[0.0, 1.0, 0.0]], dtype=dtype))
        u = jnp.cross(normal, temp)
        _, _, u_init_ok = _safe_vector_norm(u, eps=1e-12)
        u = jnp.where((~u_init_ok)[:, None], jnp.cross(normal, jnp.broadcast_to(jnp.asarray([0.0, 0.0, 1.0], dtype=dtype), u.shape)), u)
        _, u_safe, u_ok = _safe_vector_norm(u, eps=1e-12)
        u = u / u_safe[:, None]
        v = jnp.cross(normal, u)
        _, v_safe, v_ok = _safe_vector_norm(v, eps=1e-12)
        v = v / v_safe[:, None]
        geom_valid = dist_ok & (dist <= fixed_p + fixed_s) & (dist >= jnp.abs(fixed_p - fixed_s)) & (radius_sq >= -1e-10) & u_ok & v_ok

    dd, ds = center - anchors[drive_anchor], center - anchors[sensor_anchor]
    coeffs = _parametric_to_algebraic_coeffs(
        jnp.sum(dd * dd, axis=1) + radius * radius, 2.0 * radius * jnp.sum(u * dd, axis=1), 2.0 * radius * jnp.sum(v * dd, axis=1),
        jnp.sum(ds * ds, axis=1) + radius * radius, 2.0 * radius * jnp.sum(u * ds, axis=1), 2.0 * radius * jnp.sum(v * ds, axis=1),
    )

    x_sq, y_sq = drive_abs * drive_abs, sensor_abs * sensor_abs
    a_c, b_c, c_c, d_c, e_c, f_c = (coeffs[:, i][:, None] for i in range(6))
    algebraic = a_c * x_sq**2 + b_c * x_sq * y_sq + c_c * y_sq**2 + d_c * x_sq + e_c * y_sq + f_c
    gx, gy = 2.0 * a_c * x_sq + b_c * y_sq + d_c, b_c * x_sq + 2.0 * c_c * y_sq + e_c
    denom, _ = _safe_positive_sqrt(gx * gx + gy * gy, eps=1e-24, fallback=1e-12)
    residuals = jnp.where(point_mask, algebraic / denom, jnp.nan)

    if noise_norm_available:
        sx, sy = 2.0 * drive_abs * sigma_drive, 2.0 * sensor_abs * sigma_sensor
        sig_l2, _ = _safe_positive_sqrt((gx / denom) ** 2 * sx**2 + (gy / denom) ** 2 * sy**2, eps=1e-24, fallback=1e-12)
        sig_l2 = jnp.where(point_mask, sig_l2, jnp.nan)
        sig_ok = has_sigma & jnp.all(jnp.where(point_mask, jnp.isfinite(sig_l2), True), axis=1)
        r_norm = jnp.where(sig_ok[:, None], residuals / sig_l2, residuals / l2_scale)
    else:
        r_norm = residuals / l2_scale
    r_norm = jnp.where(point_mask, r_norm, jnp.nan)
    residual_ok = geom_valid & jnp.all(jnp.where(point_mask, jnp.isfinite(residuals) & jnp.isfinite(r_norm), True), axis=1)

    global_scale = (
        _pointwise_scale(jnp.where(residual_ok[:, None], r_norm, jnp.nan).reshape(-1), floor_norm=floor_norm, override_scale=jnp.asarray(jnp.nan, dtype=dtype))
        if pointwise_filtering and pointwise_global_mad
        else jnp.asarray(jnp.nan, dtype=dtype)
    )
    abs_r_masked = jnp.where(point_mask, jnp.abs(r_norm), jnp.nan)

    if pointwise_filtering:
        scale_local = _pointwise_scale(r_norm, floor_norm=floor_norm, override_scale=global_scale, axis=1)
        huber_delta = jnp.maximum(huber_mult * scale_local, 1e-12)
        trim_thresh = jnp.maximum(_POINTWISE_TRIM_K * scale_local, 1e-12)
        losses = _pseudo_huber_loss_jax(r_norm, huber_delta[:, None])
        cost_all = _weighted_mean_axis1(losses, point_mask.astype(dtype))
        if hard_cut:
            trim_band = jnp.maximum(_SMOOTH_POINT_TRIM_BAND * trim_thresh, 1e-6)
            inlier_w = point_mask.astype(dtype) * jax.nn.sigmoid((trim_thresh[:, None] - jnp.abs(r_norm)) / trim_band[:, None])
            inlier_count = jnp.sum(inlier_w, axis=1)
            use_inliers = jax.nn.sigmoid((inlier_count - jnp.minimum(jnp.asarray(_POINTWISE_MIN_INLIERS, dtype=dtype), num_points.astype(dtype))) / _SMOOTH_INLIER_BLEND_BAND)
            cost_unit = use_inliers * _weighted_mean_axis1(losses, inlier_w, min_denom=1e-6) + (1.0 - use_inliers) * cost_all
            inlier_ratio = inlier_count / jnp.maximum(num_points.astype(dtype), 1.0)
        else:
            cost_unit, inlier_ratio = cost_all, jnp.ones_like(cost_all)
        cost = cost_unit * pointwise_cost_weight
        sweep_metric = jnp.maximum(0.0, 1.0 - inlier_ratio) if metric_mode == 1 else (_mad_scale(abs_r_masked, axis=1) if metric_mode == 2 else _nanmedian(abs_r_masked, axis=1))
    else:
        losses = _pseudo_huber_loss_jax(r_norm, jnp.asarray(huber_delta_unfiltered, dtype=dtype)) if robust_loss_unfiltered else r_norm * r_norm
        cost = _weighted_mean_axis1(losses, point_mask.astype(dtype)) * pointwise_cost_weight
        sweep_metric = jnp.full_like(cost, jnp.inf) if metric_mode == 1 else (_mad_scale(abs_r_masked, axis=1) if metric_mode == 2 else _nanmedian(abs_r_masked, axis=1))

    valid = (num_points >= int(min_points)) & residual_ok & jnp.isfinite(cost)
    costs = jnp.where(valid, cost, jnp.asarray(jnp.inf, dtype=dtype))
    metrics = jnp.where(valid, sweep_metric, jnp.asarray(jnp.inf, dtype=dtype))

    keep_mask, use_keep = jnp.ones_like(valid, dtype=bool), jnp.asarray(False)
    if sweep_wise_filtering:
        finite_m = jnp.isfinite(metrics)
        count = jnp.sum(finite_m.astype(jnp.int32))
        m_nan = jnp.where(finite_m, metrics, jnp.nan)
        med = _nanmedian(m_nan)
        sc = _MAD_SCALE * _nanmedian(jnp.abs(m_nan - med))
        sc = jnp.maximum(jnp.where((~jnp.isfinite(sc)) | (sc <= 0.0), _nanmedian(jnp.abs(m_nan)), sc), max(floor_norm, 1e-12))
        thresh = jnp.maximum(med + _SWEEP_WISE_K * sc, 1e-12)
        min_keep = jnp.maximum(_SWEEP_WISE_MIN_KEEP, jnp.ceil(_SWEEP_WISE_MIN_KEEP_RATIO * count.astype(dtype)).astype(jnp.int32))
        sorted_m = jnp.sort(jnp.where(finite_m, metrics, jnp.inf))
        relaxed = sorted_m[jnp.clip(min_keep - 1, 0, int(sorted_m.shape[0]) - 1)]
        thresh = jnp.where(jnp.sum((metrics <= thresh) & finite_m) < min_keep, jnp.maximum(thresh, relaxed), thresh)
        keep_mask = metrics <= thresh
        use_keep = (count > 0) & jnp.any(keep_mask & finite_m)

    accepted = valid & jnp.where(use_keep, keep_mask, jnp.ones_like(keep_mask, dtype=bool))
    weights = accepted.astype(dtype)
    weighted_costs = jnp.where(accepted, jnp.where(jnp.isfinite(costs), costs, 0.0) + penalties, 0.0)
    total = jnp.sum(weighted_costs * (weights / jnp.maximum(jnp.sum(weights), 1.0)))
    return jnp.where(jnp.sum(accepted.astype(jnp.int32)) < int(min_sweeps_after_trim), _UNDERCONSTRAINED_PENALTY, total)


_COMPILED_VALUE_AND_GRAD = jax.jit(jax.value_and_grad(_objective_core), static_argnames=_STATIC_ARGNAMES) if _JAX_AVAILABLE else None
_COMPILED_VALUE = jax.jit(_objective_core, static_argnames=_STATIC_ARGNAMES) if _JAX_AVAILABLE else None


def _build_compiled(cost_fn: EllipseCostFunction, lb: np.ndarray, ub: np.ndarray, *, with_grad: bool):
    compiled = _COMPILED_VALUE_AND_GRAD if with_grad else _COMPILED_VALUE
    if compiled is None or not _can_use_jax_objective(cost_fn):
        return None
    packed = _prepare_sweeps(cost_fn)
    if packed is None:
        return None
    lb_arr, ub_arr = np.asarray(lb, dtype=float).reshape(-1), np.asarray(ub, dtype=float).reshape(-1)
    if lb_arr.size != ub_arr.size:
        return None
    full_size = int(cost_fn.num_anchors) * int(cost_fn.dimensions)
    opt_size = int(anchor_opt_vector_size(cost_fn.machine_type, cost_fn.num_anchors, cost_fn.dimensions))
    if lb_arr.size == full_size:
        constraint_mode = _ANCHOR_OPT_MODE_FULL
    elif lb_arr.size == opt_size:
        constraint_mode = int(anchor_opt_constraint_mode(cost_fn.machine_type, cost_fn.num_anchors, cost_fn.dimensions))
    else:
        return None

    _, _, huber_mult, hard_cut = cost_fn._pointwise_stage_settings()
    kwargs = {
        "num_anchors": int(cost_fn.num_anchors),
        "dimensions": int(cost_fn.dimensions),
        "constraint_mode": int(constraint_mode),
        "pointwise_filtering": bool(cost_fn.pointwise_filtering),
        "pointwise_global_mad": bool(cost_fn.pointwise_global_mad),
        "sweep_wise_filtering": bool(cost_fn.sweep_wise_filtering),
        "noise_norm_available": bool(cost_fn._noise_norm_available),
        "robust_loss_unfiltered": bool(cost_fn.robust_loss),
        "hard_cut": bool(hard_cut),
        "metric_mode": _metric_mode_code(cost_fn.sweep_metric),
        "pointwise_cost_weight": float(cost_fn.pointwise_cost_weight),
        "l2_scale": float(max(cost_fn._l2_scale, 1.0)),
        "min_points": int(cost_fn.min_points),
        "min_sweeps_after_trim": int(cost_fn._min_sweeps_after_trim),
        "huber_delta_unfiltered": float(cost_fn.huber_delta),
        "floor_norm": float(cost_fn._pointwise_sigma_floor_norm),
        "huber_mult": float(huber_mult),
    }
    packed_args = tuple(
        jnp.asarray(x)
        for x in (
            packed.fixed_anchor_primary, packed.fixed_delta_primary, packed.fixed_anchor_secondary,
            packed.fixed_delta_secondary, packed.drive_anchor, packed.sensor_anchor, packed.l_drive,
            packed.l_sensor, packed.sigma_drive, packed.sigma_sensor, packed.point_mask, packed.has_sigma,
            packed.num_points, lb_arr, ub_arr,
        )
    )

    if with_grad:
        def _wrapped_vg(anchor_vec: np.ndarray) -> Tuple[float, np.ndarray]:
            x_np = np.clip(np.asarray(anchor_vec, dtype=float).reshape(-1), lb_arr, ub_arr)
            val, grad = compiled(jnp.asarray(x_np), *packed_args, **kwargs)
            return float(val), np.asarray(grad, dtype=float).reshape(-1)
        return _wrapped_vg

    def _wrapped_v(anchor_vec: np.ndarray) -> float:
        x_np = np.clip(np.asarray(anchor_vec, dtype=float).reshape(-1), lb_arr, ub_arr)
        return float(compiled(jnp.asarray(x_np), *packed_args, **kwargs))
    return _wrapped_v


def build_compiled_value_and_grad(
    cost_fn: EllipseCostFunction, lb: np.ndarray, ub: np.ndarray
) -> Optional[Callable[[np.ndarray], Tuple[float, np.ndarray]]]:
    return _build_compiled(cost_fn, lb, ub, with_grad=True)


def build_compiled_objective(
    cost_fn: EllipseCostFunction, lb: np.ndarray, ub: np.ndarray
) -> Optional[Callable[[np.ndarray], float]]:
    return _build_compiled(cost_fn, lb, ub, with_grad=False)
