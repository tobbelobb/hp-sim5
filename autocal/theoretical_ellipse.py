from __future__ import annotations

"""Forward model for predicting ellipses from anchor geometry and sweep roles."""

from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple, Union

import numpy as np
from numpy.linalg import norm

from autocal.ellipse_fitting import ellipse_geometric_params
from autocal.sweep_types import MachineType, Sweep


@dataclass
class ConstraintCircle:
    """A circle in 2D or 3D space representing the effector's constrained path."""

    center: np.ndarray
    radius: float
    u: np.ndarray
    v: np.ndarray
    normal: np.ndarray


def compute_constraint_circle_2d(
    anchors: np.ndarray, fixed_anchor_idx: int, fixed_length: float
) -> ConstraintCircle:
    """With one cable fixed, the effector moves on a circle centered at that anchor."""
    anchors = np.asarray(anchors, dtype=float)
    if anchors.ndim != 2 or anchors.shape[1] < 2:
        raise ValueError("anchors must be of shape (N, 2) or wider for 2D computation")
    return ConstraintCircle(
        center=anchors[fixed_anchor_idx][:2].copy(),
        radius=float(fixed_length),
        u=np.array([1.0, 0.0]),
        v=np.array([0.0, 1.0]),
        normal=np.array([0.0, 0.0, 1.0]),
    )


def compute_constraint_circle_3d(
    anchors: np.ndarray, fixed_anchor_indices: List[int], fixed_lengths: List[float]
) -> Optional[ConstraintCircle]:
    """With two cables fixed, the effector moves on the intersection of two spheres."""
    anchors = np.asarray(anchors, dtype=float)
    if anchors.ndim != 2 or anchors.shape[1] != 3:
        raise ValueError("anchors must be of shape (N, 3) for 3D computation")
    if len(fixed_anchor_indices) != 2 or len(fixed_lengths) != 2:
        raise ValueError("3D constraint requires exactly two fixed anchors and lengths")

    A_j, A_k = anchors[fixed_anchor_indices[0]], anchors[fixed_anchor_indices[1]]
    L_j, L_k = float(fixed_lengths[0]), float(fixed_lengths[1])
    d_vec = A_k - A_j
    d = norm(d_vec)
    if d < 1e-10 or d > L_j + L_k or d < abs(L_j - L_k):
        return None
    h = (d**2 + L_j**2 - L_k**2) / (2 * d)
    r_sq = L_j**2 - h**2
    if r_sq < -1e-10:
        return None
    normal = d_vec / d
    center = A_j + h * normal
    u = np.cross(normal, np.eye(3)[int(np.argmin(np.abs(normal)))])
    u_norm = norm(u)
    if u_norm < 1e-12:
        return None
    u = u / u_norm
    v = np.cross(normal, u)
    v_norm = norm(v)
    if v_norm < 1e-12:
        return None
    return ConstraintCircle(center=center, radius=float(np.sqrt(max(r_sq, 0.0))), u=u, v=v / v_norm, normal=normal)


def squared_length_coefficients(circle: ConstraintCircle, anchor: np.ndarray) -> Tuple[float, float, float]:
    """Compute coefficients K, M, N for L²(φ) = K + M·cos(φ) + N·sin(φ)."""
    d = circle.center.shape[0]
    delta = circle.center - np.asarray(anchor, dtype=float)[:d]
    return (
        float(np.dot(delta, delta) + circle.radius**2),
        float(2 * circle.radius * np.dot(circle.u[:d], delta)),
        float(2 * circle.radius * np.dot(circle.v[:d], delta)),
    )


def parametric_to_algebraic_ellipse(
    K_d: float, M_d: float, N_d: float, K_s: float, M_s: float, N_s: float,
) -> np.ndarray:
    """Convert parametric L² expressions to normalized algebraic ellipse coefficients."""
    det = M_d * N_s - N_d * M_s
    if abs(det) < 1e-10:
        cand1, cand2 = np.array([M_s, -M_d], dtype=float), np.array([N_s, -N_d], dtype=float)
        P, Q = (float(cand2[0]), float(cand2[1])) if float(np.dot(cand2, cand2)) > float(np.dot(cand1, cand1)) else (float(cand1[0]), float(cand1[1]))
        if not (np.isfinite(P) and np.isfinite(Q)) or (abs(P) + abs(Q) < 1e-12):
            P, Q = 1.0, 0.0
        norm_pq = float(np.hypot(P, Q))
        if norm_pq > 1e-12:
            P, Q = P / norm_pq, Q / norm_pq
        return np.array([0.0, 0.0, 0.0, P, Q, -(P * float(K_d) + Q * float(K_s))], dtype=float)

    A, B, C = N_s**2 + M_s**2, -2 * (N_s * N_d + M_s * M_d), N_d**2 + M_d**2
    coeffs = np.array([
        A, B, C,
        -2 * A * K_d - B * K_s,
        -2 * C * K_s - B * K_d,
        A * K_d**2 + B * K_d * K_s + C * K_s**2 - det**2,
    ], dtype=float)
    abc_norm = norm(coeffs[:3])
    return coeffs / abc_norm if abc_norm > 1e-10 else coeffs


def predict_ellipse_coefficients(
    anchors: np.ndarray, fixed_anchor_indices: List[int], fixed_lengths: List[float],
    drive_anchor_idx: int, sensor_anchor_idx: int, dimensions: int = 3,
) -> Optional[np.ndarray]:
    """Predict algebraic ellipse coefficients for a sweep configuration."""
    anchors = np.asarray(anchors, dtype=float)
    if dimensions == 2:
        if len(fixed_anchor_indices) != 1:
            raise ValueError("2D case requires exactly one fixed anchor")
        circle = compute_constraint_circle_2d(anchors, fixed_anchor_indices[0], fixed_lengths[0])
    else:
        circle = compute_constraint_circle_3d(anchors, fixed_anchor_indices, fixed_lengths)
    if circle is None:
        return None
    return parametric_to_algebraic_ellipse(
        *squared_length_coefficients(circle, anchors[drive_anchor_idx]),
        *squared_length_coefficients(circle, anchors[sensor_anchor_idx]),
    )


def predict_ellipse_geometry(
    anchors: np.ndarray, fixed_anchor_indices: List[int], fixed_lengths: List[float],
    drive_anchor_idx: int, sensor_anchor_idx: int, dimensions: int = 3,
) -> Optional[Tuple[Tuple[float, float], Tuple[float, float], float]]:
    """Predict canonical (center, (a, b), θ) tuple for a sweep configuration."""
    coeffs = predict_ellipse_coefficients(
        anchors, fixed_anchor_indices, fixed_lengths, drive_anchor_idx, sensor_anchor_idx, dimensions,
    )
    return None if coeffs is None else ellipse_geometric_params(coeffs)


def predict_ellipses_for_dataset(
    anchors: np.ndarray, sweeps: Iterable[Union[Sweep, Dict]], dimensions: int
) -> List[Dict[str, object]]:
    """Predict ellipse coefficients for all sweeps in a dataset."""
    anchors = np.asarray(anchors, dtype=float)
    predictions: List[Dict[str, object]] = []
    for sweep in sweeps:
        if isinstance(sweep, Sweep):
            sweep_id, fixed_indices, fixed_deltas = sweep.id, list(sweep.fixed_anchors), list(sweep.fixed_lengths)
            drive_idx, sensor_idx = sweep.drive_anchor, sweep.sensor_anchor
        else:
            sweep_id = sweep.get("id", "")
            fixed_indices, fixed_deltas = list(sweep.get("fixed_anchors", [])), list(sweep.get("fixed_lengths", []))
            drive_idx, sensor_idx = sweep.get("drive_anchor"), sweep.get("sensor_anchor")
        fixed_lengths = [norm(anchors[idx]) + delta for idx, delta in zip(fixed_indices, fixed_deltas)]
        coeffs = predict_ellipse_coefficients(anchors, fixed_indices, fixed_lengths, drive_idx, sensor_idx, dimensions)
        if coeffs is None:
            predictions.append({"sweep_id": sweep_id, "coefficients": None, "valid": False})
        else:
            predictions.append({"sweep_id": sweep_id, "coefficients": dict(zip("ABCDEF", coeffs)), "valid": True})
    return predictions


_ANCHOR_OPT_MODE_FULL = 0
_ANCHOR_OPT_MODE_SLIDEPRINTER_AX0 = 1
# Hangprinter frame convention: origin at home, top anchor straight above it
# (top x = y = 0) and anchor A on the negative Y axis (A.x = 0). Every low anchor
# has its own height. Length changes from home leave a rotation about home
# unobservable; these three coordinates fix it. Home at the origin, with the
# first `dims` lines' home offsets at zero, fixes translation.
_ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP = 2
_STRICT_SIGN_EPS_MM = 1e-6


def _hangprinter_4_anchor_bounds() -> Tuple[np.ndarray, np.ndarray]:
    """Canonical hangprinter_4 bounds excluding mirrored anchor layouts."""
    eps = float(_STRICT_SIGN_EPS_MM)
    lb = np.full((4, 3), -5000.0)
    ub = np.full((4, 3), 5000.0)
    lb[:3, 2], ub[:3, 2] = -2000.0, -eps
    ub[0, 1] = ub[2, 0] = -eps
    lb[1, 0] = lb[1, 1] = lb[2, 1] = lb[3, 2] = eps
    return lb.ravel(), ub.ravel()


def _machine_name(machine_type: Union[str, MachineType]) -> str:
    return machine_type.value if isinstance(machine_type, MachineType) else str(machine_type)


def _slideprinter_ax0_gauge_enabled(machine_type: Union[str, MachineType], n_anchors: int, dims: int) -> bool:
    return _machine_name(machine_type) == "slideprinter" and int(n_anchors) == 3 and int(dims) == 2


def _hangprinter_ax0_gauge_enabled(machine_type: Union[str, MachineType], n_anchors: int, dims: int) -> bool:
    return (
        _machine_name(machine_type) in ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced")
        and int(n_anchors) in (4, 5)
        and int(dims) == 3
    )


def anchor_opt_constraint_mode(machine_type: Union[str, MachineType], n_anchors: int, dims: int) -> int:
    if _slideprinter_ax0_gauge_enabled(machine_type, n_anchors, dims):
        return _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0
    if _hangprinter_ax0_gauge_enabled(machine_type, n_anchors, dims):
        return _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP
    return _ANCHOR_OPT_MODE_FULL


def _reduce_hangprinter(arr: np.ndarray) -> np.ndarray:
    return np.r_[arr[0, 1:], arr[1:-1].ravel(), arr[-1, 2]]


def _rotate_top_vertical(anchors: np.ndarray) -> np.ndarray:
    """Rotate about the origin so the last (top) anchor lies on the +Z axis."""
    top = anchors[-1] / np.linalg.norm(anchors[-1])
    axis = np.cross(top, [0.0, 0.0, 1.0])
    cos = float(top[2])
    if cos <= -1.0 + 1e-12:
        return anchors * np.array([1.0, -1.0, -1.0])
    skew = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return anchors @ (np.eye(3) + skew + skew @ skew / (1.0 + cos)).T


def _canonicalize_xy_gauge(anchors: np.ndarray, *, orient_idx: int) -> np.ndarray:
    out = np.asarray(anchors, dtype=float).copy()
    if out.ndim != 2 or out.shape[1] < 2 or out.shape[0] <= 0:
        return out
    ref_xy = out[0, :2]
    if float(np.linalg.norm(ref_xy)) > 1e-12:
        rot = -np.pi / 2 - float(np.arctan2(ref_xy[1], ref_xy[0]))
        c, s = float(np.cos(rot)), float(np.sin(rot))
        out[:, :2] = out[:, :2] @ np.array([[c, -s], [s, c]], dtype=float).T
    if int(orient_idx) < out.shape[0] and out[int(orient_idx), 0] < 0.0:
        out[:, 0] *= -1.0
    return out


def canonicalize_anchor_gauge(machine_type: Union[str, MachineType], anchors: np.ndarray) -> np.ndarray:
    """Fix unobservable rotation/reflection gauges for reduced optimizer layouts."""
    anchors = np.asarray(anchors, dtype=float)
    mode = anchor_opt_constraint_mode(machine_type, anchors.shape[0], anchors.shape[1])
    if mode == _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0:
        return _canonicalize_xy_gauge(anchors, orient_idx=1)
    if mode == _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP:
        return _canonicalize_xy_gauge(_rotate_top_vertical(anchors), orient_idx=1)
    return anchors.copy()


def anchor_opt_vector_size(machine_type: Union[str, MachineType], n_anchors: int, dims: int) -> int:
    """Return the optimizer vector length for this anchor layout."""
    dropped = {_ANCHOR_OPT_MODE_SLIDEPRINTER_AX0: 1, _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP: 3}
    return int(n_anchors) * int(dims) - dropped.get(anchor_opt_constraint_mode(machine_type, n_anchors, dims), 0)


_SIMPLE_BOUNDS = {
    "slideprinter": ([-2000, -2000] * 3, [2000, 2000] * 3),
    "cubecorners": ([-5000, -5000, -2000] * 8, [5000, 5000, 5000] * 8),
    "skycam": ([-10000, -10000, 2000] * 4, [10000, 10000, 10000] * 4),
}


def get_anchor_bounds(machine_type: Union[str, MachineType]) -> Tuple[np.ndarray, np.ndarray]:
    """Return lower/upper anchor bounds for a machine type."""
    mt = _machine_name(machine_type)
    if mt in ("hangprinter_3", "hangprinter_4"):
        return _hangprinter_4_anchor_bounds()
    if mt in ("hangprinter_5", "hangprinter_5_pulley_reduced"):
        lb, ub = np.full((5, 3), -5000.0), np.full((5, 3), 5000.0)
        lb[:4, 2], ub[:4, 2] = -2000.0, -_STRICT_SIGN_EPS_MM
        ub[0, 1] = ub[3, 0] = -_STRICT_SIGN_EPS_MM
        lb[1, 0] = lb[2, 1] = lb[4, 2] = _STRICT_SIGN_EPS_MM
        return lb.ravel(), ub.ravel()
    if mt not in _SIMPLE_BOUNDS:
        raise ValueError(f"Unknown machine type: {machine_type}")
    lb, ub = _SIMPLE_BOUNDS[mt]
    return np.array(lb, dtype=float), np.array(ub, dtype=float)


def get_anchor_opt_bounds(
    machine_type: Union[str, MachineType], n_anchors: int, dims: int,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return optimizer bounds for the reduced anchor parameterization."""
    lb, ub = get_anchor_bounds(machine_type)
    mode = anchor_opt_constraint_mode(machine_type, n_anchors, dims)
    if mode == _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0:
        bound_mat = np.maximum(
            np.abs(np.asarray(lb, dtype=float).reshape(int(n_anchors), int(dims))),
            np.abs(np.asarray(ub, dtype=float).reshape(int(n_anchors), int(dims))),
        )
        max_norm = float(np.max(np.linalg.norm(bound_mat, axis=1))) if bound_mat.size else 1.0
        if not np.isfinite(max_norm) or max_norm <= 0.0:
            max_norm = float(np.max(bound_mat)) if bound_mat.size else 1.0
        opt_size = anchor_opt_vector_size(machine_type, n_anchors, dims)
        return np.full(opt_size, -max_norm, dtype=float), np.full(opt_size, max_norm, dtype=float)
    if mode == _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP:
        shape = (int(n_anchors), int(dims))
        return _reduce_hangprinter(np.asarray(lb, dtype=float).reshape(shape)), _reduce_hangprinter(np.asarray(ub, dtype=float).reshape(shape))
    return np.asarray(lb, dtype=float), np.asarray(ub, dtype=float)


def anchors_vec_to_matrix(vec: np.ndarray, n_anchors: int, dims: int) -> np.ndarray:
    """Convert flat anchor vector to (N, D) matrix."""
    return np.asarray(vec, dtype=float).reshape(n_anchors, dims)


def anchors_matrix_to_vec(matrix: np.ndarray) -> np.ndarray:
    """Convert (N, D) anchor matrix to flat vector."""
    return np.asarray(matrix, dtype=float).ravel()


def anchor_opt_vec_to_matrix(
    vec: np.ndarray, machine_type: Union[str, MachineType], n_anchors: int, dims: int,
) -> np.ndarray:
    """Convert an optimizer vector (reduced or full) to a full `(N, D)` anchor matrix."""
    n, d = int(n_anchors), int(dims)
    arr = np.asarray(vec, dtype=float)
    if arr.ndim == 2:
        if arr.shape != (n, d):
            raise ValueError(f"Expected anchor matrix shape {(n_anchors, dims)}, got {arr.shape}")
        return arr.copy()
    flat = arr.reshape(-1)
    full_size = n * d
    if flat.size == full_size:
        return flat.reshape(n, d)
    mode = anchor_opt_constraint_mode(machine_type, n, d)
    opt_size = anchor_opt_vector_size(machine_type, n, d)
    if flat.size != opt_size:
        raise ValueError(f"Expected anchor vector of size {opt_size} or {full_size}, got {flat.size}")
    if mode == _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0:
        return np.r_[0.0, flat].reshape(n, d)
    if mode == _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP:
        anchors = np.zeros((n, 3))
        anchors[0, 1:], anchors[1:-1], anchors[-1, 2] = flat[:2], flat[2:-1].reshape(-1, 3), flat[-1]
        return anchors
    return flat.reshape(n, d)


def anchors_matrix_to_opt_vec(matrix: np.ndarray, machine_type: Union[str, MachineType]) -> np.ndarray:
    """Convert an anchor matrix to optimizer coordinates."""
    anchors = np.asarray(matrix, dtype=float)
    if anchors.ndim != 2:
        raise ValueError(f"Expected anchor matrix, got shape {anchors.shape}")
    mode = anchor_opt_constraint_mode(machine_type, anchors.shape[0], anchors.shape[1])
    if mode == _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0:
        return canonicalize_anchor_gauge(machine_type, anchors).ravel()[1:]
    if mode == _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP:
        return _reduce_hangprinter(canonicalize_anchor_gauge(machine_type, anchors))
    return anchors.ravel()
