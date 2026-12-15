"""Anchor gauge parameterization, bounds, and constraint-circle geometry."""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple, Union

import numpy as np
from numpy.linalg import norm

from autocal.sweep_types import MachineType

_ANCHOR_OPT_MODE_FULL = 0
_ANCHOR_OPT_MODE_SLIDEPRINTER_AX0 = 1
# Hangprinter frame convention: origin at home, top anchor straight above it
# (top x = y = 0) and anchor A on the negative Y axis (A.x = 0).
_ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP = 2
_STRICT_SIGN_EPS_MM = 1e-6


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
    """Constraint circle for 2D (Slideprinter): one fixed cable."""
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
    """Constraint circle for 3D: intersection of two fixed-cable spheres."""
    anchors = np.asarray(anchors, dtype=float)
    if anchors.ndim != 2 or anchors.shape[1] != 3:
        raise ValueError("anchors must be of shape (N, 3) for 3D computation")
    if len(fixed_anchor_indices) != 2 or len(fixed_lengths) != 2:
        raise ValueError("3D constraint requires exactly two fixed anchors and lengths")
    j, k = fixed_anchor_indices
    L_j, L_k = float(fixed_lengths[0]), float(fixed_lengths[1])
    A_j, A_k = anchors[j], anchors[k]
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
    temp = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(normal, temp)
    u_norm = norm(u)
    if u_norm < 1e-12:
        u = np.cross(normal, np.array([0.0, 0.0, 1.0]))
        u_norm = norm(u)
    if u_norm < 1e-12:
        return None
    u = u / u_norm
    v = np.cross(normal, u)
    v_norm = norm(v)
    if v_norm < 1e-12:
        return None
    return ConstraintCircle(center=center, radius=float(np.sqrt(max(r_sq, 0.0))), u=u, v=v / v_norm, normal=normal)


def anchor_opt_constraint_mode(machine_type: Union[str, MachineType], n_anchors: int, dims: int) -> int:
    mt = machine_type.value if isinstance(machine_type, MachineType) else str(machine_type)
    if mt == "slideprinter" and int(n_anchors) == 3 and int(dims) == 2:
        return _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0
    if mt in ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced") and int(n_anchors) in (4, 5) and int(dims) == 3:
        return _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP
    return _ANCHOR_OPT_MODE_FULL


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
        rot = float(-np.pi / 2 - np.arctan2(float(ref_xy[1]), float(ref_xy[0])))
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
    full_size = int(n_anchors) * int(dims)
    mode = anchor_opt_constraint_mode(machine_type, n_anchors, dims)
    if mode == _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0:
        return full_size - 1
    if mode == _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP:
        return full_size - 3
    return full_size


def get_anchor_bounds(machine_type: Union[str, MachineType]) -> Tuple[np.ndarray, np.ndarray]:
    """Return lower/upper anchor bounds for a machine type."""
    mt = machine_type.value if isinstance(machine_type, MachineType) else str(machine_type)
    eps = float(_STRICT_SIGN_EPS_MM)
    if mt in ("hangprinter_3", "hangprinter_4"):
        lb = np.array([-5000, -5000, -2000, eps, eps, -2000, -5000, eps, -2000, -5000, -5000, eps], dtype=float)
        ub = np.array([5000, -eps, -eps, 5000, 5000, -eps, -eps, 5000, -eps, 5000, 5000, 5000], dtype=float)
        return lb, ub
    if mt in ("hangprinter_5", "hangprinter_5_pulley_reduced"):
        lb, ub = np.full((5, 3), -5000.0), np.full((5, 3), 5000.0)
        lb[:4, 2], ub[:4, 2] = -2000.0, -eps
        ub[0, 1] = ub[3, 0] = -eps
        lb[1, 0] = lb[2, 1] = lb[4, 2] = eps
        return lb.ravel(), ub.ravel()
    bounds = {
        "slideprinter": ([-2000, -2000] * 3, [2000, 2000] * 3),
        "cubecorners": ([-5000, -5000, -2000] * 8, [5000, 5000, 5000] * 8),
        "skycam": ([-10000, -10000, 2000] * 4, [10000, 10000, 10000] * 4),
    }
    if mt not in bounds:
        raise ValueError(f"Unknown machine type: {machine_type}")
    return np.array(bounds[mt][0], dtype=float), np.array(bounds[mt][1], dtype=float)


def get_anchor_opt_bounds(
    machine_type: Union[str, MachineType], n_anchors: int, dims: int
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
        def reduced(bound):
            mat = np.asarray(bound, dtype=float).reshape(int(n_anchors), int(dims))
            return np.r_[mat[0, 1:], mat[1:-1].ravel(), mat[-1, 2]]
        return reduced(lb), reduced(ub)
    return np.asarray(lb, dtype=float), np.asarray(ub, dtype=float)


def anchors_vec_to_matrix(vec: np.ndarray, n_anchors: int, dims: int) -> np.ndarray:
    return np.asarray(vec, dtype=float).reshape(n_anchors, dims)


def anchors_matrix_to_vec(matrix: np.ndarray) -> np.ndarray:
    return np.asarray(matrix, dtype=float).ravel()


def anchor_opt_vec_to_matrix(
    vec: np.ndarray, machine_type: Union[str, MachineType], n_anchors: int, dims: int
) -> np.ndarray:
    """Convert an optimizer vector to a full (N, D) anchor matrix."""
    arr = np.asarray(vec, dtype=float)
    if arr.ndim == 2:
        if arr.shape != (int(n_anchors), int(dims)):
            raise ValueError(f"Expected anchor matrix shape {(n_anchors, dims)}, got {arr.shape}")
        return arr.copy()
    flat = arr.reshape(-1)
    full_size = int(n_anchors) * int(dims)
    mode = anchor_opt_constraint_mode(machine_type, n_anchors, dims)
    opt_size = anchor_opt_vector_size(machine_type, n_anchors, dims)
    if flat.size == full_size:
        return flat.reshape(int(n_anchors), int(dims))
    if flat.size != opt_size:
        raise ValueError(f"Expected anchor vector of size {opt_size} or {full_size}, got {flat.size}")
    if mode == _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0:
        full = np.empty(full_size, dtype=float)
        full[0] = 0.0
        full[1:] = flat
        return full.reshape(int(n_anchors), int(dims))
    if mode == _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP:
        anchors = np.zeros((int(n_anchors), 3))
        anchors[0, 1:] = flat[:2]
        anchors[1:-1] = flat[2:-1].reshape(-1, 3)
        anchors[-1, 2] = flat[-1]
        return anchors
    return flat.reshape(int(n_anchors), int(dims))


def anchors_matrix_to_opt_vec(matrix: np.ndarray, machine_type: Union[str, MachineType]) -> np.ndarray:
    """Convert an anchor matrix to optimizer coordinates."""
    anchors = np.asarray(matrix, dtype=float)
    if anchors.ndim != 2:
        raise ValueError(f"Expected anchor matrix, got shape {anchors.shape}")
    mode = anchor_opt_constraint_mode(machine_type, anchors.shape[0], anchors.shape[1])
    if mode == _ANCHOR_OPT_MODE_SLIDEPRINTER_AX0:
        return canonicalize_anchor_gauge(machine_type, anchors).ravel()[1:]
    if mode == _ANCHOR_OPT_MODE_HANGPRINTER_VERTICAL_TOP:
        anchors = canonicalize_anchor_gauge(machine_type, anchors)
        return np.r_[anchors[0, 1:], anchors[1:-1].ravel(), anchors[-1, 2]]
    return anchors.ravel()
