"""Line stiffness / compliance estimation from fixed-pose force-step probes.

At the end of a sweep pass, all held lines (fixed + drive + forbidden-force) stay
in position mode while the sensor motor steps its commanded force by dF (and any
other force-mode lines keep constant force, dT = 0). With per-axis compliance
    c_i = (U_i * d_i + Y_i) / (EA_cfg * U_i^2 * N_i),
and scaled compliance factor k = EA_cfg / EA_true, each held line obeys
    u_h . dp = -dm_h - k * c_h * dT_h  =>  dT_h = -(1 / (k * c_h)) * (u_h . dp + dm_h).
Substituting into static equilibrium (sum_h u_h * dT_h + u_s * dF = 0) yields the
exact d x d elastic compatibility system (valid for both determinate and redundant
held lines):
    K_sys @ dp = k * dF * u_s - sum_h (1 / c_h) * dm_h * u_h,
    K_sys = sum_h (1 / c_h) * (u_h u_h^T),
so dp = P + k * Q is strictly affine in k, and the sensor's unstretched material
length change satisfies
    dm_s_rest = -u_s . dp - k * c_s * dF = a + k * b.
Collecting (a, b, dm_s_rest) across well-conditioned probe steps gives a robust
least-squares estimate of k and the measured axial stiffness EA_meas = EA_cfg / k.
"""
from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

import numpy as np

from autocal.swivel_pulley import home_line_lengths, line_geometry

_MAX_STIFFNESS_COND = 1e4
_MIN_STEP_SENSITIVITY_MM = 1e-3


def _line_description(dataset: dict) -> Optional[Tuple[float, np.ndarray, np.ndarray, np.ndarray]]:
    config = dataset.get("config") or {}
    m666 = config.get("m666_before_data_collection") or {}
    num_anchors = int(dataset.get("num_anchors", 0))
    if num_anchors <= 0:
        return None
    try:
        stiffness = float(m666["S"])
        strands = np.broadcast_to(np.asarray(m666.get("N", 1.0), dtype=float), (num_anchors,)).copy()
        advantage = np.broadcast_to(np.asarray(m666.get("U", 1.0), dtype=float), (num_anchors,)).copy()
        extra = np.broadcast_to(np.asarray(m666.get("Y", 0.0), dtype=float), (num_anchors,)).copy()
    except (KeyError, TypeError, ValueError):
        return None
    if (
        not np.isfinite(stiffness)
        or stiffness <= 0.0
        or not np.all(np.isfinite(strands) & (strands > 0.0))
        or not np.all(np.isfinite(advantage) & (advantage > 0.0))
        or not np.all(np.isfinite(extra) & (extra >= 0.0))
    ):
        return None
    return stiffness, strands, advantage, extra


def _structural_compliance_array(dataset: dict, num_anchors: int) -> np.ndarray:
    """Configured per-axis L3 series structural compliance (mm/N), defaulting to zeros."""
    config = dataset.get("config") or {}
    m666 = config.get("m666_before_data_collection") or {}
    raw = m666.get("structural_compliance")
    if raw is None:
        return np.zeros(num_anchors, dtype=float)
    arr = np.broadcast_to(np.asarray(raw, dtype=float), (num_anchors,)).copy()
    if not np.all(np.isfinite(arr) & (arr >= 0.0)):
        raise ValueError("structural_compliance in m666_before_data_collection must be finite and >= 0")
    return arr


def _position_at_lengths(
    anchors: np.ndarray,
    length_delta_mm: np.ndarray,
    home_offsets_mm: np.ndarray,
    *,
    swivel: Optional[dict] = None,
) -> np.ndarray:
    """Solve effector position from one point's length deltas."""
    anchors = np.asarray(anchors, dtype=float)
    dims = anchors.shape[1]
    absolute = home_line_lengths(anchors, swivel=swivel) + np.asarray(home_offsets_mm, dtype=float) + length_delta_mm
    pos = np.zeros((1, dims), dtype=float)
    damping = 1e-9 * np.eye(dims)
    for _ in range(25):
        dist, dir_to_anchor = line_geometry(anchors, pos, swivel=swivel)
        direction = -dir_to_anchor[0]
        misfit = dist[0] - absolute
        normal = direction.T @ direction + damping
        grad = direction.T @ misfit
        pos = pos - np.linalg.solve(normal, grad)[None, :]
    return pos[0]


def _step_model_inputs(
    anchors: np.ndarray,
    position: np.ndarray,
    sensor: int,
    held: Sequence[int],
    d_lengths: np.ndarray,
    stiffness: float,
    strands: np.ndarray,
    advantage: np.ndarray,
    extra: np.ndarray,
    *,
    swivel: Optional[dict] = None,
    structural_compliance: Optional[np.ndarray] = None,
) -> Optional[Tuple[np.ndarray, List[int], np.ndarray, np.ndarray, np.ndarray]]:
    """Build separate rope (`c_rope`) and structural (`c_struct`) compliance inputs for one probe step.

    `d_lengths` is the step's rest-material increment on every axis (`ProbeMaterial`), not raw
    encoder motion: this function converts nothing.
    """
    dims = anchors.shape[1]
    held_idx = list(held)
    if len(held_idx) < dims or sensor in held_idx:
        return None
    dist, dir_to_anchor = line_geometry(anchors, position[None, :], swivel=swivel)
    distance = dist[0]
    unit = dir_to_anchor[0]  # (N, D) unit vectors from effector toward anchor/exit
    c_rope = (advantage * distance + extra) / (stiffness * (advantage ** 2) * strands)
    if structural_compliance is None:
        c_struct = np.zeros_like(c_rope, dtype=float)
    else:
        c_struct = np.asarray(structural_compliance, dtype=float)
        if c_struct.shape != c_rope.shape:
            return None
    if not (np.all(np.isfinite(c_rope) & (c_rope > 0.0)) and np.all(np.isfinite(c_struct) & (c_struct >= 0.0))):
        return None

    dm_held = np.asarray(d_lengths[held_idx], dtype=float)
    return unit, held_idx, c_rope, c_struct, dm_held


def _evaluate_step_compatibility(
    unit: np.ndarray,
    sensor: int,
    held_idx: Sequence[int],
    d_force: float,
    dm_held: np.ndarray,
    c_rope: np.ndarray,
    c_struct: np.ndarray,
    k_rope: float = 1.0,
) -> Optional[Tuple[float, float]]:
    """Evaluate exact elastic compatibility `(pred_dm_s, d_pred_dk_rope)` under `c_total = k_rope * c_rope + c_struct`.

    `k_rope` scales ONLY rope compliance `c_rope`, leaving L3 structural compliance `c_struct`
    strictly invariant. When `c_struct == 0`, `pred_dm_s(k_rope)` is strictly linear in `k_rope`.
    """
    c_total = float(k_rope) * c_rope + c_struct
    if not np.all(np.isfinite(c_total) & (c_total > 0.0)):
        return None
    inv_c_held = 1.0 / c_total[list(held_idx)]
    u_held = unit[list(held_idx)]  # (H, D)
    k_sys = (u_held.T * inv_c_held[None, :]) @ u_held
    eigs = np.linalg.eigvalsh(k_sys)
    if not np.all(np.isfinite(eigs)) or eigs[0] <= 0.0 or (eigs[-1] / eigs[0]) > _MAX_STIFFNESS_COND:
        return None
    rhs = d_force * unit[sensor] - (u_held.T @ (inv_c_held * dm_held))
    try:
        dp = np.linalg.solve(k_sys, rhs)
        # Exact derivative w.r.t. k_rope holding c_struct fixed:
        #   d(K_sys)/dk * dp + K_sys * d(dp)/dk + d/dk(sum_h dm_h/c_h u_h) = 0
        #   => K_sys * d(dp)/dk = sum_h (c_rope_h / c_h) * dT_h * u_h, where dT_h = (u_h.dp + dm_h) / c_h.
        dt_held = (u_held @ dp + dm_held) * inv_c_held
        rhs_dk = u_held.T @ ((c_rope[list(held_idx)] * inv_c_held) * dt_held)
        d_dp_dk = np.linalg.solve(k_sys, rhs_dk)
    except np.linalg.LinAlgError:
        return None
    pred = float(-unit[sensor] @ dp - c_total[sensor] * d_force)
    b_rope = float(-unit[sensor] @ d_dp_dk - c_rope[sensor] * d_force)
    if not (np.isfinite(pred) and np.isfinite(b_rope)):
        return None
    return pred, b_rope


def _step_terms(
    anchors: np.ndarray,
    position: np.ndarray,
    sensor: int,
    held: Sequence[int],
    d_force: float,
    d_lengths: np.ndarray,
    stiffness: float,
    strands: np.ndarray,
    advantage: np.ndarray,
    extra: np.ndarray,
    *,
    swivel: Optional[dict] = None,
    structural_compliance: Optional[np.ndarray] = None,
) -> Optional[Tuple[float, float]]:
    """Compute linearized `(a, b_rope)` at `k_rope = 1` in `dm_s_rest ~= a + k_rope * b_rope`.

    Uses exact elastic compatibility across all held lines (`c_h = k_rope * c_rope_h + c_struct_h`),
    keeping configured L3 series structural compliance `c_struct` fixed in `a` while `b_rope`
    is strictly the sensitivity to rope compliance `c_rope` (never scaling `c_struct`).
    """
    inputs = _step_model_inputs(
        anchors, position, sensor, held, d_lengths, stiffness, strands, advantage, extra,
        swivel=swivel, structural_compliance=structural_compliance,
    )
    if inputs is None:
        return None
    unit, held_idx, c_rope, c_struct, dm_held = inputs
    evaluated = _evaluate_step_compatibility(unit, sensor, held_idx, d_force, dm_held, c_rope, c_struct, k_rope=1.0)
    if evaluated is None:
        return None
    pred_1, b_rope = evaluated
    a = float(pred_1 - b_rope)
    if not (np.isfinite(a) and np.isfinite(b_rope)) or abs(b_rope) < _MIN_STEP_SENSITIVITY_MM:
        return None
    return a, b_rope
