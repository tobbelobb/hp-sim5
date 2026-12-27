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

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

from autocal.pose_observations import accepted_extra_ranges
from autocal.probes.material import ProbeCoordinates, ProbeRow
from autocal.range_model import fit_point_positions
from autocal.swivel_pulley import line_geometry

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


@dataclass(frozen=True)
class ProbeGeometry:
    """One pose and linearization per level, shared by every step selection."""
    coordinates: ProbeCoordinates
    positions: np.ndarray
    directions: np.ndarray
    rope_mm_per_n: np.ndarray
    support_mm_per_n: np.ndarray
    loaded: bool

    def step(self, row, i, d_force, dm):
        """Linearize the sensor response around the configured rope compliance."""
        held = row.held
        if len(held) < self.positions.shape[1] or row.sensor in held:
            return None
        context = dict(unit=self.directions[i], sensor=row.sensor, held_idx=held, d_force=d_force,
                       dm_held=dm[held], c_rope=self.rope_mm_per_n[i], c_struct=self.support_mm_per_n)
        result = _evaluate_step_compatibility(**context)
        if result is None:
            return None
        prediction, slope = result
        if abs(slope) < _MIN_STEP_SENSITIVITY_MM:
            return None
        return prediction - slope, slope, context


def probe_geometry(dataset, anchors, offsets, row: ProbeRow, material, model, *, swivel, reference_ea_n):
    """Fit the replayed material directly. Never apply the trace correction twice.

    Older probes can lack the weight or a constant-force command needed to
    solve equilibrium. Keep their geometric approximation explicit. A loaded
    home cannot be reconstructed from such incomplete command records.
    """
    coordinates = material.coordinates(model, row)
    n, dims = anchors.shape
    config = dataset["config"]["m666_before_data_collection"]
    sweep = dataset["sweeps"][row.sweep_idx]
    probe = sweep["metadata"]["compliance_probes"][row.probe_idx]
    # Each probe follows the last point of its own leg. Reversed legs
    # exchange drive and sensor in the canonical sweep. Keep raw travel for
    # winding replay and all force commands, even on an unranged spare.
    baseline = next((point for point in reversed(sweep.get("data_points", []))
                     if int(point.get("source_sensor_anchor", sweep.get("sensor_anchor", row.sensor))) == row.sensor), {})
    measured = np.zeros(n, dtype=bool)
    measured[[*row.held, row.sensor, *accepted_extra_ranges(baseline)]] = True
    constants = probe.get("constant_forces_n") or {}
    known = np.full_like(row.lengths_mm, np.nan)
    for axis in set(range(n)) - {*row.held, row.sensor}:
        value = constants.get(str(axis), constants.get(axis))
        if value is not None:
            known[:, axis] = float(value)
    stretch = None
    weight = 0. if dims == 2 else float(config.get("W", np.nan)) * 9.81
    if np.isfinite(weight) and len(row.held) == dims and np.isfinite(known[0]).sum() + 1 == n - dims:
        stretch = dict(model=model, swivel=swivel, sensors=np.full(len(known), row.sensor),
                       forces=row.forces_n, known=known, passive=0., weight=weight)
    elif model.has_home_tension:
        raise ValueError("Loaded home requires probe weight and constant-force commands")
    ranges = np.where(measured, coordinates.material_mm, np.nan)
    positions, _ = fit_point_positions(anchors, ranges, offsets, stretch=stretch, swivel=swivel)
    distances, directions = line_geometry(anchors, positions, swivel=swivel)
    rope, _ = model.span_compliance_components(distances, reference_ea_n=reference_ea_n)
    support = np.array([model.structural_compliance(i) for i in range(n)])
    return ProbeGeometry(coordinates, positions, directions, rope, support, stretch is not None)


def _step_system(unit, held_idx, compliance, *, ridge=0.):
    held = unit[list(held_idx)]
    inverse = 1. / compliance[list(held_idx)]
    stiffness = (held.T * inverse) @ held
    if ridge:
        stiffness += ridge * np.eye(stiffness.shape[0])
    return held, inverse, stiffness


def _step_response(unit, sensor, d_force, dm_held, compliance, system):
    """Solve held-line equilibrium and predict the change in sensor material."""
    held, inverse, stiffness = system
    rhs = d_force * unit[sensor] - held.T @ (inverse * dm_held)
    dp = np.linalg.solve(stiffness, rhs)
    return float(-unit[sensor] @ dp - compliance[sensor] * d_force), dp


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
    system = _step_system(unit, held_idx, c_total)
    u_held, inv_c_held, k_sys = system
    eigs = np.linalg.eigvalsh(k_sys)
    if not np.all(np.isfinite(eigs)) or eigs[0] <= 0.0 or (eigs[-1] / eigs[0]) > _MAX_STIFFNESS_COND:
        return None
    try:
        pred, dp = _step_response(unit, sensor, d_force, dm_held, c_total, system)
        # Exact derivative w.r.t. k_rope holding c_struct fixed:
        #   d(K_sys)/dk * dp + K_sys * d(dp)/dk + d/dk(sum_h dm_h/c_h u_h) = 0
        #   => K_sys * d(dp)/dk = sum_h (c_rope_h / c_h) * dT_h * u_h, where dT_h = (u_h.dp + dm_h) / c_h.
        dt_held = (u_held @ dp + dm_held) * inv_c_held
        rhs_dk = u_held.T @ ((c_rope[list(held_idx)] * inv_c_held) * dt_held)
        d_dp_dk = np.linalg.solve(k_sys, rhs_dk)
    except np.linalg.LinAlgError:
        return None
    b_rope = float(-unit[sensor] @ d_dp_dk - c_rope[sensor] * d_force)
    if not (np.isfinite(pred) and np.isfinite(b_rope)):
        return None
    return pred, b_rope
