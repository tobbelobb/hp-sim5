"""Rough anchor positions to start every fit from, for all machine types.

They come from the dataset's motor angles, spool radii and machine type, before any
sweep has been fitted.
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from autocal.sweep_types import MachineConfig, MachineType
from autocal.theoretical_ellipse import canonicalize_anchor_gauge

def _extract_m666(config: Optional[dict]) -> Optional[dict]:
    if not isinstance(config, dict):
        return None
    for key in (
        "m666_adjusted_by_data_collector",
        "m666_before_data_collection",
        "m666",
        "m666_after",
        "m666_before",
    ):
        val = config.get(key)
        if isinstance(val, dict):
            return val
    return None

def _nonzero_axis_array(m666: Optional[dict], key: str, num_axes: int) -> np.ndarray:
    arr = np.asarray(_expand_to_num_axes(m666.get(key) if isinstance(m666, dict) else None, num_axes, 1.0), dtype=float)
    return np.where(np.isfinite(arr) & (np.abs(arr) > 1e-12), arr, 1.0)


def _resolve_mm_per_degree_for_seed(
    dataset: dict, *, num_axes: int, base_radii_mm: Optional[Sequence[float]],
) -> np.ndarray:
    config = dataset.get("config") if isinstance(dataset.get("config"), dict) else {}
    m666 = _extract_m666(config)
    raw_radii = base_radii_mm if (base_radii_mm is not None and len(base_radii_mm) > 0) else (
        m666.get("R") if isinstance(m666, dict) else None
    )
    radii = np.asarray(_expand_to_num_axes(raw_radii, int(num_axes), float("nan")), dtype=float)
    fallback_radius = float(np.nanmedian(radii)) if np.any(np.isfinite(radii)) else 30.0
    if not np.isfinite(fallback_radius) or fallback_radius <= 0.0:
        fallback_radius = 30.0
    radii = np.where(np.isfinite(radii) & (radii > 0.0), radii, fallback_radius)

    mech_adv = _nonzero_axis_array(m666, "U", int(num_axes))
    motor_gear = _nonzero_axis_array(m666, "L", int(num_axes))
    spool_gear = _nonzero_axis_array(m666, "H", int(num_axes))
    with np.errstate(divide="ignore", invalid="ignore"):
        mm_per_degree = (2.0 * np.pi * radii) / ((spool_gear / motor_gear) * mech_adv * 360.0)
    return np.asarray(np.where(np.isfinite(mm_per_degree) & (mm_per_degree > 0.0), mm_per_degree, np.nan), dtype=float)


def _estimate_anchor_distance_from_raw_angles(
    dataset: dict, *, base_radii_mm: Optional[Sequence[float]],
) -> Optional[float]:
    sweeps = dataset.get("sweeps")
    if not isinstance(sweeps, list) or not sweeps:
        return None
    raw_angle_rows = [
        point["raw_angles_deg"]
        for sweep in sweeps if isinstance(sweep, dict) and isinstance(sweep.get("data_points"), list)
        for point in sweep["data_points"]
        if isinstance(point, dict) and isinstance(point.get("raw_angles_deg"), list)
    ]
    num_axes = int(dataset.get("num_anchors", 0)) or max((len(r) for r in raw_angle_rows), default=0)
    if num_axes <= 0:
        return None
    mm_per_degree = _resolve_mm_per_degree_for_seed(dataset, num_axes=num_axes, base_radii_mm=base_radii_mm)
    if mm_per_degree.size != num_axes:
        return None

    travel_mm: List[float] = []
    for raw in raw_angle_rows:
        for axis in range(min(num_axes, len(raw))):
            try:
                angle = float(raw[axis])
            except (TypeError, ValueError):
                continue
            mm_per = float(mm_per_degree[axis])
            if np.isfinite(angle) and angle < 0.0 and np.isfinite(mm_per) and mm_per > 0.0:
                mm = -angle * mm_per
                if np.isfinite(mm) and mm > 0.0:
                    travel_mm.append(float(mm))
    if not travel_mm:
        return None
    a = float(np.max(np.asarray(travel_mm, dtype=float)))
    return a if np.isfinite(a) and a > 0.0 else None


def _rotate_about_z(vec: np.ndarray, angle_rad: float) -> np.ndarray:
    vec = np.asarray(vec, dtype=float).reshape(-1)
    if vec.size not in (2, 3):
        raise ValueError("rotation vector must be 2D or 3D")
    c, s = float(np.cos(angle_rad)), float(np.sin(angle_rad))
    xy = [c * float(vec[0]) - s * float(vec[1]), s * float(vec[0]) + c * float(vec[1])]
    return np.asarray(xy if vec.size == 2 else [*xy, float(vec[2])], dtype=float)


def _ring(base: Sequence[float], count: int) -> List[np.ndarray]:
    vec = np.asarray(base, dtype=float)
    return [_rotate_about_z(vec, (2.0 * np.pi / count) * idx) for idx in range(count)]


def build_anchor_initial_guess(
    dataset: dict, *, machine_type: Optional[str] = None, base_radii_mm: Optional[Sequence[float]] = None,
) -> Optional[np.ndarray]:
    machine = str(machine_type or dataset.get("machine_type", "")).strip().lower()
    if not machine:
        return None
    try:
        num_anchors = int(dataset.get("num_anchors", 0))
    except (TypeError, ValueError):
        num_anchors = 0
    try:
        dimensions = int(dataset.get("dimensions", 0))
    except (TypeError, ValueError):
        dimensions = 0
    if num_anchors <= 0:
        return None
    a = _estimate_anchor_distance_from_raw_angles(dataset, base_radii_mm=base_radii_mm)
    if a is None:
        return None

    if machine == "slideprinter" and dimensions in (0, 2):
        return np.vstack(_ring([0.0, -a], num_anchors))
    if machine in ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced") and dimensions in (0, 3) and num_anchors in (4, 5):
        low_z = -a * np.sin(np.pi / 10.0)
        low_xy = float(np.sqrt(max(a * a - low_z * low_z, 0.0)))
        return np.vstack([*_ring([0.0, -low_xy, low_z], num_anchors - 1), np.asarray([0.0, 0.0, a], dtype=float)])
    if machine == "cubecorners" and dimensions in (0, 3) and num_anchors == 8:
        c45, s45 = a * np.cos(np.pi / 4.0), a * np.sin(np.pi / 4.0)
        return np.vstack([*_ring([0.0, -c45, -s45], 4), *_ring([0.0, -c45, s45], 4)])
    if machine == "skycam" and dimensions in (0, 3):
        return np.vstack(_ring([0.0, -a * np.cos(np.pi / 4.0), a * np.sin(np.pi / 4.0)], num_anchors))
    return None


def _expand_to_num_axes(value: Any, num_axes: int, default: float) -> List[float]:
    def _to_float(item: Any) -> float:
        try:
            return float(item)
        except Exception:
            return float(default)
    if isinstance(value, (int, float)):
        return [_to_float(value)] * num_axes
    if isinstance(value, (list, tuple)):
        out = [_to_float(item) for item in value[:num_axes]]
        if len(out) < num_axes:
            out.extend([float(out[0] if out else default)] * (num_axes - len(out)))
        return out
    return [float(default)] * num_axes
