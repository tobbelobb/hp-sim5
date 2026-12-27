"""Rough anchor positions to start every fit from, for all machine types.

They come from the dataset's motor angles, recorded encoder scale and machine type, before any
sweep has been fitted.
"""
from __future__ import annotations

from typing import Optional

import numpy as np

from autocal.joint_travel import JointTravel


def _estimate_anchor_distance_from_raw_angles(dataset: dict) -> Optional[float]:
    """Largest observed wind-in, in the same cable coordinates as the joint fit."""
    n = int(dataset["num_anchors"])
    config = dataset.get("config") or {}
    scale = np.asarray(config.get("mm_per_degree"), dtype=float)
    if scale.shape != (n,) or not np.all(np.isfinite(scale) & (scale != 0.)):
        return None
    minimum = np.zeros(n)
    for sweep in dataset.get("sweeps", []):
        for point in sweep.get("data_points", []):
            raw = point.get("raw_angles_deg")
            if not isinstance(raw, list):
                continue
            for axis, value in enumerate(raw[:n]):
                try:
                    angle = float(value)
                except (TypeError, ValueError):
                    continue
                if np.isfinite(angle):
                    minimum[axis] = min(minimum[axis], angle * scale[axis])
    travel = JointTravel.from_dataset(dataset).payout(minimum)
    distance = -float(np.min(travel))
    return distance if np.isfinite(distance) and distance > 0 else None


def _rotate_about_z(vec: np.ndarray, angle_rad: float) -> np.ndarray:
    vec = np.asarray(vec, dtype=float).reshape(-1)
    c = float(np.cos(float(angle_rad)))
    s = float(np.sin(float(angle_rad)))
    if vec.size == 2:
        x, y = float(vec[0]), float(vec[1])
        return np.asarray([c * x - s * y, s * x + c * y], dtype=float)
    if vec.size == 3:
        x, y, z = float(vec[0]), float(vec[1]), float(vec[2])
        return np.asarray([c * x - s * y, s * x + c * y, z], dtype=float)
    raise ValueError("rotation vector must be 2D or 3D")


def build_anchor_initial_guess(
    dataset: dict,
    *,
    machine_type: Optional[str] = None,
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

    a = _estimate_anchor_distance_from_raw_angles(dataset)
    if a is None:
        return None
    a = float(a)

    if machine == "slideprinter":
        if dimensions not in (0, 2):
            return None
        base = np.asarray([0.0, -a], dtype=float)
        step = (2.0 * np.pi) / float(num_anchors)
        out = np.vstack([_rotate_about_z(base, step * idx) for idx in range(num_anchors)])
        return out

    if machine in ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced"):
        if dimensions not in (0, 3) or num_anchors not in (4, 5):
            return None
        low_z = -a * np.sin(np.pi / 10.0)
        low_xy = float(np.sqrt(max(a * a - low_z * low_z, 0.0)))
        low_base = np.asarray([0.0, -low_xy, low_z], dtype=float)
        low_count = num_anchors - 1
        low = [_rotate_about_z(low_base, (2.0 * np.pi / low_count) * idx) for idx in range(low_count)]
        top = np.asarray([0.0, 0.0, a], dtype=float)
        return np.vstack(low + [top])

    if machine == "cubecorners":
        if dimensions not in (0, 3) or num_anchors != 8:
            return None
        low_base = np.asarray([0.0, -a * np.cos(np.pi / 4.0), -a * np.sin(np.pi / 4.0)], dtype=float)
        high_base = np.asarray([0.0, -a * np.cos(np.pi / 4.0), a * np.sin(np.pi / 4.0)], dtype=float)
        low = [_rotate_about_z(low_base, (2.0 * np.pi / 4.0) * idx) for idx in range(4)]
        high = [_rotate_about_z(high_base, (2.0 * np.pi / 4.0) * idx) for idx in range(4)]
        return np.vstack(low + high)

    if machine == "skycam":
        if dimensions not in (0, 3):
            return None
        base = np.asarray([0.0, -a * np.cos(np.pi / 4.0), a * np.sin(np.pi / 4.0)], dtype=float)
        step = (2.0 * np.pi) / float(num_anchors)
        out = np.vstack([_rotate_about_z(base, step * idx) for idx in range(num_anchors)])
        return out

    return None
