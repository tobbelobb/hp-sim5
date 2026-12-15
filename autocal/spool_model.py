from __future__ import annotations

from dataclasses import dataclass
from typing import List

import numpy as np

_EPS = 1e-12


def payout_mm(linear_mm, curvature):
    """Firmware spool law, expanded about encoder zero to avoid cancellation."""
    return linear_mm * (1. - curvature * linear_mm)


def linear_travel_mm(payout, curvature):
    """Increasing branch of the firmware spool law, stable at zero curvature."""
    radicand = 1. - 4. * curvature * payout
    if not np.all(radicand >= 0.):
        raise ValueError("Payout exceeds the available spool radius")
    return 2. * payout / (1. + np.sqrt(radicand))


@dataclass(frozen=True)
class WinchSpoolModel:
    """
    Per-winch spool model with firmware-style coefficients.

    The model is defined in motor-angle space and line-position space:
      line_pos_mm = L(theta_deg)

    with coefficients:
      k2 = -(mechanical_advantage * lines_per_spool) * buildup_factor
      k1 = base_radius^2
      k0 = 2 * degrees_per_unit_times_r / k2

    Important: non-linear deltas must be computed as:
      delta = L(theta) - L(theta0)
    """

    base_radius: float
    degrees_per_unit_times_r: float
    k0: float
    k1: float
    k2: float
    use_constant_model: bool

    @classmethod
    def from_firmware(
        cls,
        *,
        base_radius: float,
        buildup_factor: float,
        spool_to_motor_gearing_factor: float,
        mechanical_advantage: float,
        lines_per_spool: float,
    ) -> "WinchSpoolModel":
        r = float(base_radius)
        gear = float(spool_to_motor_gearing_factor)
        ma = float(mechanical_advantage)
        lines = float(lines_per_spool)
        if not np.isfinite(r) or r <= 0.0:
            raise ValueError("base_radius must be finite and > 0")
        if not np.isfinite(gear) or abs(gear) <= _EPS:
            raise ValueError("spool_to_motor_gearing_factor must be finite and non-zero")
        if not np.isfinite(ma) or abs(ma) <= _EPS:
            raise ValueError("mechanical_advantage must be finite and non-zero")
        if not np.isfinite(lines) or abs(lines) <= _EPS:
            raise ValueError("lines_per_spool must be finite and non-zero")

        # Match firmware: lines_per_spool affects k2 (buildup slope), not the base mm/deg factor.
        degrees_per_unit_times_r = (gear * ma * 360.0) / (2.0 * np.pi)
        if not np.isfinite(degrees_per_unit_times_r) or abs(degrees_per_unit_times_r) <= _EPS:
            raise ValueError("invalid degrees_per_unit_times_r")

        k2 = -(ma * lines) * float(buildup_factor)
        if not np.isfinite(k2):
            raise ValueError("buildup_factor must be finite")
        if abs(k2) <= _EPS:
            k2 = 0.
        k0 = 2. * degrees_per_unit_times_r / k2 if k2 else 0.
        return cls(r, degrees_per_unit_times_r, k0, r * r, k2, k2 == 0.)

    @property
    def curvature(self):
        return -self.k2 / (4. * self.k1)

    def theta_deg_to_linepos_mm(self, theta_deg: float) -> float:
        theta = float(theta_deg)
        if not np.isfinite(theta):
            return float("nan")
        if self.use_constant_model:
            return theta * self.base_radius / self.degrees_per_unit_times_r
        # The planar optimizer differences transformed readings. Expanding
        # this square changes its finite differences and selected minimum.
        term = theta / self.k0 + self.base_radius
        return (term * term - self.k1) / self.k2

    def delta_linepos_mm(self, theta_deg: float, theta0_deg: float) -> float:
        return self.theta_deg_to_linepos_mm(theta_deg) - self.theta_deg_to_linepos_mm(theta0_deg)

    def linepos_mm_to_theta_deg(self, linepos_mm: float) -> float:
        linepos = float(linepos_mm)
        if not np.isfinite(linepos):
            return float("nan")
        return linear_travel_mm(linepos, self.curvature) * self.degrees_per_unit_times_r / self.base_radius


def _extract_raw_angles(
    point: dict, num_anchors: int, *, prefer_zero_tension_angles: bool = False
) -> List[float]:
    key = "raw_angles_zero_tension_deg" if prefer_zero_tension_angles else "raw_angles_deg"
    raw = point.get(key)
    if not isinstance(raw, list) or len(raw) < int(num_anchors):
        raise ValueError(f"{key} missing or wrong length")
    out: List[float] = []
    for idx in range(int(num_anchors)):
        try:
            val = float(raw[idx])
        except (TypeError, ValueError):
            raise ValueError(f"{key} contains non-numeric values") from None
        if not np.isfinite(val):
            raise ValueError(f"{key} contains non-finite values")
        out.append(val)
    return out


def validate_dataset_has_raw_angles(dataset: dict, *, prefer_zero_tension_angles: bool = False) -> None:
    num_anchors = int(dataset.get("num_anchors", 0))
    sweeps = dataset.get("sweeps")
    if num_anchors <= 0 or not isinstance(sweeps, list):
        raise ValueError("Dataset missing num_anchors/sweeps for raw angle validation")
    for sweep_idx, sweep in enumerate(sweeps):
        if not isinstance(sweep, dict):
            raise ValueError(f"sweep[{sweep_idx}] is not an object")
        points = sweep.get("data_points")
        if not isinstance(points, list):
            raise ValueError(f"sweep[{sweep_idx}] missing data_points list")
        for point_idx, point in enumerate(points):
            if not isinstance(point, dict):
                raise ValueError(f"sweep[{sweep_idx}] point[{point_idx}] is not an object")
            _extract_raw_angles(
                point,
                num_anchors,
                prefer_zero_tension_angles=bool(prefer_zero_tension_angles),
            )
