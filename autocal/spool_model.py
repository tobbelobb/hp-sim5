from __future__ import annotations

import copy
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from autocal.active_learning import SweepConfig

_EPS = 1e-12
_THETA0_MODE_CHOICES = ("infer", "zero")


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
        r, gear, ma, lines = (
            float(base_radius), float(spool_to_motor_gearing_factor),
            float(mechanical_advantage), float(lines_per_spool),
        )
        if not np.isfinite(r) or r <= 0.0:
            raise ValueError("base_radius must be finite and > 0")
        for name, val in (("spool_to_motor_gearing_factor", gear), ("mechanical_advantage", ma), ("lines_per_spool", lines)):
            if not np.isfinite(val) or abs(val) <= _EPS:
                raise ValueError(f"{name} must be finite and non-zero")
        degrees_per_unit_times_r = (gear * ma * 360.0) / (2.0 * np.pi)
        if not np.isfinite(degrees_per_unit_times_r) or abs(degrees_per_unit_times_r) <= _EPS:
            raise ValueError("invalid degrees_per_unit_times_r")
        k2 = -(ma * lines) * float(buildup_factor)
        if not np.isfinite(k2):
            raise ValueError("buildup_factor must be finite")
        k2 = 0.0 if abs(k2) <= _EPS else k2
        k0 = 2.0 * degrees_per_unit_times_r / k2 if k2 else 0.0
        return cls(r, degrees_per_unit_times_r, k0, r * r, k2, k2 == 0.0)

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


@dataclass(frozen=True)
class SpoolModelParams:
    base_models: Tuple[WinchSpoolModel, ...]
    modeled_models: Tuple[WinchSpoolModel, ...]
    theta0_deg: Tuple[float, ...]

    def _theta0(self, axis_idx: int) -> float:
        return float(self.theta0_deg[int(axis_idx)])

    def modeled_delta_from_theta(self, axis_idx: int, theta_deg: float) -> float:
        axis = int(axis_idx)
        model = self.modeled_models[axis]
        theta0 = self._theta0(axis)
        return model.delta_linepos_mm(float(theta_deg), theta0)

    def modeled_delta_from_base_delta(self, axis_idx: int, base_delta_mm: float) -> float:
        axis = int(axis_idx)
        theta_delta = self.base_models[axis].linepos_mm_to_theta_deg(float(base_delta_mm))
        theta_abs = self._theta0(axis) + float(theta_delta)
        return self.modeled_models[axis].delta_linepos_mm(theta_abs, self._theta0(axis))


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


def _point_len_base(
    point: dict,
    primary_key: str,
    mu_key: str,
    *,
    prefer_zero_tension_angles: bool = False,
) -> Optional[float]:
    # For zero-tension projected points, keep theta/length paired in the same
    # observation by preferring l_* over l_*_mu (noise mean can come from a
    # different force state).
    if bool(prefer_zero_tension_angles):
        val = point.get(primary_key, point.get(mu_key))
    else:
        val = point.get(mu_key, point.get(primary_key))
    try:
        f = float(val)
    except (TypeError, ValueError):
        return None
    if not np.isfinite(f):
        return None
    return float(f)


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


def _infer_theta0_deg(
    dataset: dict,
    base_models: Sequence[WinchSpoolModel],
    *,
    prefer_zero_tension_angles: bool = False,
) -> Tuple[float, ...]:
    num_anchors = int(dataset.get("num_anchors", 0))
    sweeps = dataset.get("sweeps")
    if num_anchors <= 0 or not isinstance(sweeps, list):
        raise ValueError("Dataset missing num_anchors/sweeps for theta0 inference")
    if len(base_models) != num_anchors:
        raise ValueError("base_models length mismatch")

    theta0_samples: List[List[float]] = [[] for _ in range(num_anchors)]
    prefer_zt = bool(prefer_zero_tension_angles)

    def _record(axis: int, raw: List[float], base_len: Optional[float]) -> None:
        if base_len is None:
            return
        theta_delta = base_models[axis].linepos_mm_to_theta_deg(base_len)
        if np.isfinite(theta_delta):
            theta0_samples[axis].append(float(raw[axis] - theta_delta))

    for sweep in sweeps:
        if not isinstance(sweep, dict) or not isinstance(sweep.get("data_points"), list):
            continue
        drive_idx, sensor_idx = int(sweep.get("drive_anchor", 0)), int(sweep.get("sensor_anchor", 0))
        fixed_pairs = list(zip((int(v) for v in (sweep.get("fixed_anchors") or [])),
                               (float(v) for v in (sweep.get("fixed_lengths") or []))))
        for point in sweep["data_points"]:
            if not isinstance(point, dict):
                continue
            raw = _extract_raw_angles(point, num_anchors, prefer_zero_tension_angles=prefer_zt)
            _record(drive_idx, raw, _point_len_base(point, "l_drive", "l_drive_mu", prefer_zero_tension_angles=prefer_zt))
            _record(sensor_idx, raw, _point_len_base(point, "l_sensor", "l_sensor_mu", prefer_zero_tension_angles=prefer_zt))
            for axis, fixed_delta in fixed_pairs:
                _record(axis, raw, fixed_delta)

    out: List[float] = []
    for axis, vals in enumerate(theta0_samples):
        arr = np.asarray(vals, dtype=float)
        arr = arr[np.isfinite(arr)]
        if arr.size == 0:
            raise ValueError(f"Could not infer theta0 for axis {axis}; raw_angles_deg and base lengths are required.")
        out.append(float(np.median(arr)))
    return tuple(out)


def _resolve_theta0_deg(
    dataset: dict, *, mode: str, base_models: Sequence[WinchSpoolModel], prefer_zero_tension_angles: bool = False,
) -> Tuple[float, ...]:
    num_anchors = int(dataset.get("num_anchors", 0))
    if num_anchors <= 0:
        raise ValueError("Dataset missing num_anchors")
    text = str(mode).strip().lower()
    if text not in _THETA0_MODE_CHOICES:
        raise ValueError(f"invalid theta0_mode '{mode}', expected one of: {', '.join(_THETA0_MODE_CHOICES)}")
    if text == "zero":
        return (0.0,) * num_anchors
    return _infer_theta0_deg(dataset, base_models, prefer_zero_tension_angles=bool(prefer_zero_tension_angles))


def build_spool_model_params(
    dataset: dict,
    *,
    base_radii_mm: Sequence[float],
    modeled_radii_mm: Sequence[float],
    modeled_buildup_factor: Sequence[float],
    spool_to_motor_gearing_factor: Sequence[float],
    mechanical_advantage: Sequence[float],
    lines_per_spool: Sequence[float],
    base_buildup_factor: Optional[Sequence[float]] = None,
    theta0_mode: str = "zero",
    prefer_zero_tension_angles: bool = False,
) -> SpoolModelParams:
    num_anchors = int(dataset.get("num_anchors", 0))
    if num_anchors <= 0:
        raise ValueError("Dataset missing num_anchors")
    vecs = [np.asarray(v, dtype=float).reshape(-1) for v in (
        base_radii_mm, modeled_radii_mm, modeled_buildup_factor,
        spool_to_motor_gearing_factor, mechanical_advantage, lines_per_spool,
    )]
    if any(v.size != num_anchors for v in vecs):
        raise ValueError("spool parameter array length mismatch")
    base_r, modeled_r, modeled_b, spool_to_motor, mech_adv, lines = vecs
    base_b = np.zeros(num_anchors, dtype=float) if base_buildup_factor is None else np.asarray(base_buildup_factor, dtype=float).reshape(-1)
    if base_b.size != num_anchors:
        raise ValueError("base_buildup_factor length mismatch")

    def _build_models(radii, buildup):
        return tuple(
            WinchSpoolModel.from_firmware(
                base_radius=float(radii[i]), buildup_factor=float(buildup[i]),
                spool_to_motor_gearing_factor=float(spool_to_motor[i]),
                mechanical_advantage=float(mech_adv[i]), lines_per_spool=float(lines[i]),
            )
            for i in range(num_anchors)
        )

    base_models = _build_models(base_r, base_b)
    modeled_models = _build_models(modeled_r, modeled_b)
    prefer_zt = bool(prefer_zero_tension_angles)
    validate_dataset_has_raw_angles(dataset, prefer_zero_tension_angles=prefer_zt)
    theta0 = _resolve_theta0_deg(dataset, mode=theta0_mode, base_models=base_models, prefer_zero_tension_angles=prefer_zt)
    return SpoolModelParams(base_models=base_models, modeled_models=modeled_models, theta0_deg=theta0)


def dataset_with_modeled_lengths(
    dataset: dict,
    spool_params: SpoolModelParams,
    *,
    prefer_zero_tension_angles: bool = False,
    copy_metadata: bool = True,
) -> dict:
    """Rewrite lengths without modifying input records."""
    if copy_metadata:
        out = copy.deepcopy(dataset)
    else:
        out = dict(dataset)
        if "config" in out:
            out["config"] = copy.deepcopy(out["config"])
        if isinstance(out.get("sweeps"), list):
            out["sweeps"] = [
                {**s, "data_points": [dict(p) if isinstance(p, dict) else p for p in s["data_points"]]}
                if isinstance(s, dict) and isinstance(s.get("data_points"), list)
                else (dict(s) if isinstance(s, dict) else s)
                for s in out["sweeps"]
            ]
    num_anchors = int(out.get("num_anchors", 0))
    sweeps = out.get("sweeps")
    if num_anchors <= 0 or not isinstance(sweeps, list):
        raise ValueError("Dataset missing num_anchors/sweeps for modeled length rewrite")

    prefer_zt = bool(prefer_zero_tension_angles)
    for sweep in sweeps:
        if not isinstance(sweep, dict):
            continue
        drive_idx, sensor_idx = int(sweep.get("drive_anchor", 0)), int(sweep.get("sensor_anchor", 0))
        fixed_anchors = [int(v) for v in (sweep.get("fixed_anchors") or [])]
        sweep["fixed_lengths_base"] = [float(v) for v in (sweep.get("fixed_lengths") or [])]
        points = sweep.get("data_points")
        if not isinstance(points, list):
            continue

        raw_rows = [
            (point, _extract_raw_angles(point, num_anchors, prefer_zero_tension_angles=prefer_zt))
            for point in points if isinstance(point, dict)
        ]
        fixed_modeled: List[float] = []
        for axis in fixed_anchors[: len(sweep["fixed_lengths_base"])]:
            arr = np.asarray([spool_params.modeled_delta_from_theta(axis, raw[axis]) for _, raw in raw_rows], dtype=float)
            arr = arr[np.isfinite(arr)]
            if arr.size == 0:
                raise ValueError(f"Could not model fixed length for axis {axis}")
            fixed_modeled.append(float(np.median(arr)))
        sweep["fixed_lengths"] = fixed_modeled

        for point, raw in raw_rows:
            for key in ("l_drive", "l_sensor", "l_drive_mu", "l_sensor_mu"):
                if key in point:
                    point[f"{key}_base"] = point[key]
            drive_m = float(spool_params.modeled_delta_from_theta(drive_idx, raw[drive_idx]))
            sensor_m = float(spool_params.modeled_delta_from_theta(sensor_idx, raw[sensor_idx]))
            point["l_drive"], point["l_sensor"] = drive_m, sensor_m
            if "l_drive_mu_base" in point or "l_drive_mu" in point:
                point["l_drive_mu"] = drive_m
            if "l_sensor_mu_base" in point or "l_sensor_mu" in point:
                point["l_sensor_mu"] = sensor_m
    return out


def sweep_configs_with_modeled_lengths(
    sweep_configs: Sequence[SweepConfig], spool_params: SpoolModelParams
) -> List[SweepConfig]:
    return [
        SweepConfig(
            fixed_anchors=tuple(int(v) for v in cfg.fixed_anchors),
            fixed_deltas_mm=tuple(
                float(spool_params.modeled_delta_from_base_delta(axis, delta))
                for axis, delta in zip(cfg.fixed_anchors, cfg.fixed_deltas_mm)
            ),
            drive_anchor=int(cfg.drive_anchor),
            sensor_anchor=int(cfg.sensor_anchor),
        )
        for cfg in sweep_configs
    ]
