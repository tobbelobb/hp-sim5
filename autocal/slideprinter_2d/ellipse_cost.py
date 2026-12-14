from __future__ import annotations

"""Cost function for ellipse-based feature calibration."""

from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple, Union

import numpy as np

from autocal.ellipse_fitting import (
    ellipse_euclidean_residuals,
    ellipse_sampson_residuals,
)
from autocal.projection_mode import resolve_projection_mode
from autocal.sweep_types import MachineConfig, MachineType, Sweep
from autocal.theoretical_ellipse import (
    anchor_opt_vec_to_matrix,
    anchor_opt_vector_size,
    get_anchor_bounds,
    predict_ellipse_coefficients,
)

_EPS_LEN_MM = 1.0  # Prevent squaring negative/near-zero lengths during reconstruction.
_MAD_SCALE = 1.4826
_POINTWISE_HUBER_MULTIPLIERS = (10.0, 3.0)
_POINTWISE_TRIM_K = 3.0
_POINTWISE_MIN_INLIERS = 3
_POINTWISE_SIGMA_MULT = 3
_POINTWISE_MIN_SIGMA_MM = 0.05
_SWEEP_WISE_K = 3.0
_SWEEP_WISE_MIN_SAMPLES = 5
_SWEEP_WISE_MIN_KEEP = 2
_SWEEP_WISE_MIN_KEEP_RATIO = 0.5
_UNDERCONSTRAINED_PENALTY = 100.0
_MIN_SWEEPS_AFTER_TRIM_DEFAULT = 3
_NOISE_MODEL_CONFIG_KEY = "noise_model"
_DEFAULT_LAYER_LINE_WIDTH_MM = 1.0
_DEFAULT_FORCE_MIN_TO_SIGMA_MM_PER_N = 10.0
_DEFAULT_FORCE_SPAN_TO_SIGMA_MM_PER_N = 0.1
_MODE_SIGMA_FACTORS = {
    ("global", "off"): 2.0,
    ("global", "global"): 5.0,
    ("per-anchor", "global"): 10.0,
    ("per-anchor", "per-anchor"): 15.0,
}


@dataclass
class CostResult:
    """Breakdown of a cost function evaluation."""

    total_cost: float
    per_sweep_costs: Dict[str, float]
    num_valid_sweeps: int
    num_invalid_sweeps: int
    anchor_estimate: np.ndarray
    noise_metrics: Optional[Dict[str, object]] = None


@dataclass(frozen=True)
class _PackedSweep:
    """Sweep metadata and numeric point arrays cached at construction time."""

    sweep_id: str
    fixed_indices: Tuple[int, ...]
    fixed_deltas: Tuple[float, ...]
    drive_idx: int
    sensor_idx: int
    l_drive: np.ndarray
    l_sensor: np.ndarray
    sigma_drive_mm: Optional[np.ndarray]
    sigma_sensor_mm: Optional[np.ndarray]


def _finite_float(value: object) -> Optional[float]:
    if value is None:
        return None
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    return out if np.isfinite(out) else None


def canonicalize_geometry(
    center: Tuple[float, float], semi_axes: Tuple[float, float], theta: float
) -> Tuple[np.ndarray, np.ndarray, float]:
    """Canonicalize ellipse geometry so a >= b and theta in [-pi/2, pi/2]."""
    x0, y0 = center
    a, b = semi_axes
    theta_wrapped = ((float(theta) + np.pi / 2) % np.pi) - np.pi / 2
    if a < b:
        a, b = b, a
        theta_wrapped = ((theta_wrapped + np.pi) % np.pi) - np.pi / 2
    return np.array([x0, y0], dtype=float), np.array([a, b], dtype=float), theta_wrapped


def pseudo_huber_loss(residuals: np.ndarray, *, delta: float) -> np.ndarray:
    """Smooth robust loss (quadratic near zero, linear for outliers)."""
    r = np.asarray(residuals, dtype=float)
    d = float(delta)
    if not np.isfinite(d) or d <= 0.0:
        return np.square(r)
    return 2.0 * (d**2) * (np.sqrt(1.0 + np.square(r / d)) - 1.0)


def _pointwise_cost_normalized(
    residual_fn,
    coeffs: np.ndarray,
    x: np.ndarray,
    y: np.ndarray,
    *,
    l2_scale: float,
    weight: float = 1.0,
    robust_loss: bool = False,
    huber_delta: float = 1.0,
) -> Tuple[float, float, float]:
    coeffs = np.asarray(coeffs, dtype=float).reshape(6)
    x = np.asarray(x, dtype=float).ravel()
    y = np.asarray(y, dtype=float).ravel()
    if x.size == 0 or x.size != y.size:
        return float("inf"), float("inf"), float("inf")
    residuals = residual_fn(coeffs, x, y)
    if residuals.size == 0 or not np.all(np.isfinite(residuals)):
        return float("inf"), float("inf"), float("inf")
    rms = float(np.sqrt(np.mean(residuals**2)))
    max_abs = float(np.max(np.abs(residuals)))
    r_norm = residuals / float(max(l2_scale, 1.0))
    cost = float(np.mean(pseudo_huber_loss(r_norm, delta=float(huber_delta)) if robust_loss else r_norm**2))
    return float(weight) * cost, rms, max_abs


def pointwise_sampson_cost_normalized(
    coeffs: np.ndarray, x: np.ndarray, y: np.ndarray, **kwargs
) -> Tuple[float, float, float]:
    return _pointwise_cost_normalized(ellipse_sampson_residuals, coeffs, x, y, **kwargs)


def pointwise_euclidean_cost_normalized(
    coeffs: np.ndarray, x: np.ndarray, y: np.ndarray, **kwargs
) -> Tuple[float, float, float]:
    return _pointwise_cost_normalized(ellipse_euclidean_residuals, coeffs, x, y, **kwargs)


def _dataset_metadata(
    dataset: Union[dict, "SweepDataset"]
) -> Tuple[str, int, int, Iterable[Union[Sweep, dict]]]:
    """Extract machine metadata and sweeps from either dict or SweepDataset."""
    if hasattr(dataset, "machine_config"):
        config: MachineConfig = dataset.machine_config  # type: ignore[assignment]
        return config.machine_type.value, config.num_anchors, config.dimensions, dataset.sweeps  # type: ignore[return-value]
    mt_raw = dataset.get("machine_type", "hangprinter_4")  # type: ignore[index]
    mt = mt_raw.value if isinstance(mt_raw, MachineType) else str(mt_raw)
    return mt, int(dataset.get("num_anchors", 4)), int(dataset.get("dimensions", 3)), dataset.get("sweeps", [])  # type: ignore[index]


class EllipseCostFunction:
    """Evaluate how well anchor guesses explain observed ellipses."""

    def __init__(
        self,
        dataset: Union[dict, "SweepDataset"],
        min_points: int = 10,
        pointwise_residual_mode: str = "sampson",
        invalid_sweep_penalty: float = 1e6,
        pointwise_cost_weight: float = 1e8,
        robust_loss: bool = False,
        huber_delta: float = 1.0,
        pointwise_filtering: bool = True,
        sweep_wise_filtering: bool = True,
        pointwise_filter_stage: int = 0,
        pointwise_global_mad: bool = True,
        sweep_metric: str = "outlier_ratio",
        use_noise_mean: bool = True,
        noise_normalized: bool = True,
        sigma_source: str = "auto",
    ) -> None:
        self.machine_type, self.num_anchors, self.dimensions, sweeps = _dataset_metadata(dataset)
        self.sweeps = list(sweeps)
        self._min_sweeps_after_trim = _MIN_SWEEPS_AFTER_TRIM_DEFAULT

        self.min_points = min_points
        self.pointwise_residual_mode = str(pointwise_residual_mode or "sampson").strip().lower()
        self.invalid_penalty = invalid_sweep_penalty
        self.pointwise_cost_weight = float(pointwise_cost_weight)
        self.robust_loss = bool(robust_loss)
        self.huber_delta = float(huber_delta)
        self.pointwise_filtering = bool(pointwise_filtering)
        self.sweep_wise_filtering = bool(sweep_wise_filtering)
        self.pointwise_filter_stage = int(pointwise_filter_stage)
        self.pointwise_global_mad = bool(pointwise_global_mad)
        self.sweep_metric = str(sweep_metric or "mad").strip().lower()
        # Projected collections store extrapolated lengths; noise means are at nonzero force.
        self.use_noise_mean = bool(use_noise_mean) and resolve_projection_mode(dataset) is not True
        self.noise_normalized = bool(noise_normalized)
        src = str(sigma_source or "auto").strip().lower()
        self.sigma_source = src if src in ("auto", "point", "origin", "min") else "auto"

        self._mm_per_degree_by_axis = self._extract_mm_per_degree_by_axis(dataset, self.num_anchors)
        self._sigma_floor_deg = self._extract_sigma_floor_deg(dataset)
        self._sigma_floor_mm_by_axis = (
            [float(self._sigma_floor_deg) * float(v) if np.isfinite(v) else float("nan") for v in self._mm_per_degree_by_axis]
            if self._sigma_floor_deg is not None and self._mm_per_degree_by_axis is not None
            else None
        )
        self._has_point_sigma = self._dataset_has_sigma(dataset)

        _lb, ub = get_anchor_bounds(self.machine_type)
        ub_mat = np.asarray(ub, dtype=float).reshape(self.num_anchors, self.dimensions)
        max_anchor_norm = float(np.max(np.linalg.norm(ub_mat, axis=1))) if ub_mat.size else 1.0
        self._length_scale = max_anchor_norm if np.isfinite(max_anchor_norm) else 1.0
        self._l2_scale = float((2.0 * max_anchor_norm) ** 2)

        raw_noise = _finite_float(self._infer_encoder_noise_mm(dataset))
        self._encoder_noise_mm = raw_noise if raw_noise is not None and raw_noise >= 0.0 else None
        self._noise_norm_available = bool(self.noise_normalized)
        if self._noise_norm_available:
            self.pointwise_cost_weight = 1.0

        self._pointwise_sigma_mult = float(_POINTWISE_SIGMA_MULT)
        self._sigma_components = self._build_sigma_components(
            dataset, encoder_noise_mm=self._encoder_noise_mm, default_floor_mm=float(_POINTWISE_MIN_SIGMA_MM)
        )
        min_floor = _finite_float(self._sigma_components.get("sigma_floor_term_mm"))
        self._pointwise_sigma_min_mm = float(max(min_floor if min_floor is not None else _POINTWISE_MIN_SIGMA_MM, 1e-9))
        model_floor = _finite_float(self._sigma_components.get("sigma_total_mm"))
        self._pointwise_sigma_model_mm = float(max(model_floor if model_floor is not None else self._pointwise_sigma_min_mm, self._pointwise_sigma_min_mm))
        self._pointwise_sigma_scaled_mm = (
            float(self._pointwise_sigma_mult * self._encoder_noise_mm) if self._encoder_noise_mm is not None else None
        )
        if self._pointwise_sigma_scaled_mm is not None and self._pointwise_sigma_scaled_mm >= self._pointwise_sigma_model_mm:
            self._pointwise_sigma_floor_mm = float(self._pointwise_sigma_scaled_mm)
            self._pointwise_sigma_floor_source = "noise"
        else:
            self._pointwise_sigma_floor_mm = float(self._pointwise_sigma_model_mm)
            self._pointwise_sigma_floor_source = (
                "model" if self._pointwise_sigma_floor_mm > self._pointwise_sigma_min_mm + 1e-12 else "min"
            )
        self._pointwise_sigma_floor_norm = float(self._pointwise_sigma_floor_mm / max(2.0 * self._length_scale, 1.0))

        self._packed_sweeps = tuple(self._pack_sweep(sweep) for sweep in self.sweeps)
        self._packed_sweep_by_objid = {id(s): p for s, p in zip(self.sweeps, self._packed_sweeps)}
        self._pointwise_entries_cache: Dict[
            Tuple[float, ...], Tuple[List[Dict[str, object]], Optional[float], List[Dict[str, object]]]
        ] = {}

    def _pack_sweep(self, sweep: Union[Sweep, dict]) -> _PackedSweep:
        if isinstance(sweep, Sweep):
            fixed_indices = tuple(int(i) for i in sweep.fixed_anchors)
            fixed_deltas = tuple(float(d) for d in sweep.fixed_lengths)
            drive_idx, sensor_idx = int(sweep.drive_anchor), int(sweep.sensor_anchor)
            data_points, sweep_id = list(sweep.data_points or []), str(sweep.id)
        else:
            fixed_indices = tuple(int(i) for i in sweep.get("fixed_anchors", []))
            fixed_deltas = tuple(float(d) for d in sweep.get("fixed_lengths", []))
            drive_idx, sensor_idx = int(sweep.get("drive_anchor")), int(sweep.get("sensor_anchor"))
            raw_pts = sweep.get("data_points", [])
            data_points = raw_pts if isinstance(raw_pts, list) else []
            sweep_id = str(sweep.get("id", ""))
        l_drive, l_sensor, s_drive, s_sensor = self._extract_point_arrays(data_points, drive_idx, sensor_idx)
        return _PackedSweep(
            sweep_id=sweep_id,
            fixed_indices=fixed_indices,
            fixed_deltas=fixed_deltas,
            drive_idx=drive_idx,
            sensor_idx=sensor_idx,
            l_drive=np.asarray(l_drive, dtype=float),
            l_sensor=np.asarray(l_sensor, dtype=float),
            sigma_drive_mm=None if s_drive is None else np.asarray(s_drive, dtype=float),
            sigma_sensor_mm=None if s_sensor is None else np.asarray(s_sensor, dtype=float),
        )

    def _get_packed_sweep(self, sweep: Union[Sweep, dict, _PackedSweep]) -> _PackedSweep:
        if isinstance(sweep, _PackedSweep):
            return sweep
        return self._packed_sweep_by_objid.get(id(sweep)) or self._pack_sweep(sweep)

    def _extract_sweep_arrays(self, sweep: Union[Sweep, dict, _PackedSweep]):
        p = self._get_packed_sweep(sweep)
        return (
            p.fixed_indices, p.fixed_deltas, p.drive_idx, p.sensor_idx,
            p.l_drive, p.l_sensor, p.sweep_id, p.sigma_drive_mm, p.sigma_sensor_mm,
        )

    def _reconstruct_lengths(self, sweep: Union[Sweep, dict, _PackedSweep], anchors: np.ndarray):
        """Add anchor baselines to encoder deltas to get absolute lengths and non-negativity penalty."""
        p = self._get_packed_sweep(sweep)
        fixed_arr = np.asarray(
            [float(np.linalg.norm(anchors[idx]) + delta) for idx, delta in zip(p.fixed_indices, p.fixed_deltas)],
            dtype=float,
        )
        l_drive_abs = p.l_drive + float(np.linalg.norm(anchors[p.drive_idx]))
        l_sensor_abs = p.l_sensor + float(np.linalg.norm(anchors[p.sensor_idx]))

        penalty = 0.0
        clipped = []
        for arr in (fixed_arr, l_drive_abs, l_sensor_abs):
            if arr.size:
                neg = np.maximum(_EPS_LEN_MM - arr, 0.0)
                penalty += float(np.dot(neg, neg))
                arr = np.maximum(arr, _EPS_LEN_MM)
            clipped.append(arr)
        fixed_arr, l_drive_abs, l_sensor_abs = clipped
        fixed_lengths_abs = [float(v) for v in fixed_arr]

        typical = float(
            max(
                np.mean(l_drive_abs) if l_drive_abs.size else 0.0,
                np.mean(l_sensor_abs) if l_sensor_abs.size else 0.0,
                np.mean(fixed_lengths_abs) if fixed_lengths_abs else 0.0,
                1.0,
            )
        )
        return (
            fixed_lengths_abs, p.drive_idx, p.sensor_idx, l_drive_abs, l_sensor_abs,
            p.sweep_id, penalty / (typical * typical), p.sigma_drive_mm, p.sigma_sensor_mm,
        )

    @staticmethod
    def _flatten_config_values(value: object) -> List[float]:
        if value is None:
            return []
        seq = list(value.values()) if isinstance(value, dict) else (
            list(value) if isinstance(value, (list, tuple, np.ndarray)) else [value]
        )
        return [f for v in seq if (f := _finite_float(v)) is not None]

    @staticmethod
    def _mean_finite(values: Iterable[float]) -> Optional[float]:
        arr = np.asarray(list(values), dtype=float).ravel()
        arr = arr[np.isfinite(arr)]
        return float(np.mean(arr)) if arr.size else None

    @staticmethod
    def _config_dict(dataset: Union[dict, "SweepDataset"]) -> dict:
        cfg = dataset.get("config", {}) if isinstance(dataset, dict) else {}
        return cfg if isinstance(cfg, dict) else {}

    @staticmethod
    def _iter_preferred_m666_sources(config: dict) -> Iterable[dict]:
        for key in ("m666_adjusted_by_data_collector", "m666_before_data_collection", "m666", "m666_after", "m666_before"):
            if isinstance(config.get(key), dict):
                yield config[key]

    @classmethod
    def _infer_encoder_noise_mm(cls, dataset: Union[dict, "SweepDataset"]) -> Optional[float]:
        config = cls._config_dict(dataset)
        ft = config.get("force_tuning") if isinstance(config.get("force_tuning"), dict) else {}

        def pick(*keys: str) -> Optional[float]:
            for src in (config, ft):
                for key in keys:
                    m = cls._mean_finite(cls._flatten_config_values(src.get(key)))
                    if m is not None:
                        return m
            return None

        if (v := pick("encoder_noise_origin_mm", "encoder_noise_origin_mm_per_axis")) is not None:
            return float(v)
        noise_deg = pick("encoder_noise_origin_deg", "encoder_noise_origin_deg_per_axis")
        if noise_deg is None:
            if (v := pick("encoder_noise_mm", "encoder_noise_mm_per_axis")) is not None:
                return float(v)
            noise_deg = pick("encoder_noise_deg", "encoder_noise_deg_per_axis")
        if noise_deg is None:
            return None
        mm_per_deg = pick("mm_per_degree", "mm_per_degree_by_axis")
        return float(noise_deg) * float(mm_per_deg) if mm_per_deg is not None else None

    @classmethod
    def _extract_mm_per_degree_by_axis(cls, dataset: Union[dict, "SweepDataset"], num_anchors: int) -> Optional[List[float]]:
        config = cls._config_dict(dataset)
        raw = config.get("mm_per_degree", config.get("mm_per_degree_by_axis"))
        if raw is None or int(num_anchors) <= 0:
            return None
        if isinstance(raw, dict):
            keyed = [(int(k), v) for k, v in raw.items() if str(k).lstrip("-").isdigit()]
            values = [v for _, v in sorted(keyed)] if keyed else list(raw.values())
        elif isinstance(raw, (list, tuple, np.ndarray)):
            values = list(raw)
        else:
            values = [raw]
        out = [f if (f := _finite_float(v)) is not None else float("nan") for v in values]
        if not out:
            return None
        count = int(num_anchors)
        if len(out) < count:
            out = out + [out[-1]] * (count - len(out))
        return out[:count]

    @classmethod
    def _extract_sigma_floor_deg(cls, dataset: Union[dict, "SweepDataset"]) -> Optional[float]:
        noise_cfg = cls._config_dict(dataset).get("encoder_noise")
        return _finite_float(noise_cfg.get("sigma_floor_deg")) if isinstance(noise_cfg, dict) else None

    @staticmethod
    def _normalize_find_mode(mode: object) -> str:
        out = str(mode or "off").strip().lower()
        return out if out in ("off", "global", "per-anchor") else "off"

    @classmethod
    def _infer_force_levels_n(cls, dataset: Union[dict, "SweepDataset"]) -> Tuple[Optional[float], Optional[float]]:
        config = cls._config_dict(dataset)
        tuning = config.get("force_tuning") if isinstance(config.get("force_tuning"), dict) else config.get("torque_tuning")
        if not isinstance(tuning, dict):
            return None, None
        pick = lambda *keys: next(
            (m for k in keys if (m := cls._mean_finite(cls._flatten_config_values(tuning.get(k)))) is not None),
            None,
        )
        f_low = pick("force_low_n", "torque_low_n")
        f_min = f_low if f_low is not None else pick("force_start", "min_force_n")
        f_max = pick("force_max_n", "torque_max_n")
        f_mid = pick("force_mid_n", "torque_mid_n")
        if f_max is not None and (f_low is not None or f_min is not None):
            f_span = max(float(f_max) - float(f_low if f_low is not None else f_min), 0.0)
        elif f_min is not None and f_mid is not None:
            f_span = max(float(f_mid) - float(f_min), 0.0)
        else:
            f_span = None
        return f_min, f_span

    def _infer_zero_tension_flex_sigma_mm(self, dataset: Union[dict, "SweepDataset"]) -> Optional[float]:
        if not isinstance(dataset, dict) or not self._mm_per_degree_by_axis:
            return None
        diffs: List[float] = []
        for sweep in dataset.get("sweeps") or []:
            if not isinstance(sweep, dict):
                continue
            for point in sweep.get("data_points") or []:
                if not isinstance(point, dict):
                    continue
                raw, zero = point.get("raw_angles_deg"), point.get("raw_angles_zero_tension_deg")
                if not isinstance(raw, list) or not isinstance(zero, list):
                    continue
                for axis in range(min(len(raw), len(zero), len(self._mm_per_degree_by_axis))):
                    mm_per = self._mm_per_degree_by_axis[axis]
                    z_val, r_val = _finite_float(zero[axis]), _finite_float(raw[axis])
                    if np.isfinite(mm_per) and z_val is not None and r_val is not None:
                        diffs.append(abs((z_val - r_val) * mm_per))
        return float(np.median(diffs)) if diffs else None

    @staticmethod
    def _coerce_nonnegative(value: object, *, default: float) -> float:
        v = _finite_float(value)
        return v if v is not None and v >= 0.0 else float(default)

    def _build_sigma_components(
        self, dataset: Union[dict, "SweepDataset"], *, encoder_noise_mm: Optional[float], default_floor_mm: float
    ) -> Dict[str, object]:
        config = self._config_dict(dataset)
        nm_raw = config.get(_NOISE_MODEL_CONFIG_KEY)
        noise_model = dict(nm_raw) if isinstance(nm_raw, dict) else {}
        mode_r = self._normalize_find_mode(noise_model.get("find_radii_mode"))
        mode_b = self._normalize_find_mode(noise_model.get("find_buildup_mode"))
        mode_factor = float(_MODE_SIGMA_FACTORS.get((mode_r, mode_b), 0.0))

        sigma_encoder = float(encoder_noise_mm) if encoder_noise_mm is not None and encoder_noise_mm > 0.0 else 0.0
        force_min_n, force_span_n = self._infer_force_levels_n(dataset)
        friction_gain = self._coerce_nonnegative(noise_model.get("friction_sigma_mm_per_n"), default=_DEFAULT_FORCE_MIN_TO_SIGMA_MM_PER_N)
        flex_gain = self._coerce_nonnegative(noise_model.get("flex_sigma_mm_per_n"), default=_DEFAULT_FORCE_SPAN_TO_SIGMA_MM_PER_N)
        sigma_friction = float(max(force_min_n, 0.0) * friction_gain) if force_min_n is not None else 0.0

        sigma_zero_tension = self._infer_zero_tension_flex_sigma_mm(dataset)
        if sigma_zero_tension is not None and sigma_zero_tension > 0.0:
            sigma_flex, sigma_flex_source = float(sigma_zero_tension), "zero_tension"
        elif force_span_n is not None:
            sigma_flex, sigma_flex_source = float(max(force_span_n, 0.0) * flex_gain), "force_span"
        else:
            sigma_flex, sigma_flex_source = 0.0, "none"

        fallback_floor = self._coerce_nonnegative(default_floor_mm, default=_POINTWISE_MIN_SIGMA_MM)
        override_floor = _finite_float(noise_model.get("sigma_floor_mm"))
        sigma_floor_term = override_floor if override_floor is not None and override_floor > 0.0 else fallback_floor
        sigma_non_layered = float(np.sqrt(sigma_encoder**2 + sigma_friction**2 + sigma_flex**2 + sigma_floor_term**2))

        m666_sources = list(self._iter_preferred_m666_sources(config))
        raw_w = _finite_float(m666_sources[0].get("W")) if m666_sources else None
        line_width_mm = self._coerce_nonnegative(
            noise_model.get("line_width_mm"),
            default=raw_w if raw_w is not None and raw_w >= 0.0 else _DEFAULT_LAYER_LINE_WIDTH_MM,
        )
        base_radius_mm = next(
            (m for src in m666_sources if (m := self._mean_finite(self._flatten_config_values(src.get("R")))) is not None and m > 0.0),
            1.0,
        )
        explicit_layered = noise_model.get("layered")
        if isinstance(explicit_layered, bool):
            layered = explicit_layered
        elif mode_r != "off" or mode_b != "off":
            layered = True
        else:
            layered = any(
                (m := self._mean_finite(self._flatten_config_values(src.get("Q")))) is not None and abs(m) > 1e-9
                for src in m666_sources
            )

        sigma_layer_changes = (
            float(line_width_mm * (1.0 + line_width_mm / max(base_radius_mm, 1e-9)) / np.sqrt(12.0))
            if layered and line_width_mm > 0.0
            else 0.0
        )
        sigma_mode_addition = float(mode_factor * sigma_layer_changes) if layered else 0.0
        sigma_layered = float(np.sqrt(sigma_non_layered**2 + sigma_layer_changes**2 + sigma_mode_addition**2))
        return {
            "sigma_encoder_mm": sigma_encoder,
            "sigma_friction_cogging_mm": sigma_friction,
            "sigma_flex_mm": sigma_flex,
            "sigma_flex_source": sigma_flex_source,
            "sigma_floor_term_mm": float(sigma_floor_term),
            "sigma_non_layered_mm": sigma_non_layered,
            "sigma_layer_changes_mm": sigma_layer_changes,
            "sigma_mode_addition_mm": sigma_mode_addition,
            "sigma_layered_mm": sigma_layered,
            "sigma_total_mm": sigma_layered if layered else sigma_non_layered,
            "sigma_layered_enabled": bool(layered),
            "sigma_solver_mode": f"{mode_r}/{mode_b}",
            "sigma_solver_mode_factor": mode_factor,
            "sigma_line_width_mm": float(line_width_mm),
            "sigma_base_radius_mm": float(base_radius_mm),
            "sigma_force_min_n": force_min_n,
            "sigma_force_span_n": force_span_n,
        }

    @staticmethod
    def _point_field(point: object, name: str) -> Optional[object]:
        return point.get(name) if isinstance(point, dict) else getattr(point, name, None)

    @staticmethod
    def _as_list(raw: object) -> list:
        if isinstance(raw, np.ndarray):
            return raw.tolist()
        return list(raw) if isinstance(raw, (list, tuple)) else []

    @classmethod
    def _dataset_has_sigma(cls, dataset: Union[dict, "SweepDataset"]) -> bool:
        sweeps = getattr(dataset, "sweeps", None) if hasattr(dataset, "sweeps") else (dataset.get("sweeps") if isinstance(dataset, dict) else None)
        for sweep in sweeps or []:
            points = sweep.get("data_points", []) if isinstance(sweep, dict) else getattr(sweep, "data_points", [])
            for point in points or []:
                if any(_finite_float(v) is not None for v in cls._as_list(cls._point_field(point, "sigma"))):
                    return True
        return False

    def _axis_mm_per_deg(self, axis_idx: int) -> Optional[float]:
        if self._mm_per_degree_by_axis is None or not (0 <= axis_idx < len(self._mm_per_degree_by_axis)):
            return None
        v = self._mm_per_degree_by_axis[axis_idx]
        return float(v) if np.isfinite(v) else None

    def _sigma_deg_for_point(self, point: object, axis_idx: int) -> Optional[float]:
        vals = self._as_list(self._point_field(point, "sigma"))
        return _finite_float(vals[axis_idx]) if 0 <= axis_idx < len(vals) else None

    def _sigma_source_for_point(self, point: object, axis_idx: int) -> str:
        if self.sigma_source == "min":
            return "min"
        has_origin = self._encoder_noise_mm is not None and np.isfinite(self._encoder_noise_mm)
        if self.sigma_source == "origin":
            return "origin" if has_origin else "min"
        point_ok = self._sigma_deg_for_point(point, axis_idx) is not None and self._axis_mm_per_deg(axis_idx) is not None
        if point_ok:
            return "point"
        if self.sigma_source == "point":
            return "min"
        return "origin" if has_origin else "min"

    def _length_from_mu(self, point: object, axis_idx: int) -> Optional[float]:
        vals = self._as_list(self._point_field(point, "mu"))
        mm_per = self._axis_mm_per_deg(axis_idx)
        if mm_per is None or not (0 <= axis_idx < len(vals)):
            return None
        mu = _finite_float(vals[axis_idx])
        return float(mu * mm_per) if mu is not None else None

    def _sigma_mm_for_point(self, point: object, axis_idx: int) -> float:
        sigma_min = float(self._pointwise_sigma_min_mm)
        if self.sigma_source == "min":
            return sigma_min
        if self.sigma_source == "origin":
            return float(max(self._encoder_noise_mm if self._encoder_noise_mm is not None else sigma_min, sigma_min))
        sigma_deg = self._sigma_deg_for_point(point, axis_idx)
        if sigma_deg is not None and self._sigma_floor_deg is not None:
            sigma_deg = max(sigma_deg, float(self._sigma_floor_deg))
        mm_per = self._axis_mm_per_deg(axis_idx)
        if sigma_deg is not None and mm_per is not None:
            return float(max(sigma_deg * mm_per, sigma_min))
        if self.sigma_source == "point" or self._encoder_noise_mm is None:
            return sigma_min
        return float(max(self._encoder_noise_mm, sigma_min))

    def _extract_point_arrays(
        self, data_points: Iterable[object], drive_idx: int, sensor_idx: int
    ) -> Tuple[np.ndarray, np.ndarray, Optional[np.ndarray], Optional[np.ndarray]]:
        l_d, l_s, s_d, s_s = [], [], [], []
        for point in data_points:
            try:
                dl = float(self._point_field(point, "l_drive"))
            except (TypeError, ValueError):
                dl = 0.0
            try:
                sl = float(self._point_field(point, "l_sensor"))
            except (TypeError, ValueError):
                sl = 0.0
            if self.use_noise_mean:
                d_mu = _finite_float(self._point_field(point, "l_drive_mu"))
                s_mu = _finite_float(self._point_field(point, "l_sensor_mu"))
                d_from_mu = self._length_from_mu(point, drive_idx) if d_mu is None else d_mu
                s_from_mu = self._length_from_mu(point, sensor_idx) if s_mu is None else s_mu
                if d_from_mu is not None:
                    dl = d_from_mu
                if s_from_mu is not None:
                    sl = s_from_mu
            l_d.append(float(dl))
            l_s.append(float(sl))
            s_d.append(self._sigma_mm_for_point(point, drive_idx))
            s_s.append(self._sigma_mm_for_point(point, sensor_idx))
        return (
            np.asarray(l_d, dtype=float),
            np.asarray(l_s, dtype=float),
            np.asarray(s_d, dtype=float) if s_d else None,
            np.asarray(s_s, dtype=float) if s_s else None,
        )

    @staticmethod
    def _mad_scale(values: np.ndarray) -> float:
        v = np.asarray(values, dtype=float).ravel()
        if v.size == 0 or not np.all(np.isfinite(v)):
            return float("nan")
        med = float(np.median(v))
        scale = _MAD_SCALE * float(np.median(np.abs(v - med)))
        return scale if np.isfinite(scale) and scale > 0.0 else float(np.median(np.abs(v)))

    def _pointwise_stage_settings(self) -> Tuple[int, str, float, bool]:
        stage = max(0, min(2, int(self.pointwise_filter_stage)))
        if stage == 0:
            return 0, "wide-huber", _POINTWISE_HUBER_MULTIPLIERS[0], False
        if stage == 1:
            return 1, "tight-huber", _POINTWISE_HUBER_MULTIPLIERS[1], False
        return 2, "trim", _POINTWISE_HUBER_MULTIPLIERS[1], True

    def _pointwise_residuals(self, coeffs: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        if self.pointwise_residual_mode in ("euclidean", "exact", "distance"):
            return ellipse_euclidean_residuals(coeffs, x, y)
        return ellipse_sampson_residuals(coeffs, x, y)

    def _sigma_l2_for_points(
        self,
        coeffs: np.ndarray,
        l_drive_abs: np.ndarray,
        l_sensor_abs: np.ndarray,
        sigma_drive_mm: np.ndarray,
        sigma_sensor_mm: np.ndarray,
    ) -> Optional[np.ndarray]:
        if not self._noise_norm_available or l_drive_abs.size == 0 or l_sensor_abs.size == 0:
            return None
        sd = np.asarray(sigma_drive_mm, dtype=float).ravel()
        ss = np.asarray(sigma_sensor_mm, dtype=float).ravel()
        if sd.size != l_drive_abs.size or ss.size != l_sensor_abs.size or not (np.all(np.isfinite(sd)) and np.all(np.isfinite(ss))):
            return None
        ld = np.asarray(l_drive_abs, dtype=float).ravel()
        ls = np.asarray(l_sensor_abs, dtype=float).ravel()
        x, y = ld**2, ls**2
        A, B, C, D, E, _F = np.asarray(coeffs, dtype=float).reshape(6)
        gx, gy = 2 * A * x + B * y + D, B * x + 2 * C * y + E
        gnorm = np.maximum(np.hypot(gx, gy), 1e-12)
        sigma_l2 = np.hypot((gx / gnorm) * (2.0 * ld * sd), (gy / gnorm) * (2.0 * ls * ss))
        return np.maximum(sigma_l2, 1e-12) if np.all(np.isfinite(sigma_l2)) else None

    def _pointwise_scale(self, r_norm: np.ndarray, *, scale_override: Optional[float] = None) -> float:
        scale = self._mad_scale(r_norm) if scale_override is None else float(scale_override)
        floor = float(max(self._pointwise_sigma_floor_norm, 1e-12))
        return float(max(scale, floor)) if np.isfinite(scale) and scale > 0.0 else floor

    def _normalize_residuals(self, residuals: np.ndarray, sigma_l2: object) -> Tuple[np.ndarray, str, Optional[np.ndarray]]:
        if self._noise_norm_available and isinstance(sigma_l2, np.ndarray):
            s = np.asarray(sigma_l2, dtype=float).ravel()
            if s.size == residuals.size and np.all(np.isfinite(s)):
                return residuals / s, "sigma", s
        return residuals / float(max(self._l2_scale, 1.0)), "l2_scale", None

    def _pointwise_sweep_residuals(self, sweep: Union[Sweep, dict, _PackedSweep], anchors: np.ndarray) -> Dict[str, object]:
        fixed_abs, drive_idx, sensor_idx, ld_abs, ls_abs, sweep_id, penalty, s_drive, s_sensor = self._reconstruct_lengths(sweep, anchors)
        fixed_indices = self._get_packed_sweep(sweep).fixed_indices
        coeffs = predict_ellipse_coefficients(anchors, fixed_indices, fixed_abs, drive_idx, sensor_idx, dimensions=self.dimensions)
        if coeffs is None:
            return {"sweep_id": str(sweep_id), "residuals": None, "violation_penalty": float(penalty), "num_points": int(ld_abs.size)}
        residuals = self._pointwise_residuals(coeffs, ld_abs**2, ls_abs**2)
        if residuals.size == 0 or not np.all(np.isfinite(residuals)):
            residuals = None
        sigma_l2 = (
            self._sigma_l2_for_points(coeffs, ld_abs, ls_abs, s_drive, s_sensor)
            if residuals is not None and self._noise_norm_available and s_drive is not None and s_sensor is not None
            else None
        )
        return {
            "sweep_id": str(sweep_id),
            "drive_anchor": int(drive_idx),
            "sensor_anchor": int(sensor_idx),
            "l_drive_abs": ld_abs,
            "l_sensor_abs": ls_abs,
            "residuals": residuals,
            "sigma_l2": sigma_l2,
            "violation_penalty": float(penalty),
            "num_points": int(residuals.size) if residuals is not None else int(ld_abs.size),
        }

    def _sweep_metric_value(self, r_norm: np.ndarray, *, inlier_ratio: Optional[float] = None) -> float:
        r = np.asarray(r_norm, dtype=float).ravel()
        if r.size == 0 or not np.all(np.isfinite(r)):
            return float("inf")
        mode = self.sweep_metric
        if mode in ("outlier_ratio", "outlier-ratio", "outliers"):
            return float(max(0.0, 1.0 - float(inlier_ratio))) if inlier_ratio is not None and np.isfinite(inlier_ratio) else float("inf")
        if mode in ("mad", "median_abs_dev", "median-abs-dev"):
            return self._mad_scale(r)
        return float(np.median(np.abs(r)))

    def _pointwise_sweep_info_from_entry(self, entry: Dict[str, object], *, scale_override: Optional[float] = None) -> Dict[str, object]:
        sweep_id = str(entry.get("sweep_id", ""))
        violation = float(entry.get("violation_penalty", 0.0))
        residuals_raw = entry.get("residuals")
        num_points = int(entry.get("num_points") or 0)
        base = {
            "sweep_id": sweep_id, "valid": False, "cost": float("inf"), "rms": float("inf"), "max_abs": float("inf"),
            "violation_penalty": violation, "num_points": num_points, "num_inliers": None, "inlier_ratio": None,
            "scale": None, "trim_threshold": None, "sweep_metric": float("inf"), "_inlier_mask": None,
        }
        if residuals_raw is None:
            return base
        residuals = np.asarray(residuals_raw, dtype=float).ravel()
        num_points = int(residuals.size)
        base["num_points"] = num_points
        if num_points < int(self.min_points) or not np.all(np.isfinite(residuals)):
            return base

        rms = float(np.sqrt(np.mean(residuals**2)))
        max_abs = float(np.max(np.abs(residuals)))
        r_norm, norm_mode, _ = self._normalize_residuals(residuals, entry.get("sigma_l2"))
        if not np.all(np.isfinite(r_norm)):
            return {**base, "rms": rms, "max_abs": max_abs, "norm_mode": norm_mode}

        if not self.pointwise_filtering:
            losses = pseudo_huber_loss(r_norm, delta=self.huber_delta) if self.robust_loss else r_norm**2
            cost = float(np.mean(losses) * self.pointwise_cost_weight)
            return {
                **base, "valid": bool(np.isfinite(cost)), "cost": cost, "rms": rms, "max_abs": max_abs,
                "sweep_metric": self._sweep_metric_value(r_norm), "norm_mode": norm_mode,
                "_r_norm": r_norm, "_r_norm_used": r_norm,
            }

        scale = self._pointwise_scale(r_norm, scale_override=scale_override)
        stage, _name, huber_mult, hard_cut = self._pointwise_stage_settings()
        huber_delta = float(max(huber_mult * scale, 1e-12))
        trim_threshold = float(max(_POINTWISE_TRIM_K * scale, 1e-12))
        inlier_mask = (np.abs(r_norm) <= trim_threshold) if hard_cut else None
        inlier_count = int(np.sum(inlier_mask)) if inlier_mask is not None else num_points
        inlier_ratio = float(inlier_count) / float(num_points) if num_points else 0.0
        r_used = r_norm[inlier_mask] if (inlier_mask is not None and inlier_count >= _POINTWISE_MIN_INLIERS) else r_norm
        cost_unit = float(np.mean(pseudo_huber_loss(r_used, delta=huber_delta) if stage >= 0 else r_used**2))
        metric_r = r_norm[inlier_mask] if (inlier_mask is not None and np.any(inlier_mask)) else r_norm
        sweep_metric = self._sweep_metric_value(metric_r, inlier_ratio=inlier_ratio)
        valid = bool(np.isfinite(cost_unit))
        return {
            **base,
            "valid": valid,
            "cost": float(cost_unit * self.pointwise_cost_weight) if valid else float("inf"),
            "rms": rms,
            "max_abs": max_abs,
            "num_inliers": inlier_count if inlier_mask is not None else None,
            "inlier_ratio": float(inlier_ratio) if np.isfinite(inlier_ratio) else None,
            "scale": float(scale) if np.isfinite(scale) else None,
            "trim_threshold": float(trim_threshold) if np.isfinite(trim_threshold) else None,
            "sweep_metric": sweep_metric if np.isfinite(sweep_metric) else float("inf"),
            "norm_mode": norm_mode,
            "_r_norm": r_norm,
            "_r_norm_used": r_used,
            "_inlier_mask": inlier_mask,
        }

    def _pointwise_entries(self, anchors: np.ndarray, *, include_residual_entries: bool = False):
        key = tuple(float(v) for v in np.asarray(anchors, dtype=float).ravel().tolist())
        cached = self._pointwise_entries_cache.get(key)
        if cached is None:
            residual_entries = [self._pointwise_sweep_residuals(sweep, anchors) for sweep in self._packed_sweeps]
            scale_override = None
            if self.pointwise_filtering and self.pointwise_global_mad:
                r_list = []
                for e in residual_entries:
                    res = e.get("residuals")
                    if isinstance(res, np.ndarray) and res.size and np.all(np.isfinite(res)):
                        r_norm, _, _ = self._normalize_residuals(res, e.get("sigma_l2"))
                        if np.all(np.isfinite(r_norm)):
                            r_list.append(r_norm.ravel())
                if r_list:
                    sc = self._pointwise_scale(np.concatenate(r_list))
                    if np.isfinite(sc):
                        scale_override = sc
            entries = [self._pointwise_sweep_info_from_entry(e, scale_override=scale_override) for e in residual_entries]
            cached = (entries, scale_override, residual_entries)
            self._pointwise_entries_cache[key] = cached
            if len(self._pointwise_entries_cache) > 8:
                self._pointwise_entries_cache.pop(next(iter(self._pointwise_entries_cache)), None)
        entries, scale_override, residual_entries = cached
        return (entries, scale_override, residual_entries) if include_residual_entries else (entries, scale_override)

    def _sweep_wise_keep_mask(self, sweep_metrics: List[float]) -> Tuple[Optional[np.ndarray], Optional[float], Optional[str]]:
        if not self.sweep_wise_filtering:
            return None, None, "disabled"
        metrics = np.asarray(sweep_metrics, dtype=float)
        finite = np.isfinite(metrics)
        count = int(np.sum(finite))
        if count <= 0:
            return None, None, "no-finite"
        data = metrics[finite]
        med = float(np.median(data))
        scale = _MAD_SCALE * float(np.median(np.abs(data - med)))
        if not np.isfinite(scale) or scale <= 0.0:
            scale = max(med, 1e-12)
        scale = float(max(scale, self._pointwise_sigma_floor_norm, 1e-12))
        threshold = float(max(med + _SWEEP_WISE_K * scale, 1e-12))
        keep = metrics <= threshold
        min_keep = int(max(_SWEEP_WISE_MIN_KEEP, np.ceil(_SWEEP_WISE_MIN_KEEP_RATIO * count)))
        reason = f"few-samples ({count} < {_SWEEP_WISE_MIN_SAMPLES})" if count < _SWEEP_WISE_MIN_SAMPLES else "ok"
        if int(np.sum(keep & finite)) < min_keep:
            relaxed = float(np.sort(data)[min(min_keep - 1, data.size - 1)])
            if np.isfinite(relaxed):
                threshold = float(max(threshold, relaxed))
                keep = metrics <= threshold
                reason = f"{reason}; relaxed-min-keep" if reason != "ok" else "relaxed-min-keep"
        return (keep, threshold, reason) if np.any(keep & finite) else (None, threshold, "all-rejected")

    def _evaluate_sweeps(self, anchors: np.ndarray, *, include_residual_entries: bool = False):
        out = self._pointwise_entries(anchors, include_residual_entries=include_residual_entries)
        entries = out[0]
        keep_mask, threshold, reason = self._sweep_wise_keep_mask([float(e.get("sweep_metric", float("inf"))) for e in entries])
        accepted = [
            bool(e.get("valid", False))
            and np.isfinite(float(e.get("cost", float("inf"))))
            and (keep_mask is None or (i < len(keep_mask) and bool(keep_mask[i])))
            for i, e in enumerate(entries)
        ]
        return out, keep_mask, threshold, reason, accepted

    def pointwise_residual_rows(self, anchor_vec: np.ndarray) -> List[Dict[str, object]]:
        """Return per-point residuals (approx mm) for the current pointwise model."""
        anchors = anchor_opt_vec_to_matrix(anchor_vec, self.machine_type, self.num_anchors, self.dimensions)
        l2_scale = float(max(self._l2_scale, 1.0))
        _entries, global_scale, residual_entries = self._pointwise_entries(anchors, include_residual_entries=True)
        rows: List[Dict[str, object]] = []
        for entry in residual_entries:
            res = entry.get("residuals")
            if not isinstance(res, np.ndarray):
                continue
            res = np.asarray(res, dtype=float).ravel()
            ld = np.asarray(entry.get("l_drive_abs"), dtype=float).ravel()
            ls = np.asarray(entry.get("l_sensor_abs"), dtype=float).ravel()
            if res.size == 0 or not np.all(np.isfinite(res)) or ld.size != res.size or ls.size != res.size:
                continue
            denom = np.maximum(ld + ls, 1e-9)
            r_norm, norm_mode, sigma_arr = self._normalize_residuals(res, entry.get("sigma_l2"))
            scale = self._pointwise_scale(r_norm, scale_override=global_scale)
            trim_threshold = float(max(_POINTWISE_TRIM_K * scale, 1e-12))
            cutoff_mm = (trim_threshold * (sigma_arr if norm_mode == "sigma" and sigma_arr is not None else l2_scale)) / denom
            res_mm_signed = res / denom
            for idx in range(res.size):
                if not (np.isfinite(res[idx]) and np.isfinite(res_mm_signed[idx])):
                    continue
                rows.append({
                    "sweep_id": str(entry.get("sweep_id", "")),
                    "point_idx": int(idx),
                    "drive_anchor": int(entry.get("drive_anchor", -1)),
                    "sensor_anchor": int(entry.get("sensor_anchor", -1)),
                    "l_drive_mm": float(ld[idx]),
                    "l_sensor_mm": float(ls[idx]),
                    "residual_l2_signed": float(res[idx]),
                    "residual_l2": float(abs(res[idx])),
                    "residual_z_signed": float(r_norm[idx]),
                    "residual_z": float(abs(r_norm[idx])),
                    "residual_mm_signed": float(res_mm_signed[idx]),
                    "residual_mm": float(abs(res_mm_signed[idx])),
                    "cutoff_mm": float(cutoff_mm[idx]) if np.isfinite(cutoff_mm[idx]) else None,
                    "sigma_noise_mm": float(self._encoder_noise_mm) if self._encoder_noise_mm is not None else None,
                    "sigma_mult": float(self._pointwise_sigma_mult),
                    "sigma_scaled_mm": float(self._pointwise_sigma_scaled_mm) if self._pointwise_sigma_scaled_mm is not None else None,
                    "sigma_min_mm": float(self._pointwise_sigma_min_mm),
                    "sigma_floor_mm": float(self._pointwise_sigma_floor_mm),
                    "sigma_floor_source": str(self._pointwise_sigma_floor_source),
                })
        return rows

    def anchor_residual_vector(self, anchor_vec: np.ndarray) -> np.ndarray:
        """Return a fixed-length residual vector for least-squares anchor proposals."""
        anchors = anchor_opt_vec_to_matrix(anchor_vec, self.machine_type, self.num_anchors, self.dimensions)
        if not self.sweeps:
            return np.zeros(0, dtype=float)
        (entries, global_scale, residual_entries), _keep, _th, _rs, accepted = self._evaluate_sweeps(
            anchors, include_residual_entries=True
        )
        kept_count = sum(accepted)
        underconstrained = kept_count < self._min_sweeps_after_trim
        weight_sum = float(max(kept_count, 1))
        _stage, _name, huber_mult, hard_cut = self._pointwise_stage_settings()

        pieces: List[np.ndarray] = []
        for idx, raw_entry in enumerate(residual_entries):
            num_points = max(0, int(raw_entry.get("num_points") or 0))
            zeros = np.zeros(num_points, dtype=float)
            res = raw_entry.get("residuals")
            if underconstrained or not accepted[idx] or not isinstance(res, np.ndarray):
                pieces.extend((zeros, np.zeros(1, dtype=float)))
                continue
            res_arr = np.asarray(res, dtype=float).ravel()
            if res_arr.size != num_points or res_arr.size == 0 or not np.all(np.isfinite(res_arr)):
                pieces.extend((zeros, np.zeros(1, dtype=float)))
                continue
            r_norm, _, _ = self._normalize_residuals(res_arr, raw_entry.get("sigma_l2"))
            if not np.all(np.isfinite(r_norm)):
                pieces.extend((zeros, np.zeros(1, dtype=float)))
                continue

            entry = entries[idx]
            robust_delta = None
            if self.pointwise_filtering:
                sc = _finite_float(entry.get("scale"))
                scale = sc if sc is not None and sc > 0.0 else self._pointwise_scale(r_norm, scale_override=global_scale)
                if hard_cut and isinstance(entry.get("_inlier_mask"), np.ndarray):
                    mask = np.asarray(entry["_inlier_mask"], dtype=bool).reshape(-1)
                    if mask.size == r_norm.size and int(np.sum(mask)) >= _POINTWISE_MIN_INLIERS:
                        r_norm = np.where(mask, r_norm, 0.0)
                robust_delta = float(max(huber_mult * scale, 1e-12))
            elif self.robust_loss:
                robust_delta = float(max(self.huber_delta, 1e-12))

            elem_cost = pseudo_huber_loss(r_norm, delta=robust_delta) if robust_delta is not None else np.square(r_norm)
            if elem_cost.size == r_norm.size and np.all(np.isfinite(elem_cost)):
                s_factor = float(self.pointwise_cost_weight) / (float(r_norm.size) * weight_sum)
                pieces.append(np.sign(r_norm) * np.sqrt(np.maximum(2.0 * s_factor * elem_cost, 0.0)))
            else:
                pieces.append(zeros)

            viol = _finite_float(entry.get("violation_penalty"))
            pieces.append(np.asarray([np.sqrt(2.0 * viol / weight_sum)], dtype=float) if viol and viol > 0.0 else np.zeros(1, dtype=float))

        pieces.append(np.asarray([np.sqrt(2.0 * _UNDERCONSTRAINED_PENALTY)], dtype=float) if underconstrained else np.zeros(1, dtype=float))
        out = np.concatenate([np.asarray(p, dtype=float).ravel() for p in pieces]) if pieces else np.zeros(0, dtype=float)
        return np.where(np.isfinite(out), out, 1e6).astype(float)

    def residual_vector(self, anchor_vec: np.ndarray) -> np.ndarray:
        return self.anchor_residual_vector(anchor_vec)

    def robustness_diagnostics(self, anchor_vec: np.ndarray, *, top_n: int = 5) -> Dict[str, object]:
        """Return per-sweep diagnostics for active robustness filters."""
        anchors = anchor_opt_vec_to_matrix(anchor_vec, self.machine_type, self.num_anchors, self.dimensions)
        sigma_counts: Dict[str, int] = {"point": 0, "origin": 0, "min": 0, "mixed": 0}
        sigma_total = 0
        for sweep in self.sweeps:
            drive_idx = int(sweep.drive_anchor) if isinstance(sweep, Sweep) else int(sweep.get("drive_anchor", -1))
            sensor_idx = int(sweep.sensor_anchor) if isinstance(sweep, Sweep) else int(sweep.get("sensor_anchor", -1))
            points = (sweep.data_points if isinstance(sweep, Sweep) else sweep.get("data_points")) or []
            if drive_idx < 0 or sensor_idx < 0:
                continue
            for point in points:
                sd, ss = self._sigma_source_for_point(point, drive_idx), self._sigma_source_for_point(point, sensor_idx)
                sigma_total += 1
                key = sd if sd == ss else "mixed"
                sigma_counts[key] = sigma_counts.get(key, 0) + 1

        stage_idx, stage_name, huber_mult, hard_cut = self._pointwise_stage_settings()
        (entries, global_scale), keep_mask, threshold, reason, _ = self._evaluate_sweeps(anchors)
        ratios = [float(e["inlier_ratio"]) for e in entries if _finite_float(e.get("inlier_ratio")) is not None]
        inlier_stats = {"min": float(np.min(ratios)), "median": float(np.median(ratios)), "max": float(np.max(ratios))} if ratios else None
        k_top = max(1, int(top_n))
        worst_inliers = [
            {k: e.get(k) for k in ("sweep_id", "num_inliers", "num_points", "inlier_ratio", "rms")}
            for e in sorted((e for e in entries if e.get("inlier_ratio") is not None), key=lambda e: e["inlier_ratio"])[:k_top]
        ]
        sweep_metrics = [float(e.get("sweep_metric", float("inf"))) for e in entries]
        order = np.argsort(np.asarray(sweep_metrics, dtype=float))[::-1] if sweep_metrics else []
        worst_sweeps = [
            {
                "sweep_id": entries[int(i)].get("sweep_id"),
                "metric": float(entries[int(i)].get("sweep_metric", float("nan"))),
                "keep": bool(keep_mask[int(i)]) if keep_mask is not None else True,
            }
            for i in order[:k_top]
        ]
        return {
            "pointwise_filtering": {
                "enabled": bool(self.pointwise_filtering),
                "stage": int(stage_idx),
                "stage_name": stage_name,
                "huber_multiplier": float(huber_mult),
                "hard_cut": bool(hard_cut),
                "sweeps_total": len(entries),
                "invalid_sweeps": sum(not e.get("valid", False) for e in entries),
                "inlier_ratio_stats": inlier_stats,
                "worst_inliers": worst_inliers,
                "scale_source": "global" if self.pointwise_global_mad else "per-sweep",
                "scale_global": float(global_scale) if global_scale is not None else None,
                "scale_floor": float(self._pointwise_sigma_floor_norm),
                "scale_floor_mm": float(self._pointwise_sigma_floor_mm),
                "sigma_source": self.sigma_source,
                "sigma_source_counts": {**sigma_counts, "total": sigma_total},
                "sigma_floor_deg": float(self._sigma_floor_deg) if self._sigma_floor_deg is not None else None,
                "sigma_noise_mm": float(self._encoder_noise_mm) if self._encoder_noise_mm is not None else None,
                "sigma_mult": float(self._pointwise_sigma_mult),
                "sigma_scaled_mm": float(self._pointwise_sigma_scaled_mm) if self._pointwise_sigma_scaled_mm is not None else None,
                "sigma_min_mm": float(self._pointwise_sigma_min_mm),
                "sigma_model_mm": float(self._pointwise_sigma_model_mm),
                "sigma_used_mm": float(self._pointwise_sigma_floor_mm),
                "sigma_floor_mm": float(self._pointwise_sigma_floor_mm),
                "sigma_floor_source": self._pointwise_sigma_floor_source,
                **dict(self._sigma_components),
            },
            "sweep_wise_filtering": {
                "enabled": bool(self.sweep_wise_filtering),
                "status": str(reason or "disabled"),
                "metric_mode": self.sweep_metric,
                "threshold": float(threshold) if threshold is not None else None,
                "rejected": int(np.sum(~keep_mask)) if keep_mask is not None else 0,
                "worst_sweeps": worst_sweeps,
            },
        }

    def _pointwise_predicted_cost(self, sweep: Union[Sweep, dict, _PackedSweep], anchors: np.ndarray):
        info = self._pointwise_sweep_info_from_entry(self._pointwise_sweep_residuals(sweep, anchors))
        return (
            float(info.get("cost", float("inf"))),
            float(info.get("rms", float("inf"))),
            float(info.get("max_abs", float("inf"))),
            float(info.get("violation_penalty", 0.0)),
            str(info.get("sweep_id", "")),
        )

    def evaluate(self, anchor_vec: np.ndarray) -> float:
        """Compute scalar cost for a flat anchor vector."""
        anchors = anchor_opt_vec_to_matrix(anchor_vec, self.machine_type, self.num_anchors, self.dimensions)
        if not self.sweeps:
            return 0.0
        (entries, _), _keep, _th, _rs, accepted = self._evaluate_sweeps(anchors)
        kept_costs = [
            float(e["cost"]) + float(e.get("violation_penalty", 0.0))
            for e, ok in zip(entries, accepted)
            if ok
        ]
        if len(kept_costs) < self._min_sweeps_after_trim:
            return float(_UNDERCONSTRAINED_PENALTY)
        return float(sum(kept_costs) / len(kept_costs))

    def evaluate_detailed(self, anchor_vec: np.ndarray) -> CostResult:
        """Evaluate cost with per-sweep breakdown and noise metrics."""
        anchors = anchor_opt_vec_to_matrix(anchor_vec, self.machine_type, self.num_anchors, self.dimensions)
        (entries, _), _keep, _th, _rs, accepted = self._evaluate_sweeps(anchors)
        per_sweep_costs: Dict[str, float] = {}
        weights: Dict[str, float] = {}
        num_valid = 0
        num_invalid = 0
        for e, ok in zip(entries, accepted):
            sid = str(e.get("sweep_id", ""))
            if ok:
                weights[sid] = 1.0
                per_sweep_costs[sid] = float(e["cost"]) + float(e.get("violation_penalty", 0.0))
                num_valid += 1
            else:
                weights[sid] = 0.0
                per_sweep_costs[sid] = 0.0
                num_invalid += 1

        if num_valid < self._min_sweeps_after_trim:
            total_cost = float(_UNDERCONSTRAINED_PENALTY)
        else:
            w_sum = max(float(sum(weights.values())), 1.0)
            total_cost = sum(per_sweep_costs[sid] * (weights[sid] / w_sum) for sid in per_sweep_costs)

        z_values, z_trim_values, norm_modes = [], [], []
        for e, ok in zip(entries, accepted):
            if not ok:
                continue
            for key, dest in (("_r_norm", z_values), ("_r_norm_used", z_trim_values)):
                arr = e.get(key)
                if isinstance(arr, np.ndarray):
                    vals = arr.ravel()
                    vals = vals[np.isfinite(vals)]
                    if vals.size:
                        dest.append(vals)
                        if key == "_r_norm" and isinstance(e.get("norm_mode"), str) and e["norm_mode"]:
                            norm_modes.append(e["norm_mode"])

        noise_metrics = None
        if z_values:
            z_all = np.concatenate(z_values)
            n_obs = int(z_all.size)
            if n_obs > 0:
                unique_modes = sorted(set(norm_modes))
                norm_mode = unique_modes[0] if len(unique_modes) == 1 else ("mixed" if unique_modes else None)
                p_count = int(anchor_opt_vector_size(self.machine_type, self.num_anchors, self.dimensions))
                z_trim = np.concatenate(z_trim_values) if z_trim_values else np.zeros(0, dtype=float)
                trim_n = int(z_trim.size) if z_trim_values else None
                z_abs = np.abs(z_all)
                noise_metrics = {
                    "J": float(np.mean(z_all**2)),
                    "chi2_red": float(np.sum(z_all**2) / (n_obs - p_count)) if n_obs > p_count else None,
                    "n_obs": n_obs,
                    "params": p_count,
                    "J_trimmed": float(np.mean(z_trim**2)) if trim_n else None,
                    "chi2_red_trimmed": float(np.sum(z_trim**2) / (trim_n - p_count)) if trim_n and trim_n > p_count else None,
                    "n_obs_trimmed": trim_n,
                    "median_abs_z": float(np.median(z_abs)),
                    "p95_abs_z": float(np.percentile(z_abs, 95)),
                    "outlier_ratio": float(np.mean(z_abs > _POINTWISE_TRIM_K)),
                    "norm_mode": norm_mode,
                    "noise_normalized": bool(norm_mode == "sigma"),
                    "lengths_mode": "mu" if self.use_noise_mean else "raw",
                    "sigma_min_mm": float(self._pointwise_sigma_min_mm),
                    "sigma_model_mm": float(self._pointwise_sigma_model_mm),
                    "sigma_used_mm": float(self._pointwise_sigma_floor_mm),
                    "sigma_floor_deg": float(self._sigma_floor_deg) if self._sigma_floor_deg is not None else None,
                    "sigma_source": self.sigma_source,
                    **dict(self._sigma_components),
                }

        return CostResult(
            total_cost=float(total_cost),
            per_sweep_costs=per_sweep_costs,
            num_valid_sweeps=num_valid,
            num_invalid_sweeps=num_invalid,
            anchor_estimate=anchors,
            noise_metrics=noise_metrics,
        )

    def gradient_numerical(
        self, anchor_vec: np.ndarray, epsilon: float = 1e-6, f0: Optional[float] = None
    ) -> np.ndarray:
        """Finite-difference gradient of the cost."""
        anchor_vec = np.asarray(anchor_vec, dtype=float)
        grad = np.zeros_like(anchor_vec)
        base_cost = self.evaluate(anchor_vec) if f0 is None else float(f0)
        for i in range(len(anchor_vec)):
            x_plus = anchor_vec.copy()
            x_plus[i] += epsilon
            grad[i] = (self.evaluate(x_plus) - base_cost) / epsilon
        return grad
