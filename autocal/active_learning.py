"""Sweep configuration descriptors and feasible candidate generation."""
from __future__ import annotations

from dataclasses import dataclass
from itertools import combinations, product
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from autocal.sweep_types import MachineConfig, MachineType


@dataclass(frozen=True)
class SweepConfig:
    """Minimal sweep config for planning."""

    fixed_anchors: Tuple[int, ...]
    fixed_deltas_mm: Tuple[float, ...]
    drive_anchor: int
    sensor_anchor: int

    def normalized_key(self, *, tol_mm: float = 1e-3) -> Tuple[object, ...]:
        tol = float(tol_mm)
        if not np.isfinite(tol) or tol <= 0.0:
            tol = 1e-3
        fixed_pairs = tuple(
            (int(idx), float(np.round(float(delta) / tol) * tol))
            for idx, delta in zip(self.fixed_anchors, self.fixed_deltas_mm)
        )
        return (*fixed_pairs, ("d", int(self.drive_anchor)), ("s", int(self.sensor_anchor)))


def _canonical_drive_sensor_pair(
    anchor_a: int, anchor_b: int, forbidden_sensors: Iterable[int]
) -> Optional[Tuple[int, int]]:
    forbidden = set(int(x) for x in forbidden_sensors or [])
    if anchor_a in forbidden and anchor_b in forbidden:
        return None
    if anchor_a in forbidden:
        return int(anchor_a), int(anchor_b)
    if anchor_b in forbidden:
        return int(anchor_b), int(anchor_a)
    return (int(anchor_a), int(anchor_b)) if anchor_a <= anchor_b else (int(anchor_b), int(anchor_a))


def _normalize_fixed_delta_bounds(
    raw_bounds: Optional[Dict[int, Tuple[Optional[float], Optional[float]]]],
) -> Dict[int, Tuple[Optional[float], Optional[float]]]:
    out: Dict[int, Tuple[Optional[float], Optional[float]]] = {}
    if not isinstance(raw_bounds, dict):
        return out
    for raw_idx, raw_pair in raw_bounds.items():
        try:
            idx = int(raw_idx)
        except (TypeError, ValueError):
            continue
        if isinstance(raw_pair, dict):
            raw_lo, raw_hi = raw_pair.get("minFixed"), raw_pair.get("maxFixed")
        elif isinstance(raw_pair, (list, tuple)) and len(raw_pair) >= 2:
            raw_lo, raw_hi = raw_pair[0], raw_pair[1]
        else:
            continue
        def _finite(val):
            try:
                f = float(val)
            except (TypeError, ValueError):
                return None
            return f if np.isfinite(f) else None
        out[idx] = (_finite(raw_lo), _finite(raw_hi))
    return out


def _fixed_delta_within_bounds(
    anchor_idx: int, delta_mm: float, bounds_by_anchor: Dict[int, Tuple[Optional[float], Optional[float]]]
) -> bool:
    bounds = bounds_by_anchor.get(int(anchor_idx))
    if bounds is None:
        return True
    lo, hi = bounds
    value = float(delta_mm)
    return (lo is None or value >= float(lo) - 1e-9) and (hi is None or value <= float(hi) + 1e-9)


def dataset_sweep_configs(dataset: Dict[str, object]) -> List[SweepConfig]:
    sweeps = dataset.get("sweeps")
    if not isinstance(sweeps, list):
        return []
    out: List[SweepConfig] = []
    for sweep in sweeps:
        if not isinstance(sweep, dict):
            continue
        fixed = tuple(int(x) for x in sweep.get("fixed_anchors", []) or [])
        fixed_deltas = tuple(float(x) for x in sweep.get("fixed_lengths", []) or [])
        drive_raw, sensor_raw = sweep.get("drive_anchor"), sweep.get("sensor_anchor")
        if drive_raw is None or sensor_raw is None or len(fixed) != len(fixed_deltas):
            continue
        out.append(SweepConfig(fixed, fixed_deltas, int(drive_raw), int(sensor_raw)))
    return out


def available_sweeps(
    dataset, candidates, *, excluded=(), tolerance_mm=10.0, spacing_mm=0.0,
    exclude_existing=True, relax_spacing=False,
):
    """Exclude completed and rejected moves before spacing new fixed targets."""
    observed = dataset_sweep_configs(dataset)
    if exclude_existing:
        rejected = dataset_sweep_configs({"sweeps": dataset.get("acquisition_rejections", [])})
        seen = {cfg.normalized_key(tol_mm=tolerance_mm) for cfg in [*observed, *rejected, *excluded]}
        candidates = [cfg for cfg in candidates if cfg.normalized_key(tol_mm=tolerance_mm) not in seen]
    if not np.isfinite(spacing_mm) or spacing_mm <= 0:
        return candidates
    history = {}
    for cfg in observed:
        for axis, delta in zip(cfg.fixed_anchors, cfg.fixed_deltas_mm):
            history.setdefault((axis, delta >= 0), []).append(delta)
    spaced = [
        cfg for cfg in candidates
        if not any(
            abs(delta - previous) < spacing_mm
            for axis, delta in zip(cfg.fixed_anchors, cfg.fixed_deltas_mm)
            for previous in history.get((axis, delta >= 0), ())
        )
    ]
    return candidates if relax_spacing and not spaced else spaced


def generate_candidate_sweeps(
    *,
    num_anchors: int,
    dimensions: int,
    fixed_delta_values_mm: Sequence[float],
    machine_type: Optional[str] = None,
    forbidden_sensors: Optional[Sequence[int]] = None,
    must_be_fixed_anchors: Optional[Sequence[int]] = None,
    fixed_delta_bounds_by_anchor: Optional[Dict[int, Tuple[Optional[float], Optional[float]]]] = None,
) -> List[SweepConfig]:
    """Generate sweep candidates compatible with position sweep collection."""
    n, dims = int(num_anchors), int(dimensions)
    fixed_count = max(0, dims - 1)
    if fixed_count <= 0:
        return []
    cfg = None
    forbidden = set(int(x) for x in (forbidden_sensors or []))
    must_be_fixed = set(int(x) for x in (must_be_fixed_anchors or []))
    fixed_delta_bounds = _normalize_fixed_delta_bounds(fixed_delta_bounds_by_anchor)
    if machine_type is not None:
        try:
            cfg = MachineConfig.from_type(MachineType(machine_type))
            forbidden.update(int(x) for x in cfg.carrying_anchors or [])
            must_be_fixed.update(int(x) for x in getattr(cfg, "must_be_fixed_anchors", []) or [])
            for anchor, physical in _normalize_fixed_delta_bounds(
                getattr(cfg, "fixed_anchor_delta_bounds", {})
            ).items():
                requested = fixed_delta_bounds.get(anchor, (None, None))
                lows = [v for v in (physical[0], requested[0]) if v is not None]
                highs = [v for v in (physical[1], requested[1]) if v is not None]
                fixed_delta_bounds[anchor] = (max(lows) if lows else None, min(highs) if highs else None)
        except ValueError:
            pass
    deltas = [float(v) for v in fixed_delta_values_mm if np.isfinite(float(v))]
    if not deltas or len(must_be_fixed) > fixed_count:
        return []
    indices = list(range(n))
    out: List[SweepConfig] = []
    for fixed in combinations(indices, fixed_count):
        fixed = tuple(int(x) for x in fixed)
        if must_be_fixed and not must_be_fixed.issubset(fixed):
            continue
        free = [idx for idx in indices if idx not in fixed]
        for pair in combinations(free, 2):
            canonical = _canonical_drive_sensor_pair(int(pair[0]), int(pair[1]), forbidden)
            if canonical is None:
                continue
            drive, sensor = canonical
            if sensor in forbidden or (cfg is not None and not cfg.sweep_pair_allowed(fixed, drive, sensor)):
                continue
            for fixed_deltas in product(deltas, repeat=fixed_count):
                if all(
                    _fixed_delta_within_bounds(anchor_idx, delta_mm, fixed_delta_bounds)
                    for anchor_idx, delta_mm in zip(fixed, fixed_deltas)
                ):
                    out.append(SweepConfig(fixed, tuple(float(x) for x in fixed_deltas), drive, sensor))
    return out
