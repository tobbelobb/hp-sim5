"""Read fixed-pose probe cycles and reconstruct level and sample coordinates from winding history."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterator, List, NamedTuple, Optional, Tuple

import numpy as np

from autocal.flex import FlexModel, replay_spool_material
from autocal.spool_replay import ProbeSpoolReplay, spool_model_key


def _default_forbidden_anchors(machine_type: str, num_anchors: int) -> List[int]:
    if machine_type in ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced") and num_anchors >= 4:
        return [num_anchors - 1]
    return []


def _cogging_period_deg(dataset: dict, probe: dict, sensor: int) -> float:
    positioning = probe.get("antiphase_positioning")
    if isinstance(positioning, dict):
        period = positioning.get("period_deg")
        if isinstance(period, (int, float)) and np.isfinite(period) and float(period) > 0.0:
            return float(period)
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    j_raw = m666.get("J", 200.0)
    if isinstance(j_raw, (list, tuple)) and sensor < len(j_raw):
        steps = float(j_raw[sensor])
    else:
        try:
            steps = float(j_raw)
        except (TypeError, ValueError):
            steps = 200.0
    if not np.isfinite(steps) or steps < 8.0:
        steps = 200.0
    return 1440.0 / steps


class ProbeRow(NamedTuple):
    """One validated fixed-pose probe in acquisition order.

    Lengths are encoder travel. ProbeMaterial reconstructs material lengths
    at the estimated rope stiffness. The field order is retained for existing
    tuple readers in experiment scripts.
    """

    sweep_idx: int
    probe_idx: int
    direction: int
    pair_id: object
    phase_role: Optional[str]
    antiphase_verified: bool
    phase_levels: Optional[List[dict]]
    sensor: int
    held: List[int]
    forces_n: np.ndarray
    lengths_mm: np.ndarray
    levels: List[dict]
    mm_per_deg: np.ndarray
    period_deg: float

    @property
    def key(self) -> Tuple[int, int]:
        return self.sweep_idx, self.probe_idx


def _probe_rows(dataset: dict) -> Iterator[ProbeRow]:
    config = dataset.get("config") or {}
    mm_raw = config.get("mm_per_degree")
    num_anchors = int(dataset.get("num_anchors", 0))
    machine_type = str(dataset.get("machine_type", ""))
    if mm_raw is None or len(mm_raw) != num_anchors:
        return
    mm_per_deg = np.asarray(mm_raw, dtype=float)
    if not np.all(np.isfinite(mm_per_deg) & (mm_per_deg != 0.0)):
        return
    default_forbidden = _default_forbidden_anchors(machine_type, num_anchors)
    for sweep_idx, sweep in enumerate(dataset.get("sweeps", [])):
        probes = (sweep.get("metadata") or {}).get("compliance_probes") or []
        for probe_idx, probe in enumerate(probes):
            if not isinstance(probe, dict):
                continue
            levels = probe.get("levels") or []
            if len(levels) < 2:
                continue
            try:
                lengths = np.array(
                    [np.asarray(level["mu_deg"], dtype=float) * mm_per_deg for level in levels],
                    dtype=float,
                )
                forces = np.array([float(level["force_n"]) for level in levels], dtype=float)
            except (KeyError, TypeError, ValueError):
                continue
            if lengths.ndim != 2 or lengths.shape[1] != num_anchors:
                continue
            if not (np.all(np.isfinite(lengths)) and np.all(np.isfinite(forces))):
                continue
            sensor = int(probe["sensor_anchor"])
            recorded_held = probe.get("held_anchors")
            if isinstance(recorded_held, list) and recorded_held:
                held = sorted({int(a) for a in recorded_held if 0 <= int(a) < num_anchors and int(a) != sensor})
            else:
                held = sorted(
                    a for a in (
                        {int(a) for a in sweep["fixed_anchors"]}
                        | {int(probe["drive_anchor"])}
                        | set(default_forbidden)
                    )
                    if 0 <= a < num_anchors and a != sensor
                )
            yield ProbeRow(
                sweep_idx,
                probe_idx,
                int(probe.get("direction", 0)),
                probe.get("pair_id"),
                probe.get("phase_role"),
                bool(probe.get("antiphase_verified", False)),
                probe.get("phase_levels"),
                sensor,
                held,
                forces,
                lengths,
                levels,
                mm_per_deg,
                _cogging_period_deg(dataset, probe, sensor),
            )


def _probe_material_lengths(lengths, forces, sensor, model):
    """Sensor rest length over one probe cycle whose earlier drum history is unknown (levels only).

    Kept for historical research runners; estimators use `ProbeMaterial`, which also replays the
    held axes and the settle-trace samples.
    """
    sensor_lengths = np.asarray(lengths, dtype=float)
    levels = np.asarray(forces, dtype=float)
    motion = np.full((sensor_lengths.size, sensor + 1), np.nan)
    motion[:, sensor] = sensor_lengths
    winding = np.full_like(motion, np.nan)
    winding[0, sensor] = levels[0]
    winding[1:, sensor] = (levels[:-1] + levels[1:]) / 2
    replay = replay_spool_material(model, motion, winding, np.arange(1, sensor_lengths.size + 1),
                                   force_station="direction_force", start="unknown")
    return replay.material_mm[:, sensor].tolist(), replay.unknown_payout_mm[:, sensor].tolist()


def _trace_samples(level: dict, mm_per_deg: np.ndarray) -> Optional[np.ndarray]:
    """`(S, N)` encoder lengths of a level's settle-trace samples, or None."""
    trace = level.get("trace")
    if not isinstance(trace, dict):
        return None
    angles = trace.get("angles_deg")
    try:
        ang = np.asarray(angles, dtype=float)
    except (TypeError, ValueError):
        return None
    if ang.ndim != 2 or ang.shape[0] < 1 or ang.shape[1] != len(mm_per_deg) or not np.all(np.isfinite(ang)):
        return None
    return ang * np.asarray(mm_per_deg, dtype=float)


@dataclass(frozen=True)
class ProbeCoordinates:
    """Rest-material coordinates of one compliance probe, every axis, at one model's EA.

    Estimators take increments by subtracting coordinates at the endpoints they select, so every
    level pair and every transient sees one history.

    - `material_mm`: `(L, N)` rest material at each level (mm, positive outwards, up to a per-axis
      constant).
    - `unknown_payout_mm`: `(L, N)` cumulative encoder payout into storage of unknown winding
      tension, converted 1:1 (zero when traced).
    - `traced`: levels placed in the collection's spool trace, so the coordinates are the sweep fit's.
    - `transients`: per level `m` with a settle trace, `(start, samples, end)` material: `(N,)` at
      level `m - 1`, `(S, N)` at each sample, `(N,)` at level `m`, all from one replay.
    """

    material_mm: np.ndarray
    unknown_payout_mm: np.ndarray
    traced: bool
    transients: Dict[int, Tuple[np.ndarray, np.ndarray, np.ndarray]]


def _probe_local_replay(forces, lengths, levels, mm_per_deg, model: FlexModel):
    """One replay of a probe's whole cycle, all axes, from an unknown start (the untraced fallback).

    Rows are the levels with each level's settle-trace samples before it, so reversals inside a
    transient are replayed. Untraced probes record no held-line tension, so every axis winds at the
    interval's mean commanded sensor direction force; against a held line's own force `F_h`, wind-in
    errs by `|rho(F) - rho(F_h)|` of its travel. Payout into storage older than the probe is unknown
    and converted 1:1. Returns `(level material, level unknown, {m: (row slice of samples)}, replay)`.
    """
    forces = np.asarray(forces, dtype=float)
    rows, winding, level_rows, sample_rows = [lengths[0]], [forces[0]], [0], {}
    for m in range(1, len(levels)):
        interval = 0.5 * (forces[m - 1] + forces[m])
        samples = _trace_samples(levels[m], mm_per_deg)
        if samples is not None:
            sample_rows[m] = slice(len(rows), len(rows) + samples.shape[0])
            rows.extend(samples)
            winding.extend([interval] * samples.shape[0])
        level_rows.append(len(rows))
        rows.append(lengths[m])
        winding.append(interval)
    motion = np.asarray(rows, dtype=float)
    tensions = np.repeat(np.asarray(winding, dtype=float)[:, None], motion.shape[1], axis=1)
    replay = replay_spool_material(model, motion, tensions, np.arange(1, motion.shape[0] + 1),
                                   force_station="direction_force", start="unknown")
    return level_rows, sample_rows, replay


class ProbeMaterial:
    """The one source of compliance-probe material coordinates (S5/S6, A14).

    Traced probes take the shared spool-trace replay the sweep fit uses (`ProbeSpoolReplay`); their
    settle samples too, when the collector recorded each sample's read. Untraced probes replay their
    own cycle once, all axes and settle samples together, from an unknown start. Without drum
    storage, material is the encoder length. Results are cached per probe and model EA.
    """

    def __init__(self, dataset: dict, *, anchors=None, home_offsets_mm=None):
        self.traced = ProbeSpoolReplay(dataset, anchors=anchors, home_offsets_mm=home_offsets_mm)
        self._cache: Dict[tuple, ProbeCoordinates] = {}

    def coordinates(self, model: FlexModel, row: ProbeRow) -> ProbeCoordinates:
        forces, lengths = row.forces_n, row.lengths_mm
        levels, mm_per_deg = row.levels, row.mm_per_deg
        key = (*row.key, spool_model_key(model, lengths.shape[1]))
        if key in self._cache:
            return self._cache[key]
        traced = row.key in self.traced.keys
        if not model.has_spool_physics:
            transients = {}
            for m in range(1, len(levels)):
                samples = _trace_samples(levels[m], mm_per_deg)
                if samples is not None:
                    transients[m] = (lengths[m - 1], samples, lengths[m])
            coords = ProbeCoordinates(lengths, np.zeros_like(lengths), traced, transients)
        else:
            level_rows, sample_rows, local = _probe_local_replay(forces, lengths, levels, mm_per_deg, model)
            local_transients = {m: (local.material_mm[level_rows[m - 1]], local.material_mm[rows],
                                    local.material_mm[level_rows[m]]) for m, rows in sample_rows.items()}
            if traced:
                replay = self.traced.replays(model)[row.key]
                material = lengths + replay.correction_mm
                transients = dict(local_transients)
                for m, sample in self.traced.sample_replays(model).get(row.key, {}).items():
                    samples = _trace_samples(levels[m], mm_per_deg)
                    if samples is not None and samples.shape[0] == sample.length_mm.shape[0]:
                        transients[m] = (material[m - 1], samples + sample.correction_mm, material[m])
                coords = ProbeCoordinates(material, np.zeros_like(lengths), True, transients)
            else:
                coords = ProbeCoordinates(local.material_mm[level_rows], local.unknown_payout_mm[level_rows],
                                          False, local_transients)
        self._cache[key] = coords
        return coords
