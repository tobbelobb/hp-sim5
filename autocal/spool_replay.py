"""Resolve recorded encoder and force histories into point and probe material coordinates."""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from autocal.flex import FlexModel, MaterialReplay, replay_spool_material, spool_trace_corrections
from autocal.range_model import StaticEquilibrium, fit_point_positions
from autocal.swivel_pulley import line_geometry, swivel_geometry_from_m669


COMMAND_OUTCOMES = ("torque", "position", "rejected", "unreported")
SETPOINT_OUTCOMES = ("torque", "position", "unreported")
WINDING_INTERVAL_RULE = ("Each encoder interval winds at the force in effect at its closing read: the command after "
                         "that read, or a reading sampled with it. Changes within the interval are not resolved.")


def check_trace_column_prefix(short_rows: Sequence, long_rows: Sequence, rows: int, long_count: int, axes: int, where: str) -> None:
    for name, matrix, count in (("earlier", short_rows, rows), ("later", long_rows, long_count)):
        if (not isinstance(matrix, list) or len(matrix) != axes
                or any(not isinstance(axis, list) or len(axis) != count for axis in matrix)):
            raise ValueError(f"{where} has malformed dimensions in the {name} snapshot")
    if any(whole[:rows] != part for whole, part in zip(long_rows, short_rows)):
        raise ValueError(f"{where} diverges between snapshots")


def check_observation_snapshot_extends(short: dict, long: dict) -> None:
    """Check that the later encoder and command snapshot extends the earlier one."""
    session = short.get("session_id")
    rows, long_count = len(short["read"]), len(long["read"])
    if short.get("clock") != long.get("clock"):
        raise ValueError(f"spool_trace session {session!r} has diverging snapshots: clock differs")
    if long["read"][:rows] != short["read"] or long.get("time_ms", [])[:rows] != short.get("time_ms", []):
        raise ValueError(f"spool_trace session {session!r} has diverging snapshots")
    axes = len(long.get("angles_deg") or [])
    for key in ("angles_deg", "forces_n", "requested_forces_n", "command_outcomes", "setpoint_outcomes"):
        if (key in short) != (key in long):
            raise ValueError(f"spool_trace session {session!r} has diverging snapshots: {key} is in only one")
        if key in long:
            check_trace_column_prefix(short[key], long[key], rows, long_count, axes,
                                      f"spool_trace session {session!r} has diverging snapshots: {key}")


@dataclass(frozen=True)
class SpoolTraceInputs:
    """Encoder rows and requested force setpoints from the G-code history."""

    lengths_mm: np.ndarray
    time_ms: np.ndarray
    session_starts: np.ndarray
    commands_n: np.ndarray
    command_labels: np.ndarray
    sampled_command_state: Dict[str, int]
    assumed_command_cells: int
    row_ends: np.ndarray


def _trace_matrix(values, shape, session, name) -> np.ndarray:
    matrix = np.asarray(values, dtype=float)
    if matrix.shape != shape:
        raise ValueError(f"spool_trace session {session!r} has malformed {name}")
    return matrix


def _spool_trace_inputs(dataset: dict, points) -> SpoolTraceInputs:
    """Encoder lengths and commands over the whole collection.

    `forces_n` holds the M569.4 direction-force setpoint in effect after each read (None: position
    mode or no known command). `command_outcomes` holds the firmware reply to the latest request and
    `setpoint_outcomes` the reply to the request that set the setpoint in effect; they differ after a
    rejection.
    Raises ValueError when the trace cannot place every point.
    """
    num_anchors = int(dataset["num_anchors"])
    mm_per_degree = np.asarray((dataset.get("config") or {}).get("mm_per_degree") or [np.nan] * num_anchors, dtype=float)
    segments = dataset["spool_trace"]
    if not isinstance(segments, list) or not segments:
        raise ValueError("spool_trace must list the collector sessions; recollect the dataset")
    columns = {key: [] for key in ("lengths", "time", "command", "label")}
    sessions, rows, starts = {}, 0, []
    assumed = 0
    sampled = {key: 0 for key in COMMAND_OUTCOMES}
    for segment in segments:
        session = segment.get("session_id")
        reads = np.asarray(segment.get("read", []), dtype=float)
        count = segment.get("read_count")
        angles = np.asarray(segment.get("angles_deg", []), dtype=float).reshape(-1, reads.size)
        force = np.asarray(segment.get("forces_n", []), dtype=float).reshape(-1, reads.size)
        if (not session or session in sessions or not isinstance(count, int) or reads.ndim != 1
                or angles.shape != (num_anchors, reads.size) or force.shape != angles.shape
                or np.any(np.diff(reads) <= 0) or (reads.size and (reads[0] < 0 or reads[-1] >= count))):
            raise ValueError(f"spool_trace session {session!r} is malformed")
        if segment.get("encoder_rezeroed"):
            raise ValueError(f"spool_trace session {session!r} re-zeroed its encoders mid-history")
        if not np.allclose(np.asarray(segment.get("mm_per_degree"), dtype=float), mm_per_degree):
            raise ValueError(f"spool_trace session {session!r} has another mm_per_degree than the config")
        if segment.get("force_source", "commanded") != "commanded":
            raise ValueError(
                f"spool_trace session {session!r} declares force_source {segment.get('force_source')!r}, but "
                "forces_n holds M569.4 direction commands; list readings in force_readings")
        shape = angles.shape
        if segment.get("requested_forces_n") is not None:
            _trace_matrix(segment["requested_forces_n"], shape, session, "requested_forces_n")
        outcomes = segment.get("command_outcomes")
        if outcomes is not None:
            cells = np.asarray(outcomes, dtype=object)
            if cells.shape != shape:
                raise ValueError(f"spool_trace session {session!r} has malformed command_outcomes")
            for cell in cells.ravel():
                if cell is not None and cell not in sampled:
                    raise ValueError(f"spool_trace session {session!r} has unknown command outcome {cell!r}")
                if cell is not None:
                    sampled[cell] += 1
        # The reply behind the setpoint in effect, which a later rejected request does not change.
        setpoints = segment.get("setpoint_outcomes")
        if setpoints is not None:
            setpoint_cells = np.asarray(setpoints, dtype=object)
            if setpoint_cells.shape != shape:
                raise ValueError(f"spool_trace session {session!r} has malformed setpoint_outcomes")
            for cell in setpoint_cells.ravel():
                if cell is not None and cell not in SETPOINT_OUTCOMES:
                    raise ValueError(f"spool_trace session {session!r} has unknown setpoint outcome {cell!r}")
            reported = setpoint_cells == "torque"
            assumed += int(np.sum(setpoint_cells == "unreported"))
        else:
            reported = np.zeros(shape, dtype=bool)
            assumed += int(np.sum(np.isfinite(force)))
        command_label = np.where(reported, "proxy:command_reported", "proxy:command_assumed")
        times = np.asarray(segment.get("time_ms") or [np.nan] * reads.size, dtype=float)
        if times.shape != reads.shape:
            raise ValueError(f"spool_trace session {session!r} has malformed time_ms")
        sessions[session] = (rows, reads, count)
        starts.append(rows)
        for key, value in (("lengths", angles.T * mm_per_degree), ("time", times),
                           ("command", force.T), ("label", command_label.T)):
            columns[key].append(value)
        rows += reads.size
    ends = []
    for _, point in points:
        session, count = point.get("spool_trace_session"), point.get("spool_trace_reads")
        if session not in sessions or not isinstance(count, int) or not 0 <= count <= sessions[session][2]:
            raise ValueError("a data point is missing from spool_trace; traced and untraced "
                             "collections cannot be merged")
        start, reads, _ = sessions[session]
        ends.append(start + int(np.searchsorted(reads, count, side="left")))
    joined = {key: np.concatenate(value) for key, value in columns.items()}
    return SpoolTraceInputs(
        lengths_mm=joined["lengths"], time_ms=joined["time"], session_starts=np.asarray(starts, dtype=int),
        commands_n=joined["command"], command_labels=joined["label"],
        sampled_command_state=sampled, assumed_command_cells=assumed,
        row_ends=np.asarray(ends, dtype=int),
    )


def trace_direction_forces_with_sources(
    lengths_mm, forces_n, anchors, swivel, weight_n,
    *,
    home_offsets_mm=None,
    input_source: str = "proxy:command_assumed",
    input_sources: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Direction force (G2 basis, N) of every axis on every trace row plus per-cell provenance.

    Finite inputs are observations (`observed:<source>`) or proxies (`proxy:...`) of the pull at the
    mover. Unknown entries are solved from static equilibrium with them (`"estimated"`), then the last
    finite value is carried forward (`"carried"`); the rest stay `np.nan` (`"missing"`).
    """
    def _valid(label: str) -> bool:
        return label.startswith(("observed:", "proxy:"))

    if not _valid(input_source):
        raise ValueError(f"input_source must be an observed: or proxy: label, got {input_source!r}")
    tensions = np.array(forces_n, dtype=float)
    unknown = ~np.isfinite(tensions)
    if input_sources is not None:
        src_arr = np.asarray(input_sources, dtype=str)
        if src_arr.shape != tensions.shape:
            raise ValueError(f"input_sources shape {src_arr.shape} must match forces_n {tensions.shape}")
        if any(not _valid(label) for label in src_arr[~unknown]):
            raise ValueError("Finite input_sources entries must be observed: or proxy: labels")
        sources = np.where(unknown, "missing", src_arr).astype("<U48")
    else:
        sources = np.where(unknown, "missing", input_source).astype("<U48")
    if anchors is not None and len(tensions):
        dims = anchors.shape[1]
        rows = np.flatnonzero(unknown.any(axis=1) & (unknown.sum(axis=1) <= dims))
        if len(rows):
            offsets = np.zeros(len(anchors)) if home_offsets_mm is None else home_offsets_mm
            positions, _ = fit_point_positions(anchors, lengths_mm[rows], offsets, swivel=swivel)
            _, directions = line_geometry(anchors, positions, swivel=swivel)
            known = tensions[rows]
            balance = StaticEquilibrium.from_forces(known, weight_n, dims, ridge=1e-9)
            solution = balance.solve(directions)
            tensions[rows] = np.where(unknown[rows], np.maximum(solution, 0.0), known)
            est_mask = np.zeros_like(unknown)
            est_mask[rows] = unknown[rows]
            sources = np.where(est_mask, "estimated", sources)
    # Carry each axis's last finite force forward; leave unobserved leading entries as NaN ("missing").
    for axis in range(tensions.shape[1]):
        finite = np.isfinite(tensions[:, axis])
        last = np.maximum.accumulate(np.where(finite, np.arange(len(tensions)), -1))
        carry = (~finite) & (last >= 0)
        if np.any(carry):
            tensions[carry, axis] = tensions[last[carry], axis]
            sources[carry, axis] = "carried"
    return tensions, sources


def trace_direction_forces(lengths_mm, forces_n, anchors, swivel, weight_n) -> np.ndarray:
    """Direction force (G2 basis, N) of every axis on every trace row."""
    forces, _ = trace_direction_forces_with_sources(lengths_mm, forces_n, anchors, swivel, weight_n)
    return forces


def _trace_force_context(dataset: dict, points=None, *, anchors=None, home_offsets_mm=None, travel=None):
    """Trace inputs and G2 direction forces, with row ends at `points` (default: every data point)."""
    if "spool_trace" not in dataset:
        raise ValueError(f"The dataset {UNTRACED_HISTORY_ERROR}, or one without M666 K and V.")
    num_anchors = int(dataset["num_anchors"])
    config = dataset.get("config") or {}
    weight = float((config.get("m666_before_data_collection") or {}).get("W", 0.0)) * 9.81
    swivel = swivel_geometry_from_m669(config.get("m669"), num_anchors)
    if points is None:
        points = [(sweep, point) for sweep in dataset.get("sweeps", []) for point in sweep.get("data_points", [])]
    if anchors is not None:
        anchors = np.asarray(anchors, dtype=float)
    traced = _spool_trace_inputs(dataset, points)
    if travel is not None:
        traced = replace(traced, lengths_mm=travel.payout(traced.lengths_mm))
    forces, sources = trace_direction_forces_with_sources(
        traced.lengths_mm, traced.commands_n, anchors, swivel, weight,
        home_offsets_mm=home_offsets_mm,
        input_sources=traced.command_labels,
    )
    return traced, forces, sources


UNTRACED_HISTORY_ERROR = ("was collected without spool_trace, the encoder history that drum storage (M666 K/V) "
                          "is replayed from, and that history cannot be reconstructed. Start a fresh calibration "
                          "with a new dataset")


def untraced_history_error(dataset: dict) -> Optional[str]:
    """Why new sweeps cannot be appended to `dataset`, or None when they can.

    The collector always records spool_trace, so untraced points predate it. They are refused even
    with K and V at zero: the new collection may enable them, and the old points have no history.
    """
    if "spool_trace" in dataset or not any(sweep.get("data_points") for sweep in dataset.get("sweeps", [])):
        return None
    return f"The dataset {UNTRACED_HISTORY_ERROR}."


def _estimated_winding_tensions(model, direction_forces):
    tensions = model.proximal_strand_tension_matrix(direction_forces)
    # Before any load is estimable on an axis, use the same assumed tension as
    # the prewound baseline. This is a material-model prior, not a force reading.
    basis = model._arrays_for(tensions.shape[1])
    initial = basis["t_initial_storage"] * basis["inv_ma_strands"]
    return np.where(np.isfinite(tensions), tensions, initial)


def dataset_spool_corrections(dataset: dict, model: FlexModel, *, anchors=None, home_offsets_mm=None) -> np.ndarray:
    """Drum-storage correction from commands, optionally with encoder-fitted geometry."""
    traced, forces, _ = _trace_force_context(dataset, anchors=anchors, home_offsets_mm=home_offsets_mm)
    tensions = _estimated_winding_tensions(model, forces)
    return spool_trace_corrections(model, traced.lengths_mm, tensions, traced.row_ends,
                                   force_station="proximal_strand")


def _traced_sample_places(levels: List[dict]) -> Dict[int, List[dict]]:
    """Trace places of each level's settle-trace samples, when the collector recorded them.

    `trace.reads[k]` is the read count just after sample `k`, in the level's own session. Levels
    without them (older collections) are absent.
    """
    places = {}
    for m, level in enumerate(levels):
        trace = level.get("trace")
        reads = trace.get("reads") if isinstance(trace, dict) else None
        angles = trace.get("angles_deg") if isinstance(trace, dict) else None
        if (isinstance(reads, list) and isinstance(angles, list) and len(reads) == len(angles) > 0
                and all(isinstance(r, int) for r in reads) and all(b >= a for a, b in zip(reads, reads[1:]))):
            places[m] = [{"spool_trace_session": level["spool_trace_session"], "spool_trace_reads": r}
                         for r in reads]
    return places


def _traced_probe_levels(dataset: dict) -> Dict[Tuple[int, int], List[dict]]:
    """Compliance probes, by `(sweep, probe)` index, whose every level records its place in spool_trace."""
    if "spool_trace" not in dataset:
        return {}
    traced = {}
    for sweep_idx, sweep in enumerate(dataset.get("sweeps", [])):
        for probe_idx, probe in enumerate((sweep.get("metadata") or {}).get("compliance_probes") or []):
            levels = probe.get("levels") if isinstance(probe, dict) else None
            if levels and all(isinstance(level, dict) and level.get("spool_trace_session")
                              and isinstance(level.get("spool_trace_reads"), int) for level in levels):
                traced[(sweep_idx, probe_idx)] = levels
    return traced


def spool_model_key(model: FlexModel, num_axes: int) -> tuple:
    """Everything a material replay depends on in `model`, for caching replays per candidate EA."""
    vec = model._arrays_for(num_axes)
    return (model.has_spool_physics, model.strained_spool_storage, model.spool_flattening,
            *(tuple(vec[name]) for name in ("ea_rope", "rho_init", "flat_coeff", "inv_ma_strands")))


class ProbeSpoolReplay:
    """Material coordinate at traced compliance-probe levels, from the replay the data points use.

    The trace records every encoder read of the collection, probes included, so a probe level that
    records `spool_trace_session` and `spool_trace_reads` sits at a known place in the one winding
    history. Its material increments then equal the sweep fit's for the same motion, force basis and
    candidate EA. Probes without these fields are absent from `keys` and use the probe-local
    fallback with an unknown start.
    """

    def __init__(self, dataset: dict, *, anchors=None, home_offsets_mm=None):
        self._levels = _traced_probe_levels(dataset)
        self._samples = {probe: _traced_sample_places(levels) for probe, levels in self._levels.items()}
        self.keys = frozenset(self._levels)
        self._context = None
        self._dataset = dataset
        self._anchors = anchors
        self._home_offsets_mm = home_offsets_mm
        self._cache: Dict[tuple, tuple] = {}

    def _split(self, model: FlexModel):
        if self._context is None:
            entries = [(None, level) for levels in self._levels.values() for level in levels]
            entries += [(None, place) for samples in self._samples.values()
                        for places in samples.values() for place in places]
            self._context = _trace_force_context(self._dataset, entries, anchors=self._anchors,
                                                 home_offsets_mm=self._home_offsets_mm)
        traced, forces, _ = self._context
        key = spool_model_key(model, traced.lengths_mm.shape[1])
        if key not in self._cache:
            tensions = _estimated_winding_tensions(model, forces)
            replay = replay_spool_material(model, traced.lengths_mm, tensions, traced.row_ends,
                                           force_station="proximal_strand")

            def take(count):
                nonlocal start
                rows = slice(start, start + count)
                start += count
                return MaterialReplay(replay.length_mm[rows], replay.material_mm[rows], replay.unknown_payout_mm[rows])

            start = 0
            levels = {probe: take(len(rows)) for probe, rows in self._levels.items()}
            samples = {probe: {m: take(len(places)) for m, places in by_level.items()}
                       for probe, by_level in self._samples.items()}
            self._cache[key] = (levels, samples)
        return self._cache[key]

    def replays(self, model: FlexModel) -> Dict[Tuple[int, int], MaterialReplay]:
        """One `MaterialReplay` of all axes per traced probe, rows in level order, at `model`'s EA."""
        return self._split(model)[0] if self.keys else {}

    def sample_replays(self, model: FlexModel) -> Dict[Tuple[int, int], Dict[int, MaterialReplay]]:
        """Per traced probe and level, the replay at each settle-trace sample that records its read."""
        return self._split(model)[1] if self.keys else {}
