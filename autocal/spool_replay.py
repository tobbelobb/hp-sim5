"""Resolve recorded encoder and force histories into point and probe material coordinates."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from autocal.flex import FlexModel, MaterialReplay, _axis_value, replay_spool_material, spool_trace_corrections
from autocal.range_model import StaticEquilibrium, fit_point_positions
from autocal.spool_trace_readings import parse_force_readings, reading_matrix
from autocal.swivel_pulley import line_geometry, swivel_geometry_from_m669


def _config_anchors(config: dict, num_anchors: int) -> Optional[np.ndarray]:
    """Configured (M669) anchors, or None when the config does not list them all."""
    m669 = config.get("m669") or {}
    letters = "ABCDI" if num_anchors == 5 else "ABCDEFGH"[:num_anchors]
    rows = [m669.get(letter) for letter in letters]
    if not all(isinstance(row, (list, tuple)) and len(row) == len(rows[0]) for row in rows):
        return None
    return np.asarray(rows, dtype=float)


COMMAND_OUTCOMES = ("torque", "position", "rejected", "unreported")
SETPOINT_OUTCOMES = ("torque", "position", "unreported")
WINDING_INTERVAL_RULE = ("Each encoder interval winds at the force in effect at its closing read: the command after "
                         "that read, or a reading sampled with it. Changes within the interval are not resolved.")


@dataclass(frozen=True)
class SpoolTraceInputs:
    """Collector trace rows with each force input kept by quantity and by how it is known.

    Labels name the provenance of each cell (physics/force_observation.md):
    `observed:<source>` total direction force at the mover, `proxy:nominal:<source>` a drive-side
    nominal direction estimate such as M569.8, `proxy:command_reported` / `proxy:command_assumed`
    an M569.4 setpoint whose accepting request the firmware did or did not report (`setpoint_outcomes`;
    without it every setpoint is assumed), and `proximal:<source>` a strand reading at the drum.
    Readings whose clock differs from the trace's carry an `:unaligned` suffix. Untyped legacy
    readings are counted, not used.
    """

    lengths_mm: np.ndarray
    time_ms: np.ndarray
    session_starts: np.ndarray
    equilibrium_inputs_n: np.ndarray
    equilibrium_labels: np.ndarray
    drive_proxies_n: np.ndarray
    drive_proxy_labels: np.ndarray
    proximal_tensions_n: np.ndarray
    proximal_labels: np.ndarray
    readings: List[Dict[str, object]]
    unknown_station_readings: int
    sampled_command_state: Dict[str, int]
    assumed_command_cells: int
    row_ends: np.ndarray


def _trace_matrix(values, shape, session, name) -> np.ndarray:
    matrix = np.asarray(values, dtype=float)
    if matrix.shape != shape:
        raise ValueError(f"spool_trace session {session!r} has malformed {name}")
    return matrix


def _spool_trace_inputs(dataset: dict, points, *, include_simulator=False) -> SpoolTraceInputs:
    """Encoder lengths and typed force inputs over the whole collection.

    `forces_n` holds the M569.4 direction-force setpoint in effect after each read (None: position
    mode or no known command). `command_outcomes` holds the firmware reply to the latest request and
    `setpoint_outcomes` the reply to the request that set the setpoint in effect; they differ after a
    rejection.
    `force_readings` follows `autocal.spool_trace_readings`. A legacy `measured_forces_n` declares
    neither station nor source and is excluded. Raises ValueError when the trace cannot place every point.
    """
    num_anchors = int(dataset["num_anchors"])
    mm_per_degree = np.asarray((dataset.get("config") or {}).get("mm_per_degree") or [np.nan] * num_anchors, dtype=float)
    segments = dataset["spool_trace"]
    if not isinstance(segments, list) or not segments:
        raise ValueError("spool_trace must list the collector sessions; recollect the dataset")
    columns = {key: [] for key in ("lengths", "time", "eq", "eq_label", "drive", "drive_label", "prox", "prox_label")}
    sessions, rows, starts, described = {}, 0, [], []
    unknown_station, assumed = 0, 0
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
        # Simulator force snapshots share the transport with real force sensors.
        # Keep them in the recording for instrumented replays only.
        if not include_simulator and isinstance(segment.get("force_readings"), list):
            segment = {**segment, "force_readings": [
                entry for entry in segment["force_readings"]
                if not isinstance(entry, dict) or entry.get("source") != "simulator"
            ]}
        readings = parse_force_readings(segment, shape, session, times)
        described += [{"session_id": session, **reading.describe()} for reading in readings]
        nominal, nominal_label = reading_matrix(readings, "nominal_direction_force", shape)
        observed, observed_label = reading_matrix(readings, "total_direction_force", shape)
        proximal, proximal_label = reading_matrix(readings, "proximal_strand_tension", shape)
        drive = np.where(np.isfinite(nominal), nominal, force)
        drive_label = np.where(np.isfinite(nominal), nominal_label,
                               np.where(np.isfinite(force), command_label, "missing"))
        equilibrium = np.where(np.isfinite(observed), observed, drive)
        equilibrium_label = np.where(np.isfinite(observed), observed_label, drive_label)
        if segment.get("measured_forces_n") is not None:
            legacy = _trace_matrix(segment["measured_forces_n"], shape, session, "measured_forces_n")
            unknown_station += int(np.sum(np.isfinite(legacy)))
        sessions[session] = (rows, reads, count)
        starts.append(rows)
        for key, value in (("lengths", angles.T * mm_per_degree), ("time", times), ("eq", equilibrium.T),
                           ("eq_label", equilibrium_label.T), ("drive", drive.T), ("drive_label", drive_label.T),
                           ("prox", proximal.T), ("prox_label", np.where(np.isfinite(proximal), proximal_label, "missing").T)):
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
        equilibrium_inputs_n=joined["eq"], equilibrium_labels=joined["eq_label"],
        drive_proxies_n=joined["drive"], drive_proxy_labels=joined["drive_label"],
        proximal_tensions_n=joined["prox"], proximal_labels=joined["prox_label"],
        readings=described, unknown_station_readings=unknown_station,
        sampled_command_state=sampled, assumed_command_cells=assumed,
        row_ends=np.asarray(ends, dtype=int),
    )


def trace_direction_forces_with_sources(
    lengths_mm, forces_n, anchors, swivel, weight_n,
    *,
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
            positions, _ = fit_point_positions(anchors, lengths_mm[rows], np.zeros(len(anchors)), swivel=swivel)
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


def winding_tensions_with_sources(
    model: FlexModel, traced: SpoolTraceInputs, direction_forces_n, direction_sources,
) -> Tuple[np.ndarray, np.ndarray]:
    """Proximal strand tension (S5 winding input, N) of every axis on every trace row plus provenance.

    In order of preference: a proximal strand reading as is (`proximal:<source>`); the drive-side proxy
    (nominal estimate or command) projected ideally by `F / (U * N)` (`projected:proxy:...`); otherwise
    the equilibrium direction force projected the same way, which also assumes no B1 transmission
    loss (`projected:estimated`, `projected:observed:<source>`, ...). An observed mover force never
    replaces a drive-side proxy here, and a reading is never inverse-projected.
    """
    proxy = model.proximal_strand_tension_matrix(traced.drive_proxies_n)
    fallback = model.proximal_strand_tension_matrix(direction_forces_n)
    has_reading = np.isfinite(traced.proximal_tensions_n)
    has_proxy = np.isfinite(proxy)
    tensions = np.where(has_reading, traced.proximal_tensions_n, np.where(has_proxy, proxy, fallback))
    projected = np.char.add("projected:", np.where(has_proxy, traced.drive_proxy_labels,
                                                   np.asarray(direction_sources, dtype="<U48")).astype("<U48"))
    labels = np.where(has_reading, traced.proximal_labels,
                      np.where(np.isfinite(tensions), projected, "missing")).astype("<U64")
    return tensions, labels


def _trace_force_context(dataset: dict, points=None, *, include_simulator=False):
    """Trace inputs and G2 direction forces, with row ends at `points` (default: every data point)."""
    if "spool_trace" not in dataset:
        raise ValueError(f"The dataset {UNTRACED_HISTORY_ERROR}, or one without M666 K and V.")
    num_anchors = int(dataset["num_anchors"])
    config = dataset.get("config") or {}
    weight = float((config.get("m666_before_data_collection") or {}).get("W", 0.0)) * 9.81
    swivel = swivel_geometry_from_m669(config.get("m669"), num_anchors)
    anchors = _config_anchors(config, num_anchors)
    if points is None:
        points = [(sweep, point) for sweep in dataset.get("sweeps", []) for point in sweep.get("data_points", [])]
    traced = _spool_trace_inputs(dataset, points, include_simulator=include_simulator)
    forces, sources = trace_direction_forces_with_sources(
        traced.lengths_mm, traced.equilibrium_inputs_n, anchors, swivel, weight,
        input_sources=np.where(np.isfinite(traced.equilibrium_inputs_n), traced.equilibrium_labels, "proxy:none"),
    )
    return traced, forces, sources


def _projection_model(dataset: dict) -> FlexModel:
    num_anchors = int(dataset["num_anchors"])
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    return FlexModel(spring_k_per_unit_length=1.0, guy_wire_lengths=(),
                     mechanical_advantage=[_axis_value(m666.get("U"), i, 1.0) for i in range(num_anchors)],
                     lines_per_axis=[_axis_value(m666.get("N"), i, 1.0) for i in range(num_anchors)])


def dataset_spool_force_summary(dataset: dict, *, include_simulator=False) -> Dict[str, object]:
    """Summarize the force inputs of the winding replay by quantity and provenance.

    `direction_counts` labels each trace cell of the G2 equilibrium basis and `winding_counts` the
    strand tension the replay winds at (see `SpoolTraceInputs` and `winding_tensions_with_sources`).
    `winding_intervals` counts winding intervals per label with their longest duration, all under
    `winding_interval_rule`. `sampled_command_state` counts trace cells by the latest firmware reply
    at each retained read; it is not a count of commands. `assumed_command_cells` counts cells whose
    command state rests on the request alone. No field observes the drive's actual mode.
    """
    traced, forces, sources = _trace_force_context(dataset, include_simulator=include_simulator)
    tensions, labels = winding_tensions_with_sources(_projection_model(dataset), traced, forces, sources)
    lengths = traced.lengths_mm
    intervals: Dict[str, Dict[str, object]] = {}
    missing_wind = 0
    session_start = np.zeros(len(lengths), dtype=bool)
    session_start[traced.session_starts[traced.session_starts < len(lengths)]] = True
    for axis in range(lengths.shape[1]):
        cur, prev_time = 0.0, np.nan
        for row in range(lengths.shape[0]):
            if session_start[row]:
                prev_time = np.nan
            val = lengths[row, axis]
            if np.isfinite(val):
                if float(val) - cur < 0.0:
                    if not np.isfinite(tensions[row, axis]):
                        missing_wind += 1
                    else:
                        entry = intervals.setdefault(str(labels[row, axis]), {"count": 0, "max_duration_ms": None})
                        entry["count"] += 1
                        duration = traced.time_ms[row] - prev_time
                        if np.isfinite(duration):
                            entry["max_duration_ms"] = max(entry["max_duration_ms"] or 0.0, float(duration))
                cur = float(val)
            prev_time = traced.time_ms[row]
    count = lambda array: {str(k): int(v) for k, v in zip(*np.unique(array, return_counts=True))}
    raw_missing = ~np.isfinite(traced.equilibrium_inputs_n) & ~np.isfinite(traced.proximal_tensions_n)
    return {
        "total_entries": int(forces.size),
        "rows": int(lengths.shape[0]),
        "num_anchors": int(dataset["num_anchors"]),
        "raw_missing_entries": int(np.sum(raw_missing)),
        "direction_counts": count(sources),
        "winding_counts": count(labels),
        "readings": traced.readings,
        "unknown_station_readings": int(traced.unknown_station_readings),
        "sampled_command_state": dict(traced.sampled_command_state),
        "assumed_command_cells": int(traced.assumed_command_cells),
        "winding_interval_rule": WINDING_INTERVAL_RULE,
        "winding_intervals": intervals,
        "missing_winding_rows": int(missing_wind),
    }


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


def dataset_spool_corrections(dataset: dict, model: FlexModel, *, include_simulator=False) -> np.ndarray:
    """Drum-storage correction (mm) of every point and line from the winding history.

    Equilibrium completes the G2 direction basis; the winding replays proximal strand tension chosen
    by `winding_tensions_with_sources`, each interval at the force of its closing read.
    """
    traced, forces, sources = _trace_force_context(dataset, include_simulator=include_simulator)
    tensions, _ = winding_tensions_with_sources(model, traced, forces, sources)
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

    def __init__(self, dataset: dict):
        self._levels = _traced_probe_levels(dataset)
        self._samples = {probe: _traced_sample_places(levels) for probe, levels in self._levels.items()}
        self.keys = frozenset(self._levels)
        self._context = None
        self._dataset = dataset
        self._cache: Dict[tuple, tuple] = {}

    def _split(self, model: FlexModel):
        if self._context is None:
            entries = [(None, level) for levels in self._levels.values() for level in levels]
            entries += [(None, place) for samples in self._samples.values()
                        for places in samples.values() for place in places]
            self._context = _trace_force_context(self._dataset, entries)
        traced, forces, sources = self._context
        key = spool_model_key(model, traced.lengths_mm.shape[1])
        if key not in self._cache:
            tensions, _ = winding_tensions_with_sources(model, traced, forces, sources)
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
