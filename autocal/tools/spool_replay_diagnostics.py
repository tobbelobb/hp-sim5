"""Explicit research replay of force instruments in raw or archived recordings."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
from typing import Dict, Optional, Tuple

import numpy as np

from autocal.flex import FlexModel, _axis_value, spool_trace_corrections
from autocal.spool_replay import (
    WINDING_INTERVAL_RULE, _spool_trace_inputs, trace_direction_forces_with_sources,
)
from autocal.spool_trace_readings import parse_force_readings, reading_matrix
from autocal.swivel_pulley import swivel_geometry_from_m669


def instrumented_force_context(dataset, *, anchors=None):
    """Use typed instruments on demand. See the force observation contract for station rules."""
    points = [(sweep, point) for sweep in dataset["sweeps"] for point in sweep["data_points"]]
    history = _spool_trace_inputs(dataset, points)
    streams = []
    described = []
    unknown_station = 0
    for segment in dataset["spool_trace"]:
        session = segment["session_id"]
        shape = (dataset["num_anchors"], len(segment["read"]))
        times = np.asarray(segment.get("time_ms") or [np.nan] * shape[1], dtype=float)
        readings = parse_force_readings(segment, shape, session, times)
        described.extend({"session_id": session, **reading.describe()} for reading in readings)
        streams.append([reading_matrix(readings, quantity, shape) for quantity in
                        ("nominal_direction_force", "total_direction_force", "proximal_strand_tension")])
        if segment.get("measured_forces_n") is not None:
            legacy = np.asarray(segment["measured_forces_n"], dtype=float)
            if legacy.shape != shape:
                raise ValueError(f"spool_trace session {session!r} has malformed measured_forces_n")
            unknown_station += int(np.sum(np.isfinite(legacy)))

    def join(index):
        return tuple(np.concatenate([pair[column].T for pair in (entry[index] for entry in streams)])
                     for column in (0, 1))

    nominal, nominal_label = join(0)
    observed, observed_label = join(1)
    proximal, proximal_label = join(2)
    drive = np.where(np.isfinite(nominal), nominal, history.commands_n)
    drive_label = np.where(np.isfinite(nominal), nominal_label, history.command_labels)
    equilibrium = np.where(np.isfinite(observed), observed, drive)
    labels = np.where(np.isfinite(observed), observed_label, drive_label)
    config = dataset.get("config") or {}
    weight = float((config.get("m666_before_data_collection") or {}).get("W", 0.0)) * 9.81
    swivel = swivel_geometry_from_m669(config.get("m669"), dataset["num_anchors"])
    directions, sources = trace_direction_forces_with_sources(
        history.lengths_mm, equilibrium, anchors, swivel, weight, input_sources=labels,
    )
    instrumented = SimpleNamespace(
        lengths_mm=history.lengths_mm, row_ends=history.row_ends, time_ms=history.time_ms,
        session_starts=history.session_starts, sampled_command_state=history.sampled_command_state,
        assumed_command_cells=history.assumed_command_cells, readings=described, unknown_station_readings=unknown_station,
        equilibrium_inputs_n=equilibrium, drive_proxies_n=drive, drive_proxy_labels=drive_label,
        proximal_tensions_n=proximal, proximal_labels=proximal_label,
    )
    return instrumented, directions, sources


def instrumented_spool_corrections(dataset, model, *, anchors=None):
    traced, forces, sources = instrumented_force_context(dataset, anchors=anchors)
    tensions, _ = winding_tensions_with_sources(model, traced, forces, sources)
    return spool_trace_corrections(model, traced.lengths_mm, tensions, traced.row_ends,
                                   force_station="proximal_strand")


def winding_tensions_with_sources(
    model: FlexModel, traced, direction_forces_n, direction_sources,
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


def _projection_model(dataset: dict) -> FlexModel:
    num_anchors = int(dataset["num_anchors"])
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    return FlexModel(spring_k_per_unit_length=1.0, guy_wire_lengths=(),
                     mechanical_advantage=[_axis_value(m666.get("U"), i, 1.0) for i in range(num_anchors)],
                     lines_per_axis=[_axis_value(m666.get("N"), i, 1.0) for i in range(num_anchors)])


def dataset_spool_force_summary(dataset: dict, *, anchors=None) -> Dict[str, object]:
    """Summarize the force inputs of the winding replay by quantity and provenance.

    `direction_counts` labels each trace cell of the G2 equilibrium basis and `winding_counts` the
    strand tension the replay winds at (see `SpoolTraceInputs` and `winding_tensions_with_sources`).
    `winding_intervals` counts winding intervals per label with their longest duration, all under
    `winding_interval_rule`. `sampled_command_state` counts trace cells by the latest firmware reply
    at each retained read; it is not a count of commands. `assumed_command_cells` counts cells whose
    command state rests on the request alone. No field observes the drive's actual mode.
    """
    traced, forces, sources = instrumented_force_context(dataset, anchors=anchors)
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


def load_instrumented_recording(path, sidecars=()):
    """Attach diagnostic saves whose rows match the recorded trace sessions."""
    dataset = json.loads(Path(path).read_text())
    by_session = {segment["session_id"]: segment for segment in dataset["spool_trace"]}
    for path in sidecars:
        sample = json.loads(Path(path).read_text())
        segment = by_session[sample["session_id"]]
        count = len(sample["read"])
        if segment["read"][:count] != sample["read"]:
            raise ValueError(f"{path}: diagnostic rows do not match the encoder history")
        if count == len(segment["read"]):
            segment["force_readings"] = sample["force_readings"]
    return dataset


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sweeps", type=Path)
    parser.add_argument("sidecars", nargs="*", type=Path)
    args = parser.parse_args()
    print(json.dumps(dataset_spool_force_summary(load_instrumented_recording(args.sweeps, args.sidecars)), indent=2))
