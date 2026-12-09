"""Force readings carried by the collector spool trace, typed by quantity and by how they are known.

This is the trace-side form of the observation contract in physics/force_observation.md.
Each entry of a trace segment's `force_readings` is one stream:

    quantity      "proximal_strand_tension"  tension of one strand at the drum (S5 winding input)
                  "total_direction_force"    pull on the mover along the axis, observed at the
                                             mover boundary (G2 equilibrium input)
                  "nominal_direction_force"  direction-equivalent estimate inferred at the drive,
                                             e.g. RRF M569.8; a proxy, never a mover observation
    source        "simulator" (model state), "sensor" (physical measurement) or
                  "firmware" (a firmware inference from drive quantities)
    instrument    what produced the values, e.g. "native cable solver", "RRF M569.8", a sensor ID
    locations     one entry per axis: where the value applies (strand or leg IDs, sensor mount)
    clock         name of the clock behind `sample_time_ms`
    alignment_tolerance_ms  largest |sample time - encoder read time| for a value to count as
                  sampled with its read
    values_n      per axis, per trace row; null where there is no reading. Tensile magnitudes:
                  a negative value is rejected unless `negative_values` is "unavailable", which
                  drops it as a declared processing step. Nothing clips readings to zero.
    sample_time_ms  sample time of each value on `clock`
    generation, sample_ids    simulator scene generation and physics step of each value
    calibration   sensor calibration reference (sensor source)
    inference     {raw_quantity, raw_unit, conversion, assumptions, raw_values?} for any value
                  converted from another quantity; required for nominal_direction_force
    strand_values_n  optional, per axis, per trace row: the tension of each strand listed in
                  `locations[axis]["strands"]` that a value was reduced from, e.g. the parallel
                  proximal strands of one drum. Null where the value is null.

A value applies to the trace row whose encoder read it accompanies. When the stream's clock is
the trace's `clock`, every sample time must lie within `alignment_tolerance_ms` of its read
(`timing: "aligned"`). Otherwise the alignment is unknown: the values are kept, their labels end
in `:unaligned`, and the summary reports them. The winding replay applies the force at a row's
read to the whole interval since the previous read.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

QUANTITY_SOURCES: Dict[str, Tuple[str, ...]] = {
    "proximal_strand_tension": ("simulator", "sensor"),
    "total_direction_force": ("simulator", "sensor"),
    "nominal_direction_force": ("firmware", "simulator", "sensor"),
}
SOURCE_HINTS = {
    ("firmware", "total_direction_force"): "a firmware estimate from drive current is a nominal_direction_force, "
                                           "not a force observed at the mover",
    ("firmware", "proximal_strand_tension"): "firmware infers forces from drive quantities; record the estimate "
                                             "as a nominal_direction_force",
}
# Per-row columns of a trace segment, each one list per axis of one value per stored read.
ROW_COLUMNS = ("angles_deg", "forces_n", "requested_forces_n", "command_outcomes", "setpoint_outcomes",
               "measured_forces_n")
NEGATIVE_VALUE_RULES = ("reject", "unavailable")
READING_ROW_KEYS = ("values_n", "sample_time_ms", "sample_ids", "strand_values_n")


@dataclass(frozen=True)
class ForceReading:
    quantity: str
    source: str
    instrument: str
    clock: str
    values_n: np.ndarray
    sample_time_ms: np.ndarray
    assumptions: Tuple[str, ...]
    timing: str
    alignment_tolerance_ms: float
    max_abs_lag_ms: Optional[float]
    negative_values: str
    dropped_negative: int

    @property
    def label(self) -> str:
        if self.quantity == "nominal_direction_force":
            base = f"proxy:nominal:{self.source}"
        elif self.quantity == "total_direction_force":
            base = f"observed:{self.source}"
        else:
            base = f"proximal:{self.source}"
        return base if self.timing == "aligned" else f"{base}:unaligned"

    def describe(self) -> Dict[str, object]:
        return {"quantity": self.quantity, "source": self.source, "instrument": self.instrument,
                "clock": self.clock, "cells": int(np.sum(np.isfinite(self.values_n))),
                "assumptions": list(self.assumptions), "timing": self.timing,
                "alignment_tolerance_ms": self.alignment_tolerance_ms, "max_abs_lag_ms": self.max_abs_lag_ms,
                "negative_values": self.negative_values, "dropped_negative": self.dropped_negative}


def _text(entry: dict, key: str, where: str) -> str:
    value = entry.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{where} needs a non-empty {key}")
    return value


def _rows(values, shape, where: str, name: str) -> np.ndarray:
    try:
        matrix = np.asarray(values, dtype=float)
    except (TypeError, ValueError):
        raise ValueError(f"{where} has malformed {name}") from None
    if matrix.shape != shape:
        raise ValueError(f"{where} has malformed {name}")
    return matrix


def _check_strand_values(strands, values: np.ndarray, locations: list, shape, where: str) -> None:
    """Each value's per-strand tensions, listed in locations order, average to the value."""
    if (not isinstance(strands, list) or len(strands) != shape[0]
            or any(not isinstance(axis, list) or len(axis) != shape[1] for axis in strands)):
        raise ValueError(f"{where} has malformed strand_values_n")
    for axis, row in np.ndindex(*shape):
        cell = strands[axis][row]
        if not np.isfinite(values[axis, row]):
            continue
        listed = (locations[axis] or {}).get("strands")
        if (not isinstance(cell, list) or not isinstance(listed, list) or len(cell) != len(listed)
                or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and np.isfinite(v) for v in cell)):
            raise ValueError(f"{where} needs one strand_values_n entry per listed strand on axis {axis}, row {row}")
        if not np.isclose(np.mean(cell), values[axis, row], rtol=1e-9, atol=1e-9):
            raise ValueError(f"{where} values_n on axis {axis}, row {row} is not the mean of its strand_values_n")


def parse_force_readings(segment: dict, shape: Tuple[int, int], session,
                         read_time_ms: Optional[np.ndarray] = None) -> List[ForceReading]:
    """Validated readings of one trace segment; `shape` is (axes, rows).

    `read_time_ms` holds the encoder read time of each row on the segment's `clock`.
    """
    trace_clock = segment.get("clock")
    reads = np.full(shape[1], np.nan) if read_time_ms is None else np.asarray(read_time_ms, dtype=float)
    readings = []
    for index, entry in enumerate(segment.get("force_readings") or []):
        where = f"spool_trace session {session!r} force_readings[{index}]"
        if not isinstance(entry, dict):
            raise ValueError(f"{where} must be an object")
        quantity, source = entry.get("quantity"), entry.get("source")
        if quantity not in QUANTITY_SOURCES:
            raise ValueError(f"{where} has unsupported quantity {quantity!r}; expected one of {tuple(QUANTITY_SOURCES)}")
        if source not in QUANTITY_SOURCES[quantity]:
            hint = SOURCE_HINTS.get((source, quantity), f"expected one of {QUANTITY_SOURCES[quantity]}")
            raise ValueError(f"{where} cannot have source {source!r} for {quantity}: {hint}")
        instrument, clock = _text(entry, "instrument", where), _text(entry, "clock", where)
        values = _rows(entry.get("values_n"), shape, where, "values_n")
        rule = entry.get("negative_values", "reject")
        if rule not in NEGATIVE_VALUE_RULES:
            raise ValueError(f"{where} has unknown negative_values rule {rule!r}; expected one of {NEGATIVE_VALUE_RULES}")
        negative = np.isfinite(values) & (values < 0.0)
        if np.any(negative) and rule == "reject":
            axis, row = (int(i) for i in np.argwhere(negative)[0])
            raise ValueError(f"{where} has {values[axis, row]:g} N on axis {axis}, row {row}; a {quantity} is a "
                             "tensile magnitude. Fix the offset, polarity or conversion, or declare "
                             'negative_values: "unavailable" to drop such samples')
        values = np.where(negative, np.nan, values)
        present = np.isfinite(values)
        times = _rows(entry.get("sample_time_ms"), shape, where, "sample_time_ms")
        if np.any(present & ~np.isfinite(times)):
            raise ValueError(f"{where} has a value without sample_time_ms")
        tolerance = entry.get("alignment_tolerance_ms")
        if isinstance(tolerance, bool) or not isinstance(tolerance, (int, float)) or not tolerance >= 0.0 \
                or not np.isfinite(tolerance):
            raise ValueError(f"{where} needs a finite non-negative alignment_tolerance_ms")
        timing, max_lag = "unaligned", None
        if isinstance(trace_clock, str) and clock == trace_clock and present.any():
            lag = times - reads[None, :]
            if np.any(present & ~np.isfinite(lag)):
                raise ValueError(f"{where} shares the trace clock {clock!r} but a row has no encoder read time")
            late = present & (np.abs(lag) > tolerance)
            if np.any(late):
                axis, row = (int(i) for i in np.argwhere(late)[0])
                raise ValueError(f"{where} sampled axis {axis}, row {row} at {times[axis, row]:g} ms, "
                                 f"{lag[axis, row]:+g} ms from its encoder read; alignment_tolerance_ms is "
                                 f"{float(tolerance):g}")
            timing, max_lag = "aligned", float(np.max(np.abs(lag[present])))
        elif isinstance(trace_clock, str) and clock == trace_clock:
            timing = "aligned"
        locations = entry.get("locations")
        if not isinstance(locations, list) or len(locations) != shape[0]:
            raise ValueError(f"{where} needs one locations entry per axis")
        for axis, location in enumerate(locations):
            if present[axis].any() and not (isinstance(location, dict) and location):
                raise ValueError(f"{where} has values on axis {axis} without a location")
        if source == "simulator":
            if not isinstance(entry.get("generation"), int):
                raise ValueError(f"{where} needs the simulator scene generation")
            steps = _rows(entry.get("sample_ids"), shape, where, "sample_ids")
            if np.any(present & ~np.isfinite(steps)):
                raise ValueError(f"{where} has a simulator value without its physics step in sample_ids")
        if entry.get("strand_values_n") is not None:
            _check_strand_values(entry["strand_values_n"], values, locations, shape, where)
        if source == "sensor":
            _text(entry, "calibration", where)
        inference = entry.get("inference")
        if inference is None and (quantity == "nominal_direction_force" or source == "firmware"):
            raise ValueError(f"{where} is inferred from drive quantities and needs inference "
                             "(raw_quantity, raw_unit, conversion, assumptions)")
        assumptions: Tuple[str, ...] = ()
        if inference is not None:
            if not isinstance(inference, dict):
                raise ValueError(f"{where} has malformed inference")
            for key in ("raw_quantity", "raw_unit", "conversion"):
                _text(inference, key, f"{where} inference")
            raw_assumptions = inference.get("assumptions")
            if (not isinstance(raw_assumptions, list) or not raw_assumptions
                    or not all(isinstance(item, str) and item.strip() for item in raw_assumptions)):
                raise ValueError(f"{where} inference needs its assumptions")
            assumptions = tuple(raw_assumptions)
            if inference.get("raw_values") is not None:
                _rows(inference["raw_values"], shape, f"{where} inference", "raw_values")
        readings.append(ForceReading(quantity, source, instrument, clock, values, times, assumptions, timing,
                                     float(tolerance), max_lag, rule, int(np.sum(negative))))
    for quantity in QUANTITY_SOURCES:
        stacked = [reading.values_n for reading in readings if reading.quantity == quantity]
        if len(stacked) > 1 and np.any(np.sum([np.isfinite(values) for values in stacked], axis=0) > 1):
            raise ValueError(f"spool_trace session {session!r} has overlapping {quantity} readings")
    return readings


def _prefix(short_rows: Sequence, long_rows: Sequence, rows: int, long_count: int, axes: int, where: str) -> None:
    for name, matrix, count in (("earlier", short_rows, rows), ("later", long_rows, long_count)):
        if (not isinstance(matrix, list) or len(matrix) != axes
                or any(not isinstance(axis, list) or len(axis) != count for axis in matrix)):
            raise ValueError(f"{where} has malformed dimensions in the {name} snapshot")
    if any(whole[:rows] != part for whole, part in zip(long_rows, short_rows)):
        raise ValueError(f"{where} diverges between snapshots")


def check_snapshot_extends(short: dict, long: dict) -> None:
    """Raise ValueError unless `long` extends `short`, two snapshots of one collector session.

    Every per-row column and every force reading present in either snapshot must be present in
    both, with matching dimensions and metadata, and agree over the rows of the shorter one.
    """
    session = short.get("session_id")
    rows, long_count = len(short["read"]), len(long["read"])
    if short.get("clock") != long.get("clock"):
        raise ValueError(f"spool_trace session {session!r} has diverging snapshots: clock differs")
    if long["read"][:rows] != short["read"] or long.get("time_ms", [])[:rows] != short.get("time_ms", []):
        raise ValueError(f"spool_trace session {session!r} has diverging snapshots")
    axes = len(long.get("angles_deg") or [])
    for key in ROW_COLUMNS:
        if (key in short) != (key in long):
            raise ValueError(f"spool_trace session {session!r} has diverging snapshots: {key} is in only one")
        if key in long:
            _prefix(short[key], long[key], rows, long_count, axes,
                    f"spool_trace session {session!r} has diverging snapshots: {key}")
    short_readings, long_readings = short.get("force_readings") or [], long.get("force_readings") or []
    if len(short_readings) != len(long_readings):
        raise ValueError(f"spool_trace session {session!r} has diverging snapshots: force_readings appear or disappear")
    for index, (before, after) in enumerate(zip(short_readings, long_readings)):
        where = f"spool_trace session {session!r} has diverging snapshots: force_readings[{index}]"
        raw_before, raw_after = (dict(entry.get("inference") or {}) for entry in (before, after))
        raw_values = (raw_before.pop("raw_values", None), raw_after.pop("raw_values", None))
        meta = [{key: value for key, value in entry.items() if key not in (*READING_ROW_KEYS, "inference")}
                for entry in (before, after)]
        if meta[0] != meta[1] or raw_before != raw_after:
            raise ValueError(f"{where} metadata differs")
        for key in READING_ROW_KEYS:
            if (key in before) != (key in after):
                raise ValueError(f"{where} {key} is in only one")
            if key in after:
                _prefix(before[key], after[key], rows, long_count, axes, f"{where} {key}")
        if (raw_values[0] is None) != (raw_values[1] is None):
            raise ValueError(f"{where} raw_values is in only one")
        if raw_values[1] is not None:
            _prefix(raw_values[0], raw_values[1], rows, long_count, axes, f"{where} raw_values")


def reading_matrix(readings: Sequence[ForceReading], quantity: str, shape) -> Tuple[np.ndarray, np.ndarray]:
    """Values of one quantity and their per-cell labels, NaN and "" where absent."""
    values = np.full(shape, np.nan)
    labels = np.full(shape, "", dtype="<U48")
    for reading in readings:
        if reading.quantity == quantity:
            present = np.isfinite(reading.values_n)
            values = np.where(present, reading.values_n, values)
            labels = np.where(present, reading.label, labels)
    return values, labels
