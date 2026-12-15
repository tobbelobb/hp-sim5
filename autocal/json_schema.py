from __future__ import annotations

import json
import math
import tempfile
from pathlib import Path
from typing import Any, Iterable, Optional

from autocal.sweep_types import MachineConfig, MachineType

SchemaName = str

SCHEMA_FILES = {
    "sweep_dataset": "sweep_dataset.schema.json",
    "calibration_result": "calibration_result.schema.json",
    "full_auto_log_entry": "full_auto_log_entry.schema.json",
    "synthetic_dataset_entry": "synthetic_dataset_entry.schema.json",
}


def schema_path(schema: SchemaName) -> Path:
    if schema not in SCHEMA_FILES:
        raise ValueError(f"Unknown schema: {schema}")
    return Path(__file__).resolve().parent / "schemas" / SCHEMA_FILES[schema]


def load_json_file(path: Path, *, schema: Optional[SchemaName] = None) -> Any:
    with Path(path).open("r", encoding="utf-8") as fh:
        payload = json.load(fh)
    validate_payload(payload, schema=schema, source=str(path))
    return payload


def write_json_file(path: Path, payload: Any, *, schema: Optional[SchemaName] = None, indent: int = 2) -> None:
    validate_payload(payload, schema=schema, source=str(path))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent,
                                         prefix=f".{path.name}.", suffix=".tmp", delete=False) as fh:
            temporary = Path(fh.name)
            json.dump(payload, fh, indent=indent)
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def append_jsonl_line(path: Path, payload: Any, *, schema: Optional[SchemaName] = None) -> None:
    validate_payload(payload, schema=schema, source=str(path))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(payload, separators=(",", ":")) + "\n")


def parse_jsonl_line(line: str, *, schema: Optional[SchemaName] = None, source: str = "<jsonl>") -> Any:
    payload = json.loads(line)
    validate_payload(payload, schema=schema, source=source)
    return payload


def validate_payload(payload: Any, *, schema: Optional[SchemaName], source: str = "<payload>") -> None:
    if schema is None:
        return
    validators = {
        "sweep_dataset": _validate_sweep_dataset,
        "calibration_result": _validate_calibration_result,
        "full_auto_log_entry": _validate_full_auto_log_entry,
        "synthetic_dataset_entry": _validate_synthetic_dataset_entry,
    }
    if schema not in validators:
        raise ValueError(f"Unknown schema: {schema}")
    validators[schema](payload, source=source)


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _require(cond: bool, source: str, message: str) -> None:
    if not cond:
        raise ValueError(f"{source}: {message}")


def _require_fields(obj: Any, schema_label: str, required: dict[str, tuple[type, str]], source: str) -> None:
    _require(isinstance(obj, dict), source, f"{schema_label} must be an object")
    for key, (expected_type, type_name) in required.items():
        _require(key in obj, source, f"missing required key '{key}'")
        _require(isinstance(obj[key], expected_type), source, f"{key} must be {type_name}")


def _validate_sweep_dataset(payload: Any, *, source: str) -> None:
    _require_fields(payload, "sweep_dataset", {
        "version": (str, "a string"), "machine_type": (str, "a string"), "sweeps": (list, "a list"),
    }, source)
    try:
        machine_type = MachineType(str(payload["machine_type"]))
    except ValueError as exc:
        raise ValueError(f"{source}: unsupported machine_type '{payload['machine_type']}'") from exc
    config = MachineConfig.from_type(machine_type)
    for field, expected in (("num_anchors", config.num_anchors), ("dimensions", config.dimensions)):
        if field in payload:
            _require(isinstance(payload[field], int) and payload[field] == expected, source,
                     f"{field} must be {expected} for {machine_type.value}")

    for idx, sweep in enumerate(payload["sweeps"]):
        label = f"{source}: sweeps[{idx}]"
        _require_fields(sweep, "sweep", {
            "id": (str, "a string"), "fixed_anchors": (list, "a list"), "fixed_lengths": (list, "a list"),
            "drive_anchor": (int, "an integer"), "sensor_anchor": (int, "an integer"), "data_points": (list, "a list"),
        }, label)
        _require(len(sweep["fixed_anchors"]) == len(sweep["fixed_lengths"]), label, "fixed lengths count mismatch")
        for anchor_idx in sweep["fixed_anchors"]:
            _require(isinstance(anchor_idx, int) and anchor_idx >= 0, label, "fixed_anchors must be non-negative integers")
            _require(anchor_idx < config.num_anchors, label, "fixed_anchors out of range")
        for length in sweep["fixed_lengths"]:
            _require(_is_number(length), label, "fixed_lengths must be finite numbers")
        drive_anchor, sensor_anchor = sweep["drive_anchor"], sweep["sensor_anchor"]
        _require(0 <= drive_anchor < config.num_anchors, label, "drive_anchor out of range")
        _require(0 <= sensor_anchor < config.num_anchors, label, "sensor_anchor out of range")
        all_roles = [*sweep["fixed_anchors"], drive_anchor, sensor_anchor]
        _require(len(set(all_roles)) == len(all_roles), label, "duplicate anchor roles in sweep")
        if config.carrying_anchors:
            _require(sensor_anchor not in config.carrying_anchors, label, "carrying anchors cannot be sensor")
        for jdx, point in enumerate(sweep["data_points"]):
            plabel = f"{label}: data_points[{jdx}]"
            _require(isinstance(point, dict), plabel, "must be an object")
            _require("l_drive" in point and "l_sensor" in point, plabel, "missing l_drive/l_sensor")
            _require(_is_number(point["l_drive"]), plabel, "l_drive must be a finite number")
            _require(_is_number(point["l_sensor"]), plabel, "l_sensor must be a finite number")


def _validate_calibration_result(payload: Any, *, source: str) -> None:
    _require_fields(payload, "calibration_result", {
        "machine_type": (str, "a string"), "anchors": (list, "a list"),
        "cost": (object, "numeric"), "success": (bool, "a boolean"), "gcode": (str, "a string"),
    }, source)
    _require(isinstance(payload["cost"], (int, float)) and not isinstance(payload["cost"], bool), source, "cost must be numeric")
    for idx, anchor in enumerate(payload["anchors"]):
        label = f"{source}: anchors[{idx}]"
        _require(isinstance(anchor, list), label, "anchor must be a list")
        _require(len(anchor) in (2, 3), label, "anchor must have 2 or 3 components")
        for value in anchor:
            _require(_is_number(value), label, "anchor values must be finite numbers")


def _validate_full_auto_log_entry(payload: Any, *, source: str) -> None:
    _require_fields(payload, "full_auto_log_entry", {"timestamp": (str, "a string"), "dataset": (str, "a string")}, source)
    if "event" in payload:
        _require(isinstance(payload["event"], str), source, "event must be a string")
    if "iteration" in payload:
        _require(isinstance(payload["iteration"], int) and payload["iteration"] >= 0, source, "iteration must be a non-negative integer")
    if "runs" in payload:
        _require(isinstance(payload["runs"], list), source, "runs must be a list")


def _validate_synthetic_dataset_entry(payload: Any, *, source: str) -> None:
    _require_fields(payload, "synthetic_dataset_entry", {
        "dataset": (str, "a string"), "geometry": (str, "a string"),
        "anchors": (list, "a list"), "real_xyz": (list, "a list"), "motor_samples": (list, "a list"),
    }, source)
    if "anchor_set" in payload:
        _require(isinstance(payload["anchor_set"], int) and payload["anchor_set"] >= 0, source, "anchor_set must be a non-negative integer")
    for key in ("anchors", "real_xyz"):
        for idx, point in enumerate(payload[key]):
            label = f"{source}: {key}[{idx}]"
            _require(isinstance(point, list) and len(point) == 3, label, "point must be [x, y, z]")
            for value in point:
                _require(_is_number(value), label, "point coordinates must be finite numbers")
    for idx, sample in enumerate(payload["motor_samples"]):
        label = f"{source}: motor_samples[{idx}]"
        _require(isinstance(sample, list), label, "sample must be a list")
        for value in sample:
            _require(_is_number(value), label, "sample values must be finite numbers")
