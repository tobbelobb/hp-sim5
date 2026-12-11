from __future__ import annotations

from datetime import datetime
from pathlib import Path
from typing import List, Union

from autocal.json_schema import load_json_file, validate_payload, write_json_file
from autocal.sweep_types import (
    DataPoint,
    MachineConfig,
    MachineType,
    Sweep,
    SweepDataset,
    SweepMetadata,
)


def validate_dataset(dataset: SweepDataset) -> List[str]:
    """Collect validation errors across all sweeps."""
    errors: List[str] = []
    for sweep in dataset.sweeps:
        for err in sweep.validate(dataset.machine_config):
            errors.append(f"{sweep.id}: {err}")
    return errors


def save_sweep_dataset(dataset: SweepDataset, path: Union[str, Path]) -> None:
    """Save dataset to JSON file."""
    validation_errors = validate_dataset(dataset)
    if validation_errors:
        raise ValueError(f"Invalid sweep dataset: {validation_errors}")

    data = {
        "version": dataset.version,
        "machine_type": dataset.machine_config.machine_type.value,
        "num_anchors": dataset.machine_config.num_anchors,
        "dimensions": dataset.machine_config.dimensions,
        "timestamp": dataset.timestamp,
        "sweeps": [
            {
                "id": s.id,
                "fixed_anchors": s.fixed_anchors,
                "fixed_lengths": s.fixed_lengths,
                "drive_anchor": s.drive_anchor,
                "sensor_anchor": s.sensor_anchor,
                "data_points": [
                    {
                        **{
                            "l_drive": p.l_drive,
                            "l_sensor": p.l_sensor,
                            "timestamp_ms": p.timestamp_ms,
                            "raw_angles_deg": p.raw_angles_deg,
                        },
                        **({"mu": p.mu} if p.mu is not None else {}),
                        **({"sigma": p.sigma} if p.sigma is not None else {}),
                        **({"sample_count": p.sample_count} if p.sample_count is not None else {}),
                        **({"sampling_hz": p.sampling_hz} if p.sampling_hz is not None else {}),
                        **({"sample_duration_ms": p.sample_duration_ms} if p.sample_duration_ms is not None else {}),
                        **({"noise_warnings": p.noise_warnings} if p.noise_warnings is not None else {}),
                    }
                    for p in s.data_points
                ],
                "metadata": {
                    "feed_rate": s.metadata.feed_rate,
                    "torque": s.metadata.torque,
                    "settle_ms": s.metadata.settle_ms,
                    "sample_rate_hz": s.metadata.sample_rate_hz,
                },
            }
            for s in dataset.sweeps
        ],
    }

    validate_payload(data, schema="sweep_dataset")
    write_json_file(Path(path), data, schema="sweep_dataset")


def load_sweep_dataset(path: Union[str, Path]) -> SweepDataset:
    """Load dataset from JSON file."""
    data = load_json_file(Path(path), schema="sweep_dataset")

    machine_type = MachineType(data["machine_type"])
    config = MachineConfig.from_type(machine_type)
    if data.get("num_anchors") not in (None, config.num_anchors):
        raise ValueError("num_anchors in file does not match machine_type")
    if data.get("dimensions") not in (None, config.dimensions):
        raise ValueError("dimensions in file does not match machine_type")

    sweeps = []
    for s in data["sweeps"]:
        data_points = [
            DataPoint(
                l_drive=p["l_drive"],
                l_sensor=p["l_sensor"],
                timestamp_ms=p.get("timestamp_ms"),
                raw_angles_deg=p.get("raw_angles_deg"),
                mu=p.get("mu"),
                sigma=p.get("sigma"),
                sample_count=p.get("sample_count"),
                sampling_hz=p.get("sampling_hz"),
                sample_duration_ms=p.get("sample_duration_ms"),
                noise_warnings=p.get("noise_warnings"),
            )
            for p in s["data_points"]
        ]
        recorded_metadata = s.get("metadata") or {}
        metadata = SweepMetadata(**{
            key: recorded_metadata[key] for key in ("feed_rate", "torque", "settle_ms", "sample_rate_hz")
            if key in recorded_metadata
        })
        sweeps.append(
            Sweep(
                id=s["id"],
                fixed_anchors=s["fixed_anchors"],
                fixed_lengths=s["fixed_lengths"],
                drive_anchor=s["drive_anchor"],
                sensor_anchor=s["sensor_anchor"],
                data_points=data_points,
                metadata=metadata,
            )
        )

    timestamp = data.get("timestamp", datetime.now().isoformat())
    dataset = SweepDataset(
        version=data["version"],
        machine_config=config,
        timestamp=timestamp,
        sweeps=sweeps,
    )

    validation_errors = validate_dataset(dataset)
    if validation_errors:
        raise ValueError(f"Invalid sweep dataset: {validation_errors}")

    return dataset
