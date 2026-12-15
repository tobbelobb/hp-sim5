from __future__ import annotations

"""Shared helpers for normalizing sweep dataset point roles."""

from typing import Dict, List, Optional

import numpy as np
from autocal.sweep_types import MachineConfig, MachineType


def normalize_dataset_point_roles(dataset: Dict[str, object]) -> int:
    """
    Ensure every point in a sweep uses the sweep-level drive/sensor roles.

    Important semantics:
    - `drive_anchor`/`sensor_anchor` (sweep-level) define the canonical orientation consumed by
      the ellipse solver.
    - `source_drive_anchor`/`source_sensor_anchor` (point-level) describe the physical sub-sweep
      direction used during collection and may legitimately be the reverse of the canonical pair.
    - During collection we may already remap `l_drive`/`l_sensor` into canonical orientation while
      keeping `source_*` as physical metadata. In this valid case, reversed `source_*` is expected
      and must NOT be swapped again.

    For points with reversed `source_*`, use `drive_setpoint_mm` as the disambiguator:
    - if it is closer to `l_drive`, the point is still in physical orientation and should be
      swapped to canonical;
    - if it is closer to `l_sensor`, the point is already canonical and must be left untouched.
    """
    sweeps = dataset.get("sweeps")
    if not isinstance(sweeps, list):
        return 0

    swapped_points = 0
    for sweep in sweeps:
        if not isinstance(sweep, dict):
            continue
        try:
            drive_idx = int(sweep.get("drive_anchor"))
            sensor_idx = int(sweep.get("sensor_anchor"))
        except (TypeError, ValueError):
            continue
        points = sweep.get("data_points")
        if not isinstance(points, list):
            continue

        for point in points:
            if not isinstance(point, dict):
                continue

            src_drive = point.get("source_drive_anchor")
            src_sensor = point.get("source_sensor_anchor")
            try:
                src_drive_idx = int(src_drive)
                src_sensor_idx = int(src_sensor)
            except (TypeError, ValueError):
                continue

            if src_drive_idx == drive_idx and src_sensor_idx == sensor_idx:
                continue
            if src_drive_idx != sensor_idx or src_sensor_idx != drive_idx:
                continue

            try:
                l_drive = float(point.get("l_drive"))
                l_sensor = float(point.get("l_sensor"))
            except (TypeError, ValueError):
                continue
            if not np.isfinite(l_drive) or not np.isfinite(l_sensor):
                continue

            raw_setpoint = point.get("drive_setpoint_mm")
            try:
                drive_setpoint = float(raw_setpoint)
            except (TypeError, ValueError):
                drive_setpoint = float("nan")
            should_swap = False
            if np.isfinite(drive_setpoint):
                err_drive = abs(l_drive - drive_setpoint)
                err_sensor = abs(l_sensor - drive_setpoint)
                # `drive_setpoint_mm` always refers to the physical source drive axis.
                # Therefore:
                # - err_drive < err_sensor => point still in physical orientation (swap now)
                # - err_sensor <= err_drive => point already canonical (do not swap)
                should_swap = bool(err_drive + 1e-6 < err_sensor)
            if not should_swap:
                continue

            point["l_drive"], point["l_sensor"] = point.get("l_sensor"), point.get("l_drive")
            if "l_drive_mu" in point or "l_sensor_mu" in point:
                point["l_drive_mu"], point["l_sensor_mu"] = (
                    point.get("l_sensor_mu"),
                    point.get("l_drive_mu"),
                )
            if "assumed_tension_drive_n" in point or "assumed_tension_sensor_n" in point:
                point["assumed_tension_drive_n"], point["assumed_tension_sensor_n"] = (
                    point.get("assumed_tension_sensor_n"),
                    point.get("assumed_tension_drive_n"),
                )
            swapped_points += 1

    return int(swapped_points)


def _validate_sweep_roles(dataset: dict) -> None:
    """Fast validation for carrying anchors and role duplication."""
    machine_type = str(dataset.get("machine_type", "hangprinter_4"))
    try:
        mt = MachineType(machine_type)
    except ValueError as exc:
        raise ValueError(f"Unsupported machine_type {machine_type!r}") from exc

    config = MachineConfig.from_type(mt)
    sweeps = dataset.get("sweeps", [])
    if not isinstance(sweeps, list) or not sweeps:
        raise ValueError("Dataset contains no sweeps")

    errors = []
    for sweep in sweeps:
        fixed = list(sweep.get("fixed_anchors", []))
        drive = sweep.get("drive_anchor")
        sensor = sweep.get("sensor_anchor")
        if sensor in (config.carrying_anchors or []):
            errors.append(f"{sweep.get('id','<unnamed>')}: carrying anchors cannot be Sensor")
        all_indices = fixed + [drive, sensor]
        if len(set(all_indices)) != len(all_indices):
            errors.append(f"{sweep.get('id','<unnamed>')}: duplicate anchor indices in roles")
        if len(fixed) != config.constraints_for_1dof:
            errors.append(
                f"{sweep.get('id','<unnamed>')}: expected {config.constraints_for_1dof} fixed anchors"
            )
    if errors:
        raise ValueError("Invalid sweep dataset:\n" + "\n".join(errors))


def mesh_metadata(sweep: dict) -> Optional[dict]:
    """The sphere-mesh description of a one-point mesh record, or None for a sweep."""
    mesh = (sweep.get("metadata") or {}).get("mesh")
    return mesh if isinstance(mesh, dict) else None


def measurement_groups(dataset: dict) -> List[List[int]]:
    """Indices of the dataset's sweeps, grouped into collection units.

    A sweep is one unit. A sphere mesh is stored as one record per point, all
    sharing `metadata.mesh.id`; together they are one unit, like a sweep.
    """
    groups: List[List[int]] = []
    by_mesh: Dict[str, List[int]] = {}
    for index, sweep in enumerate(dataset.get("sweeps", [])):
        mesh = mesh_metadata(sweep)
        if mesh is None:
            groups.append([index])
        elif str(mesh["id"]) in by_mesh:
            by_mesh[str(mesh["id"])].append(index)
        else:
            by_mesh[str(mesh["id"])] = [index]
            groups.append(by_mesh[str(mesh["id"])])
    return groups


def has_compliance_probes(dataset: dict) -> bool:
    """Whether any sweep in `dataset` recorded fixed-pose compliance probes."""
    for sweep in dataset.get("sweeps", []):
        probes = (sweep.get("metadata") or {}).get("compliance_probes")
        if isinstance(probes, list) and any(
            isinstance(probe, dict) and len(probe.get("levels") or []) >= 2
            for probe in probes
        ):
            return True
    return False


def is_projected_dataset(dataset: dict) -> bool:
    """Whether a historical dataset used retired zero-tension angle projection."""
    if not isinstance(dataset, dict):
        return False
    noise = (dataset.get("config") or {}).get("noise_model")
    if isinstance(noise, dict) and noise.get("project_zero_tension") is True:
        return True
    return any(
        isinstance(p, dict) and "raw_angles_zero_tension_deg" in p
        for s in dataset.get("sweeps", []) if isinstance(s, dict)
        for p in s.get("data_points", [])
    )


def is_equal_strain(dataset: dict) -> bool:
    """Whether every tensioned sweep commanded a sensor force profile."""
    sweeps = dataset.get("sweeps", [])
    return (not is_projected_dataset(dataset) and bool(sweeps)
            and all((sweep.get("metadata") or {}).get("sensor_force_profile") for sweep in sweeps))
