from __future__ import annotations

from typing import Dict, List

from autocal.active_learning import generate_candidate_sweeps
from autocal.sweep_types import MachineConfig


def generate_sweep_configs(
    config: MachineConfig, forbidden_sensor_anchors: List[int] | None = None
) -> List[Dict[str, List[int] | int]]:
    """Generate all valid sweep configurations for a machine type."""
    sensor_block = (
        list(forbidden_sensor_anchors) if forbidden_sensor_anchors is not None else list(config.carrying_anchors or [])
    )
    candidates = generate_candidate_sweeps(
        num_anchors=config.num_anchors,
        dimensions=config.dimensions,
        fixed_delta_values_mm=(0.0,),
        forbidden_sensors=sensor_block,
        must_be_fixed_anchors=config.must_be_fixed_anchors,
    )
    return [
        {"fixed_anchors": list(cfg.fixed_anchors), "drive_anchor": int(cfg.drive_anchor), "sensor_anchor": int(cfg.sensor_anchor)}
        for cfg in candidates
        if config.sweep_pair_allowed(cfg.fixed_anchors, cfg.drive_anchor, cfg.sensor_anchor)
    ]


def select_representative_configs(
    all_configs: List[Dict[str, List[int] | int]],
    config: MachineConfig,
    max_sweeps: int = 12,
) -> List[Dict[str, List[int] | int]]:
    """
    Select a representative subset of sweep configurations.

    Strategy:
    - Ensure each anchor appears as drive at least once
    - Ensure each non-carrying anchor appears as sensor at least once
    - Distribute fixed anchor combinations evenly
    """
    if len(all_configs) <= max_sweeps:
        return list(all_configs)

    selected: List[Dict[str, List[int] | int]] = []
    used_as_drive = set()
    used_as_sensor = set()
    used_fixed = set()
    sensor_block = set(config.carrying_anchors or [])

    # Cover distinct constraint circles before spending the bootstrap budget on
    # different pairs on the same circle (five-anchor machines have both).
    ordered = []
    seen_fixed = set()
    for cfg in all_configs:
        key = tuple(cfg['fixed_anchors'])
        if key not in seen_fixed:
            ordered.append(cfg)
            seen_fixed.add(key)
    ordered += [cfg for cfg in all_configs if cfg not in ordered]
    for cfg in ordered:
        drive = cfg["drive_anchor"]
        sensor = cfg["sensor_anchor"]
        fixed_combo = tuple(cfg["fixed_anchors"])

        if sensor in sensor_block:
            continue

        if (
            drive not in used_as_drive
            or sensor not in used_as_sensor
            or fixed_combo not in used_fixed
        ):
            selected.append(cfg)
            used_as_drive.add(drive)
            used_as_sensor.add(sensor)
            used_fixed.add(fixed_combo)
            if len(selected) >= max_sweeps:
                return selected

    if len(selected) < max_sweeps:
        remaining = [c for c in all_configs if c not in selected]
        for cfg in remaining:
            if len(selected) >= max_sweeps:
                break
            fixed_combo = tuple(cfg["fixed_anchors"])
            if fixed_combo in used_fixed:
                continue
            selected.append(cfg)
            used_fixed.add(fixed_combo)

    if len(selected) < max_sweeps:
        for cfg in all_configs:
            if len(selected) >= max_sweeps:
                break
            if cfg in selected:
                continue
            selected.append(cfg)

    return selected
