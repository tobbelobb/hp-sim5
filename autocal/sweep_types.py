from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Tuple

import numpy as np

__all__ = [
    "MachineType",
    "MachineConfig",
    "DataPoint",
    "SweepMetadata",
    "Sweep",
]


class MachineType(Enum):
    SLIDEPRINTER = "slideprinter"  # 3 anchors, 2D
    HANGPRINTER_3 = "hangprinter_3"  # v3: 4 anchors, 3D
    HANGPRINTER_4 = "hangprinter_4"  # 4 anchors, 3D
    HANGPRINTER_5 = "hangprinter_5"  # 5 anchors, 3D
    HANGPRINTER_5_PULLEY_REDUCED = "hangprinter_5_pulley_reduced"  # 5 anchors, 3D
    CUBECORNERS = "cubecorners"  # 8 anchors, 3D
    SKYCAM = "skycam"  # 4 anchors, 3D (underactuated)


@dataclass
class MachineConfig:
    """Machine geometry configuration."""

    machine_type: MachineType
    num_anchors: int
    dimensions: int  # 2 for Slideprinter, 3 for others
    carrying_anchors: List[int] = field(default_factory=list)
    must_be_fixed_anchors: List[int] = field(default_factory=list)
    fixed_anchor_delta_bounds: Dict[int, Tuple[Optional[float], Optional[float]]] = field(default_factory=dict)

    @property
    def constraints_for_1dof(self) -> int:
        """Number of fixed cables needed for 1-DOF motion."""
        return self.dimensions - 1

    def sweep_pair_allowed(self, fixed, drive, sensor):
        # On an even low-anchor ring, an anchor opposite a held low line is
        # compliant. Use the transverse pair for a measurable arc in both directions.
        low_count = self.num_anchors - len(self.carrying_anchors)
        if self.carrying_anchors != [self.num_anchors - 1] or low_count < 4 or low_count % 2:
            return True
        opposite_fixed = {(axis + low_count // 2) % low_count for axis in fixed if axis < low_count}
        return drive not in opposite_fixed and sensor not in opposite_fixed

    @classmethod
    def from_type(cls, machine_type: MachineType) -> "MachineConfig":
        configs = {
            MachineType.SLIDEPRINTER: (3, 2, [], [], {}),
            # Anchor 3 is the load-bearing line on hangprinter_4:
            # keep it in the fixed set, never command a positive fixed delta on
            # it. Lower anchors may wind in as well as out during exploration.
            MachineType.HANGPRINTER_4: (
                4,
                3,
                [3],
                [3],
                {
                    3: (None, 0.0),
                },
            ),
            MachineType.HANGPRINTER_5: (5, 3, [4], [4], {i: (None, 0.0) for i in range(5)}),
            MachineType.CUBECORNERS: (8, 3, [], [], {}),
            MachineType.SKYCAM: (4, 3, [], [], {}),
        }
        configs[MachineType.HANGPRINTER_5_PULLEY_REDUCED] = configs[MachineType.HANGPRINTER_5]
        configs[MachineType.HANGPRINTER_3] = configs[MachineType.HANGPRINTER_4]
        if machine_type not in configs:
            raise ValueError(f"Unsupported machine type: {machine_type}")
        num_anchors, dimensions, carrying, must_be_fixed, fixed_bounds = configs[machine_type]
        return cls(
            machine_type,
            num_anchors,
            dimensions,
            carrying,
            list(must_be_fixed),
            dict(fixed_bounds),
        )


@dataclass
class DataPoint:
    """Single measurement point in a sweep."""

    l_drive: float  # Drive cable length delta (mm)
    l_sensor: float  # Sensor cable length delta (mm)
    l_drive_mu: Optional[float] = None  # Mean drive length delta (mm)
    l_sensor_mu: Optional[float] = None  # Mean sensor length delta (mm)
    timestamp_ms: Optional[float] = None  # Relative timestamp
    raw_angles_deg: Optional[List[float]] = None  # Raw encoder angles
    mu: Optional[List[float]] = None  # Mean encoder angles (deg)
    sigma: Optional[List[float]] = None  # Robust encoder noise (deg, MAD-based)
    sample_count: Optional[int] = None  # Encoder samples used for mu/sigma
    sampling_hz: Optional[float] = None  # Effective sampling rate
    sample_duration_ms: Optional[float] = None  # Sampling duration
    noise_warnings: Optional[List[str]] = None  # Data quality flags


@dataclass
class SweepMetadata:
    """Metadata about how the sweep was collected."""

    feed_rate: float = 2000.0  # mm/min
    torque: float = 0.05  # Nm (for sensor motor)
    settle_ms: float = 100.0  # Settle time between points
    sample_rate_hz: Optional[float] = None  # For continuous sweeps


@dataclass
class Sweep:
    """A single sweep measurement sequence."""

    id: str
    fixed_anchors: List[int]
    fixed_lengths: List[float]
    drive_anchor: int
    sensor_anchor: int
    data_points: List[DataPoint]
    metadata: SweepMetadata = field(default_factory=SweepMetadata)

    def validate(self, config: MachineConfig) -> List[str]:
        """Validate sweep configuration against machine config."""
        errors: List[str] = []

        all_indices = self.fixed_anchors + [self.drive_anchor, self.sensor_anchor]
        if any(idx < 0 for idx in all_indices):
            errors.append("Anchor indices must be non-negative")
        if all_indices and max(all_indices) >= config.num_anchors:
            errors.append(f"Anchor index out of range for {config.machine_type.value}")

        if len(self.fixed_anchors) != config.constraints_for_1dof:
            errors.append(
                f"Expected {config.constraints_for_1dof} fixed anchors, got {len(self.fixed_anchors)}"
            )
        if len(set(self.fixed_anchors)) != len(self.fixed_anchors):
            errors.append("Duplicate anchor indices in fixed_anchors")
        if len(self.fixed_lengths) != len(self.fixed_anchors):
            errors.append("fixed_lengths must match length of fixed_anchors")

        if self.sensor_anchor in (config.carrying_anchors or []):
            errors.append("Carrying anchors cannot be assigned the Sensor role")

        if len(set(all_indices)) != len(all_indices):
            errors.append("Duplicate anchor indices in sweep configuration")

        if len(self.data_points) < 5:
            errors.append("Insufficient data points for ellipse fitting (min 5)")

        return errors
