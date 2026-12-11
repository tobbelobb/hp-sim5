"""Read synchronized simulator force snapshots without collapsing parallel routes."""

from dataclasses import dataclass
from sys import float_info

import numpy as np


@dataclass(frozen=True)
class LegForce:
    segment: int
    tension_n: float
    distal: bool


@dataclass(frozen=True)
class RouteForces:
    path: int
    legs: tuple[LegForce, ...]  # ordered from the selected drum

    @property
    def contact_drops_n(self) -> tuple[float, ...]:
        """Signed local drops. An ideal guide between two legs contributes zero."""
        return tuple(a.tension_n - b.tension_n for a, b in zip(self.legs, self.legs[1:]))


def _identity(value):
    return type(value) is int and value >= 0


def _nonnegative(value):
    return type(value) in (float, int) and 0 <= value <= float_info.max


def _records(parent, field):
    records = parent.get(field)
    if not isinstance(records, list) or not all(isinstance(record, dict) for record in records):
        raise ValueError(f"Invalid {field} in the force snapshot")
    return records


def simulator_contact_routes(snapshot: dict, axes: str) -> dict[str, tuple[RouteForces, ...]]:
    """Read the v1 sample attached to an encoder reply.

    Path and segment IDs are local to the sample's scene generation. The
    snapshot lists legs in authored order, which can run toward the drum.
    Fail on ambiguous routes rather than substitute the motor command.
    Callers comparing snapshots must also check their clock and generation.
    """
    if not (isinstance(snapshot, dict) and _identity(snapshot.get("version")) and snapshot["version"] == 1
            and snapshot.get("source") == "simulator"
            and isinstance(snapshot.get("clock"), str) and snapshot["clock"]
            and _identity(snapshot.get("generation")) and _identity(snapshot.get("step"))
            and _nonnegative(snapshot.get("time_ms"))):
        raise ValueError("Contact forces require a timed v1 simulator encoder snapshot")

    channels = [channel.get("axis") for channel in _records(snapshot, "encoder_channels")]
    motors = _records(snapshot, "motors")
    result = {}
    seen_motors = set()
    seen_paths = set()
    seen_segments = set()
    for axis in axes:
        mapped = [motor for motor in motors if motor.get("axis") == axis]
        if len(mapped) != 1 or channels.count(axis) != 1:
            raise ValueError(f"{axis}: expected one motor and one encoder channel")
        motor = mapped[0]
        motor_id = motor.get("entity")
        if not _identity(motor_id) or motor_id in seen_motors:
            raise ValueError(f"{axis}: invalid or reused motor identity")
        seen_motors.add(motor_id)
        paths = {}
        for strand in _records(motor, "strands"):
            path, segment, force = strand.get("path"), strand.get("segment"), strand.get("tension_n")
            if (not _identity(path) or not _identity(segment) or not _nonnegative(force)
                    or type(strand.get("proximal")) is not bool or type(strand.get("distal")) is not bool
                    or segment in seen_segments):
                raise ValueError(f"{axis}: invalid or repeated leg in the force snapshot")
            seen_segments.add(segment)
            paths.setdefault(path, []).append((strand["proximal"], LegForce(segment, force, strand["distal"])))
        if not paths or seen_paths.intersection(paths):
            raise ValueError(f"{axis}: missing or shared drum route")
        seen_paths.update(paths)
        routes = []
        for path, strands in sorted(paths.items()):
            proximal = [i for i, (at_drum, _) in enumerate(strands) if at_drum]
            if proximal == [len(strands) - 1]:
                strands.reverse()
            elif proximal != [0]:
                raise ValueError(f"{axis} path {path}: expected one proximal leg at a route endpoint")
            legs = tuple(leg for _, leg in strands)
            routes.append(RouteForces(path, legs))
        result[axis] = tuple(routes)
    return result


def aligned_span_forces(routes: tuple[RouteForces, ...], reeving: float, lines: float) -> tuple[float, float]:
    """Reduce individual loads to the existing aligned Flex approximation.

    Return the proximal load scaled into axis units and the sum of distal
    magnitudes. The latter is a span strain input. A world-space resultant
    requires the tangents and an independent projection direction.
    """
    if reeving <= 0 or lines <= 0 or len(routes) != lines or any(
        sum(leg.distal for leg in route.legs) != reeving for route in routes
    ):
        raise ValueError("Observed carrying-leg or path count disagrees with configured reeving")
    proximal = reeving * sum(route.legs[0].tension_n for route in routes)
    distal = sum(leg.tension_n for route in routes for leg in route.legs if leg.distal)
    if not (_nonnegative(proximal) and _nonnegative(distal)):
        raise ValueError("Observed span loads overflow the aligned Flex coordinates")
    return proximal, distal


def simulator_corrected_lengths(dataset: dict, stretch: dict, absolute, measured, *, home_mm=None):
    """Instrument the aligned HP5r point residuals with the last encoder read's loads.

    A complete simulator snapshot supplies local span and guy loads directly.
    This diagnostic keeps the existing material payout, including its inputs and
    clock. In particular neither a recorded contact drop nor a distal load
    becomes a winding force. The encoder statistic can cover a longer window
    than its last force sample.
    """
    if stretch is None or dataset.get("machine_type") != "hangprinter_5_pulley_reduced":
        raise ValueError("Simulator span correction requires the HP5r Flex model")
    model = stretch["model"]
    loads = []
    for sweep in dataset["sweeps"]:
        for point in sweep["data_points"]:
            routes = simulator_contact_routes(point.get("force_observation"), "ABCDI")
            loads.append([
                aligned_span_forces(routes[axis], model.mechanical_advantage[i], model.lines_per_axis[i])
                for i, axis in enumerate("ABCDI")
            ])
    if len(loads) != len(stretch["forces"]) or not loads:
        raise ValueError("Simulator span correction requires one snapshot per point")
    proximal, distal = np.moveaxis(np.asarray(loads, dtype=float), -1, 0)
    spool = stretch.get("spool_correction_mm")
    material = absolute if spool is None else absolute + np.where(measured, spool, 0.0)
    return model.corrected_distance_matrix(material, distal, home_distance_mm=home_mm,
                                           guy_excess_n=proximal - distal)
