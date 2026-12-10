"""Translate recorded sweeps and the current physical parameter estimates into point observations."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence

import numpy as np

from autocal.dataset_roles import has_compliance_probes, is_equal_strain, mesh_metadata
from autocal.flex import FlexModel, _axis_value
from autocal.range_model import StretchInputs
from autocal.spool_replay import dataset_spool_corrections
from autocal.swivel_pulley import swivel_geometry_from_m669


# Line travel between two points below this is encoder noise or stretch, not motion.
SHEAVE_MOTION_DEADBAND_MM = 0.5


# differs from a canonical block and tackle (strand k passed k wheels). HP5r lower ropes run
# anchor pinhole -> effector pinhole -> two effector wheels -> pinhole -> anchor.
_WHEELS_PER_STRAND = {("hangprinter_5_pulley_reduced", 2): (0, 2)}


def sheave_loss_counts(dataset: dict) -> np.ndarray:
    """Per axis, the wheels passed summed over every strand of every rope.

    A rope's force on the effector is `U*T0 - s*Delta*sum_k n_k` for spool-side tension T0,
    sheave friction `Delta` (N) and line direction s, so a whole axis loses `s*Delta*count`.
    """
    num_anchors = int(dataset["num_anchors"])
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    machine = str(dataset.get("machine_type", ""))
    counts = np.zeros(num_anchors)
    for axis in range(num_anchors):
        advantage = int(round(_axis_value(m666.get("U"), axis, 1.0)))
        wheels = _WHEELS_PER_STRAND.get((machine, advantage), range(1, advantage + 1))
        counts[axis] = _axis_value(m666.get("N"), axis, 1.0) * sum(wheels)
    return counts


def line_motion_directions(dataset: dict) -> np.ndarray:
    """Each line's direction at each point: +1 reeling in, -1 paying out, 0 unknown.

    Wheels stick at rest, so a point keeps the direction of the line's last resolved motion
    within its sweep leg (consecutive points sharing one sensor anchor). A leg starts after
    unrecorded repositioning, so a line stays 0 until it has moved within the leg. A matched-pair
    revisit records the angles it approached from (`approach_angles_deg`), and its lines move
    from there.
    """
    return _line_motion(dataset)[0]


def _line_motion(dataset: dict):
    """`line_motion_directions`, and whether each line moved past the deadband into each point."""
    num_anchors = int(dataset["num_anchors"])
    mm_per_degree = (dataset.get("config") or {}).get("mm_per_degree")
    rows: List[np.ndarray] = []
    moved: List[np.ndarray] = []
    for sweep in dataset.get("sweeps", []):
        leg, previous, direction = None, None, np.zeros(num_anchors)
        for point in sweep.get("data_points", []):
            angles = point.get("raw_angles_deg")
            resolved = np.zeros(num_anchors, dtype=bool)
            if mm_per_degree is None or angles is None:
                rows.append(np.zeros(num_anchors))
                moved.append(resolved)
                leg = None
                continue
            length = np.asarray(angles, dtype=float) * np.asarray(mm_per_degree, dtype=float)
            point_leg = int(point.get("source_sensor_anchor", sweep["sensor_anchor"]))
            approach = point.get("approach_angles_deg")
            if point_leg != leg:
                direction = np.zeros(num_anchors)
            if approach is not None:
                previous = np.asarray(approach, dtype=float) * np.asarray(mm_per_degree, dtype=float)
            if approach is not None or point_leg == leg:
                step = length - previous
                resolved = np.abs(step) > SHEAVE_MOTION_DEADBAND_MM
                direction = np.where(resolved, -np.sign(step), direction)
            rows.append(direction)
            moved.append(resolved)
            leg, previous = point_leg, length
    return (np.asarray(rows, dtype=float).reshape(-1, num_anchors),
            np.asarray(moved, dtype=bool).reshape(-1, num_anchors))


def matched_pairs(dataset: dict) -> np.ndarray:
    """Row pairs (forward, revisit) of matched-pair points, as point indices over the whole dataset.

    A revisit holds a forward point's setpoint after approaching it from beyond. It pairs with the
    latest earlier forward point of its sweep with the same leg (sensor anchor) and drive setpoint.
    A pair counts only when every torque-controlled line moved past the deadband into both points
    and reversed between them; a direction kept from earlier motion does not count.
    """
    directions, moved = _line_motion(dataset)
    pairs, row = [], 0
    for sweep in dataset.get("sweeps", []):
        forward: Dict[tuple, int] = {}
        for index, point in enumerate(sweep.get("data_points", [])):
            sensor = int(point.get("source_sensor_anchor", sweep["sensor_anchor"]))
            key = (sensor, point.get("drive_setpoint_mm"))
            if point.get("approach_angles_deg") is None:
                forward[key] = row + index
            elif key[1] is not None and key in forward:
                first, second = forward.pop(key), row + index
                # Every line neither driven nor fixed runs in torque mode. A spare one without a
                # recorded range must reverse too once it moves; a still line keeps its direction.
                drive = int(point.get("source_drive_anchor", sweep["drive_anchor"]))
                held = {drive, *(int(anchor) for anchor in sweep["fixed_anchors"])}
                ranged = {sensor, *(int(extra["anchor"]) for extra in point.get("extra_sensor_ranges", []))}
                torque = [anchor for anchor in range(moved.shape[1]) if anchor not in held
                          and (anchor in ranged or moved[[first, second], anchor].any())]
                if (np.all(moved[[first, second]][:, torque])
                        and np.all(directions[first, torque] * directions[second, torque] < 0)):
                    pairs.append((first, second))
        row += len(sweep.get("data_points", []))
    return np.asarray(pairs, dtype=int).reshape(-1, 2)


def sheave_friction_per_line(dataset: dict, sheave_friction_n: float) -> List[float]:
    """Firmware/transform `D` per axis: the saturated force loss of one line, `Delta * sum(n_k)` (N)."""
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    counts = sheave_loss_counts(dataset)
    lines = [_axis_value(m666.get("N"), axis, 1.0) for axis in range(len(counts))]
    return [float(sheave_friction_n) * count / line for count, line in zip(counts, lines)]


def _point_value(point: dict, mean_key: str, raw_key: str, use_noise_mean: bool) -> float:
    if use_noise_mean and point.get(mean_key) is not None:
        return float(point[mean_key])
    return float(point[raw_key])


def has_spare_winches(dataset: dict) -> bool:
    return (str(dataset.get("machine_type", "")).startswith("hangprinter_")
            and int(dataset["num_anchors"]) > int(dataset["dimensions"]) + 1)


def has_extra_sensor_data(dataset: dict) -> bool:
    return any(point.get("extra_sensor_ranges") for sweep in dataset.get("sweeps", [])
               for point in sweep.get("data_points", []))


def dataset_line_lengths(dataset: dict, *, use_noise_mean: bool = True) -> Dict[str, np.ndarray]:
    """Return every point's length change on every line, in mm, with its sweep index."""
    num_anchors = int(dataset["num_anchors"])
    mm_per_degree = (dataset.get("config") or {}).get("mm_per_degree")
    lengths: List[List[float]] = []
    sweep_index: List[int] = []
    for index, sweep in enumerate(dataset.get("sweeps", [])):
        fixed = [int(anchor) for anchor in sweep["fixed_anchors"]]
        drive, sensor = int(sweep["drive_anchor"]), int(sweep["sensor_anchor"])
        for point in sweep.get("data_points", []):
            # Unused winches are compliant and can be slack. Their encoders
            # cannot constrain the effector pose; NaN marks an absent range.
            row = [float("nan")] * num_anchors
            errors = point.get("fixed_error_angles_mu_deg") if use_noise_mean else None
            if errors is None:
                errors = point.get("fixed_error_angles_deg")
            for anchor, target in zip(fixed, sweep["fixed_lengths"]):
                row[anchor] = float(target)
                if mm_per_degree is not None and errors is not None and errors[anchor] is not None:
                    row[anchor] += float(errors[anchor]) * float(mm_per_degree[anchor])
            row[drive] = _point_value(point, "l_drive_mu", "l_drive", use_noise_mean)
            row[sensor] = _point_value(point, "l_sensor_mu", "l_sensor", use_noise_mean)
            for extra in point.get("extra_sensor_ranges", []):
                if extra.get("accepted") is True:
                    row[int(extra["anchor"])] = _point_value(extra, "length_mu_mm", "length_mm", use_noise_mean)
            lengths.append(row)
            sweep_index.append(index)
    return {
        "lengths_mm": np.asarray(lengths, dtype=float).reshape(-1, num_anchors),
        "sweep_index": np.asarray(sweep_index, dtype=int),
    }


def has_force_contrast(dataset: dict) -> bool:
    """Whether the dataset spans multiple commanded force levels (breaking equal-strain degeneracy)."""
    sweeps = dataset.get("sweeps", [])
    if len(sweeps) < 2:
        return False
    targets = [
        float((sweep.get("metadata") or {})["strand_tension_n"])
        for sweep in sweeps
        if (sweep.get("metadata") or {}).get("strand_tension_n") is not None
    ]
    if len(targets) >= 2 and all(np.isfinite(v) and v > 0.0 for v in targets):
        if max(targets) > 1.15 * min(targets):
            return True
    forces = [
        float(point["sensor_force_n"])
        for sweep in sweeps
        for point in sweep.get("data_points", [])
        if isinstance(point.get("sensor_force_n"), (int, float))
        and np.isfinite(point["sensor_force_n"])
        and float(point["sensor_force_n"]) > 0.0
    ]
    if len(forces) >= 2:
        if not is_equal_strain(dataset) and max(forces) > 1.15 * min(forces):
            return True
    return False


def _home_strain(dataset: dict, *, spring_k_multiplier: float = 1.0) -> Optional[tuple[float, np.ndarray]]:
    """Low lines hang slack at encoder zero. Approximate their measurement strain by T/EA.

    Applies only to equal-strain sweeps on HP3/HP4 that have no per-point stretch model.
    Per-point flex models already treat encoder zero as unstretched.
    """
    if int(dataset["num_anchors"]) != int(dataset["dimensions"]) + 1 or not is_equal_strain(dataset):
        return None
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    targets = [(s.get("metadata") or {}).get("strand_tension_n") for s in dataset["sweeps"]]
    try:
        targets = np.asarray(targets, dtype=float)
        stiffness = float(m666["S"]) * max(float(spring_k_multiplier), 1e-9)
        advantage = np.broadcast_to(np.asarray(m666["U"], dtype=float), (4,))
        guy = np.broadcast_to(np.asarray(m666["Y"], dtype=float), (4,))
    except (KeyError, TypeError, ValueError):
        return None
    if not (np.all(np.isfinite(targets) & (targets > 0)) and np.allclose(targets, targets[0])
            and np.isfinite(stiffness) and stiffness > 0
            and np.all(np.isfinite(advantage) & (advantage > 0))
            and np.all(np.isfinite(guy) & (guy >= 0))):
        return None
    return targets[0] / stiffness, guy[:3] / advantage[:3]


def _uses_pose_stretch(dataset: dict, model: FlexModel) -> bool:
    num_anchors = int(dataset["num_anchors"])
    has_new_physics = (
        model.has_spool_physics
        or model.has_home_tension
        or model.has_structural_compliance
        or has_compliance_probes(dataset)
    )
    if any(mesh_metadata(sweep) is not None for sweep in dataset.get("sweeps", [])):
        return not is_equal_strain(dataset) or has_force_contrast(dataset) or has_new_physics
    if has_force_contrast(dataset) or has_new_physics:
        return True
    return num_anchors > int(dataset["dimensions"]) + 1 and (is_equal_strain(dataset) or has_extra_sensor_data(dataset))


def dataset_stretch(
    dataset: dict,
    *,
    spring_k_multiplier: float = 1.0,
    sheave_friction_n: float = 0.0,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
    require_pose_evidence: bool = True,
) -> StretchInputs | None:
    """Recorded sensor loads plus firmware compliance/spool model for per-pose range correction.

    Static equilibrium and every commanded torque determine the line loads.
    A rejected extra range still contributes its commanded force.
    Historical constant-force/equal-strain 4-anchor records without spool physics
    (K/V), home tension (T), compliance probes, or force contrast retain the
    rigid home-strain fit; modern machines with flex + spool storage or measured
    compliance use the full per-pose model by default. Force-contrast planning
    can request the recorded loads even when the pose fit uses a rigid model.
    """
    num_anchors = int(dataset["num_anchors"])
    config = dataset.get("config") or {}
    m666 = config.get("m666_before_data_collection") or {}
    model = FlexModel.from_m666(m666, num_axes=num_anchors, spring_k_multiplier=spring_k_multiplier)
    if model is None:
        return None
    if rope_stiffness_n is not None and np.isfinite(rope_stiffness_n) and float(rope_stiffness_n) > 0.0:
        model = model.with_rope_stiffness(float(rope_stiffness_n))
    if structural_compliance_mm_per_n is not None:
        model = model.with_structural_compliance(structural_compliance_mm_per_n)
    if require_pose_evidence and not _uses_pose_stretch(dataset, model):
        return None
    points = [(sweep, point) for sweep in dataset.get("sweeps", []) for point in sweep.get("data_points", [])]
    if not points or not all(isinstance(point.get("sensor_force_n"), (int, float))
                             and np.isfinite(point["sensor_force_n"]) for _, point in points):
        return None
    sensors = np.array([int(point.get("source_sensor_anchor", sweep["sensor_anchor"])) for sweep, point in points])
    known = np.full((len(points), num_anchors), np.nan)
    for index, (_, point) in enumerate(points):
        for extra in point.get("extra_sensor_ranges", []):
            force = float(extra["force_n"])
            if not np.isfinite(force) or force <= 0:
                raise ValueError("Extra sensor requires a positive finite recorded force")
            known[index, int(extra["anchor"])] = force
    swivel = swivel_geometry_from_m669(config.get("m669"), num_anchors)
    return dict(
        model=model,
        sensors=sensors,
        known=known,
        forces=np.array([point["sensor_force_n"] for _, point in points]),
        weight=float(m666.get("W", 0.)) * 9.81,
        passive=float((config.get("force_tuning") or {}).get("force_low_n", 0.)),
        spool_correction_mm=dataset_spool_corrections(dataset, model) if model.has_spool_physics else None,
        swivel=swivel,
        sheave_basis=line_motion_directions(dataset) * sheave_loss_counts(dataset)[None, :],
        sheave_friction_n=float(sheave_friction_n),
    )


def with_simulator_span_forces(dataset: dict, stretch: dict) -> dict:
    """Instrument the aligned HP5r point residuals with the last encoder read's loads.

    A complete simulator snapshot supplies local span and guy loads directly.
    This diagnostic keeps the existing material payout, including its inputs and
    clock. In particular neither a recorded contact drop nor a distal load
    becomes a winding force. The encoder statistic can cover a longer window
    than its last force sample.
    """
    from autocal.contact_observation import aligned_span_forces, simulator_contact_routes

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
    return {**stretch, "simulator_span_forces": np.asarray(loads, dtype=float)}


def shift_dataset_home_offsets(dataset: dict, home_offsets_mm: Sequence[float]) -> dict:
    """Return a copy of the dataset whose length changes include the home length offsets."""
    offsets = [float(value) for value in home_offsets_mm]
    shifted = dict(dataset)
    shifted["sweeps"] = []
    for sweep in dataset.get("sweeps", []):
        fixed = [int(anchor) for anchor in sweep["fixed_anchors"]]
        drive, sensor = int(sweep["drive_anchor"]), int(sweep["sensor_anchor"])
        new_sweep = dict(sweep)
        new_sweep["fixed_lengths"] = [float(value) + offsets[anchor] for anchor, value in zip(fixed, sweep["fixed_lengths"])]
        new_sweep["data_points"] = []
        for point in sweep.get("data_points", []):
            new_point = dict(point)
            for key, anchor in (("l_drive", drive), ("l_drive_mu", drive), ("l_sensor", sensor), ("l_sensor_mu", sensor)):
                if new_point.get(key) is not None:
                    new_point[key] = float(new_point[key]) + offsets[anchor]
            if "extra_sensor_ranges" in point:
                new_point["extra_sensor_ranges"] = [dict(extra) for extra in point["extra_sensor_ranges"]]
                for extra in new_point["extra_sensor_ranges"]:
                    for key in ("length_mm", "length_mu_mm"):
                        if extra.get(key) is not None:
                            extra[key] = float(extra[key]) + offsets[int(extra["anchor"])]
            new_sweep["data_points"].append(new_point)
        shifted["sweeps"].append(new_sweep)
    return shifted


@dataclass(frozen=True)
class PoseObservations:
    """Fixed inputs to a joint anchor, pose, home-offset or spool fit at one trial material model."""
    machine_type: str
    dimensions: int
    lengths_mm: np.ndarray
    sweep_index: np.ndarray
    stretch: StretchInputs | None
    swivel: dict | None

    @classmethod
    def from_dataset(cls, dataset, stretch: StretchInputs | None, *, use_noise_mean: bool):
        ranges = dataset_line_lengths(dataset, use_noise_mean=use_noise_mean)
        swivel = stretch["swivel"] if stretch is not None else swivel_geometry_from_m669(
            (dataset.get("config") or {}).get("m669"), int(dataset["num_anchors"]),
        )
        return cls(str(dataset["machine_type"]), int(dataset["dimensions"]), ranges["lengths_mm"],
                   ranges["sweep_index"], stretch, swivel)
