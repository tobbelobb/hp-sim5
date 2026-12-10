"""Point-based least-squares anchor fit.

It is the anchor fit on every Hangprinter, and estimates the home offsets used by
the ellipse reference fit and the spool searches.

Every data point holds one length change per line. A rigid machine with n lines
and d effector coordinates leaves n - d consistency conditions on those lengths.
This fit moves the anchors until all points satisfy them, without assuming that a
sweep traces an ellipse.

It can also fit home length offsets. The encoder origin is taken with some lines
slack while every measurement is taken under tension, so the lengths at the origin
do not describe one effector position. Of the n possible per-line offsets, d are
equivalent to moving the home position, which leaves n - d real ones. They are
placed on the last n - d lines. HP4 equal-strain data can also use configured
compliance to estimate the ABC offsets that set the physical home reference.
"""
from __future__ import annotations

import warnings
from dataclasses import dataclass, replace
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import least_squares

from autocal.compliance import has_compliance_probes
from autocal.flex import FlexModel, MaterialReplay, _axis_value, replay_spool_material, spool_trace_corrections
from autocal.spool_trace_readings import parse_force_readings, reading_matrix
from autocal.swivel_pulley import home_line_lengths, line_geometry, swivel_geometry_from_m669

from autocal.theoretical_ellipse import anchor_opt_vec_to_matrix, anchors_matrix_to_opt_vec, get_anchor_opt_bounds

# Wide enough for the stretch of any realistic line, narrow enough to keep the offsets
# from trading against anchor moves when all poses lie on one surface.
HOME_OFFSET_PRIOR_SIGMA_MM = 5.0
SHEAVE_FRICTION_BOUND_N = 2.0
# Line travel between two points below this is encoder noise or stretch, not motion.
SHEAVE_MOTION_DEADBAND_MM = 0.5
_POSITION_ITERATIONS = 25
_MIN_SCALE_MM = 0.02


@dataclass(frozen=True)
class PosePhysicalModel:
    """Coherent fitted physical model shared across fitting, VarPro, covariance, jackknife, and planning."""

    spring_k_multiplier: float = 1.0
    fit_home_offsets: bool = True
    home_offset_prior_sigma_mm: float = HOME_OFFSET_PRIOR_SIGMA_MM
    sheave_friction_n: float = 0.0
    use_noise_mean: bool = True
    fit_stretch_varpro: bool = False
    varpro_fixed_ripple_period: Optional[int] = None
    stiffness_estimated: bool = False
    compliance_estimator: str = "settled"
    structural_compliance_mm_per_n: Optional[Tuple[float, ...]] = None
    rope_stiffness_n: Optional[float] = None
    stiffness_provenance: Optional[str] = None


# Bearing wheels each strand of one rope has passed, counted from the spool, where the scene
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


# Wheel counts per strand (_WHEELS_PER_STRAND) checked against the scene; Delta and D on other
# machines would rest on the canonical block-and-tackle guess.
SHEAVE_TOPOLOGY_VERIFIED = ("hangprinter_5_pulley_reduced",)


def fit_sheave_friction_from_pairs(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Sequence[float],
    *,
    spring_k_multiplier: float = 1.0,
    use_noise_mean: bool = True,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
) -> Optional[Dict[str, float]]:
    """Sheave friction `Delta` (N per wheel) from matched-pair residual gaps.

    The two points of a pair share the setpoint and every force bias that does not depend on the
    direction of motion. Their residuals differ by the sheave loss on the torque-controlled lines,
    which reverses with the lines. `Delta` is the value that closes those gaps; the geometry
    only needs to be close. Gauss-Newton on the near-linear gaps, with outlying gaps dropped.

    The gaps also carry the line stretch at the pair's two tensions, so `Delta` moves with the
    assumed stiffness: `d_delta_d_log_ea_n` reports the change per unit of log(EA).
    Returns None without resolved pairs, on machines outside `SHEAVE_TOPOLOGY_VERIFIED`, or when
    the gaps do not depend on `Delta`.
    """
    pairs = matched_pairs(dataset)
    if not len(pairs):
        return None
    if str(dataset.get("machine_type")) not in SHEAVE_TOPOLOGY_VERIFIED:
        warnings.warn(f"matched pairs ignored: sheave topology of {dataset.get('machine_type')!r} is not verified")
        return None
    lengths = dataset_line_lengths(dataset, use_noise_mean=use_noise_mean)["lengths_mm"]
    swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), int(dataset["num_anchors"]))
    both = np.isfinite(lengths[pairs[:, 0]]) & np.isfinite(lengths[pairs[:, 1]])

    def solve(k_multiplier: float):
        stretch = dataset_stretch(
            dataset,
            spring_k_multiplier=k_multiplier,
            structural_compliance_mm_per_n=structural_compliance_mm_per_n,
            rope_stiffness_n=rope_stiffness_n,
        )
        if stretch is None:
            return None

        def gaps(delta: float) -> np.ndarray:
            r = consistency_residuals(anchors, lengths, home_offsets_mm,
                                      stretch=with_sheave_friction(stretch, delta), swivel=swivel)
            return np.where(both, r[pairs[:, 1]] - r[pairs[:, 0]], np.nan).ravel()

        delta, step = 0.0, 0.05
        kept = np.isfinite(gaps(0.0))
        for _ in range(4):
            gap = gaps(delta)
            slope = (gaps(delta + step) - gap) / step
            scale = max(1.4826 * float(np.median(np.abs(gap[kept] - np.median(gap[kept])))), _MIN_SCALE_MM)
            kept = (np.isfinite(gap) & np.isfinite(slope)
                    & (np.abs(gap - np.median(gap[np.isfinite(gap)])) <= REJECT_SCALES * scale))
            information = float(np.sum(slope[kept] ** 2))
            if not information > 0.0:
                warnings.warn("matched-pair gaps do not depend on sheave friction; Delta not fitted")
                return None
            delta = float(np.clip(delta - np.sum(gap[kept] * slope[kept]) / information, 0.0, SHEAVE_FRICTION_BOUND_N))
        sigma = float(np.sqrt(np.mean(gaps(delta)[kept] ** 2)))
        return delta, sigma, sigma / np.sqrt(information)

    fit = solve(spring_k_multiplier)
    stiffer = solve(spring_k_multiplier * 1.05) if fit is not None else None
    if stiffer is None:
        return None
    return {"sheave_friction_n": fit[0], "std_n": float(fit[2]), "num_pairs": int(len(pairs)),
            "gap_rms_mm": fit[1], "d_delta_d_log_ea_n": (stiffer[0] - fit[0]) / float(np.log(1.05))}


def sheave_friction_per_line(dataset: dict, sheave_friction_n: float) -> List[float]:
    """Firmware/transform `D` per axis: the saturated force loss of one line, `Delta * sum(n_k)` (N)."""
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    counts = sheave_loss_counts(dataset)
    lines = [_axis_value(m666.get("N"), axis, 1.0) for axis in range(len(counts))]
    return [float(sheave_friction_n) * count / line for count, line in zip(counts, lines)]


def with_sheave_friction(stretch: Optional[dict], sheave_friction_n: float) -> Optional[dict]:
    """Return a stretch dict whose predicted forces include sheave friction `sheave_friction_n` (N per wheel)."""
    if stretch is None or float(sheave_friction_n) == float(stretch.get("sheave_friction_n", 0.0)):
        return stretch
    return {**stretch, "sheave_friction_n": float(sheave_friction_n)}


def _sheave_excess(stretch: dict) -> Optional[np.ndarray]:
    """Spool-side minus effector-side axis force from sheave friction, per point and line (N)."""
    delta = float(stretch.get("sheave_friction_n", 0.0))
    if delta == 0.0:
        return None
    return delta * stretch["sheave_basis"]


def _known_forces(stretch: dict, measured: np.ndarray) -> np.ndarray:
    """Effector-side force of every torque-controlled line, NaN where static equilibrium sets it.

    Recorded forces are commanded motor forces, i.e. spool side. The wheels pass the effector
    `_sheave_excess` less; a line whose loss exceeds its command goes slack.
    """
    known = np.where(measured, np.nan, stretch["passive"])
    known = np.where(np.isfinite(stretch["known"]), stretch["known"], known)
    known[np.arange(len(known)), stretch["sensors"]] = stretch["forces"]
    excess = _sheave_excess(stretch)
    return known if excess is None else np.maximum(known - excess, 0.0)
# Disturbed points sit tens of scales out, clean ones within a few. Anything from
# 8 to 15 rejects the same points on the robustness datasets.
REJECT_SCALES = 10.0
_REJECT_ROUNDS = 3


def robust_loss(kind: str, num_prior: int):
    """scipy loss: robust on range misfits, quadratic on the trailing Gaussian prior terms.

    A bounded loss on a prior would cap its cost, and an offset the poses cannot
    pin down would then run off and carry the anchors with it.
    """
    def rho(z: np.ndarray) -> np.ndarray:
        out = np.empty((3, z.size))
        if kind == "soft_l1":
            t = 1.0 + z
            out[0], out[1], out[2] = 2.0 * (np.sqrt(t) - 1.0), t ** -0.5, -0.5 * t ** -1.5
        else:
            out[0], out[1], out[2] = np.arctan(z), 1.0 / (1.0 + z ** 2), -2.0 * z / (1.0 + z ** 2) ** 2
        if num_prior:
            out[0, -num_prior:], out[1, -num_prior:], out[2, -num_prior:] = z[-num_prior:], 1.0, 0.0
        return out
    return rho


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
        from autocal.equal_strain import is_equal_strain
        if not is_equal_strain(dataset) and max(forces) > 1.15 * min(forces):
            return True
    return False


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


def _spool_trace_inputs(dataset: dict, points) -> SpoolTraceInputs:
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
            matrix = np.concatenate([directions.transpose(0, 2, 1),
                                     np.eye(len(anchors))[None] * np.isfinite(known)[:, :, None]], axis=1)
            load = np.zeros((len(rows), dims))
            load[:, -1] = weight_n
            rhs = np.concatenate([load, np.nan_to_num(known)], axis=1)[:, :, None]
            transpose = matrix.transpose(0, 2, 1)
            solution = np.linalg.solve(transpose @ matrix + 1e-9 * np.eye(len(anchors)), transpose @ rhs)[:, :, 0]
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


def _trace_force_context(dataset: dict, points=None):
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
    traced = _spool_trace_inputs(dataset, points)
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


def dataset_spool_force_summary(dataset: dict) -> Dict[str, object]:
    """Summarize the force inputs of the winding replay by quantity and provenance.

    `direction_counts` labels each trace cell of the G2 equilibrium basis and `winding_counts` the
    strand tension the replay winds at (see `SpoolTraceInputs` and `winding_tensions_with_sources`).
    `winding_intervals` counts winding intervals per label with their longest duration, all under
    `winding_interval_rule`. `sampled_command_state` counts trace cells by the latest firmware reply
    at each retained read; it is not a count of commands. `assumed_command_cells` counts cells whose
    command state rests on the request alone. No field observes the drive's actual mode.
    """
    traced, forces, sources = _trace_force_context(dataset)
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


def dataset_spool_corrections(dataset: dict, model: FlexModel) -> np.ndarray:
    """Drum-storage correction (mm) of every point and line from the winding history.

    Equilibrium completes the G2 direction basis; the winding replays proximal strand tension chosen
    by `winding_tensions_with_sources`, each interval at the force of its closing read.
    """
    traced, forces, sources = _trace_force_context(dataset)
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


def dataset_stretch(
    dataset: dict,
    *,
    spring_k_multiplier: float = 1.0,
    sheave_friction_n: float = 0.0,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
):
    """Recorded sensor loads plus firmware compliance/spool model for per-pose range correction.

    Static equilibrium and every commanded torque determine the line loads.
    A rejected extra range still contributes its commanded force.
    Historical constant-force/equal-strain 4-anchor records without spool physics
    (K/V), home tension (T), compliance probes, or force contrast retain the
    rigid home-strain fit; modern machines with flex + spool storage or measured
    compliance use the full per-pose model by default.
    """
    from autocal.dataset_roles import mesh_metadata
    from autocal.equal_strain import is_equal_strain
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
    has_new_physics = (
        model.has_spool_physics
        or model.has_home_tension
        or model.has_structural_compliance
        or has_compliance_probes(dataset)
    )
    if any(mesh_metadata(sweep) is not None for sweep in dataset.get("sweeps", [])):
        if is_equal_strain(dataset) and not has_force_contrast(dataset) and not has_new_physics:
            return None
    elif not has_force_contrast(dataset) and not has_new_physics and (
        num_anchors <= int(dataset["dimensions"]) + 1
        or not (is_equal_strain(dataset) or has_extra_sensor_data(dataset))
    ):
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


def _prepare_stretch_precomp(anchors_shape, measured, stretch):
    observed = stretch.get("simulator_span_forces")
    if observed is not None:
        proximal, distal = observed[..., 0], observed[..., 1]
        return {"tensions": distal, "guy_excess": proximal - distal}
    num_points = len(measured)
    num_anchors, dims = anchors_shape
    known = _known_forces(stretch, measured)
    selectors = np.eye(num_anchors)[None, :, :] * np.isfinite(known)[:, :, None]
    load = np.zeros((num_points, dims))
    load[:, -1] = stretch["weight"]
    rhs_known = np.concatenate([load, np.nan_to_num(known)], axis=1)[:, :, None]
    guy_excess = _sheave_excess(stretch)
    if guy_excess is not None:
        # A commanded line's guy wire carries the command itself, even where the wheels slacken it.
        spool = _known_forces({**stretch, "sheave_friction_n": 0.0}, measured)
        guy_excess = np.where(np.isfinite(spool), spool - known, guy_excess)
    return {"selectors": selectors, "rhs_known": rhs_known, "ridge": 1e-12 * np.eye(num_anchors),
            "guy_excess": guy_excess}


def stretch_corrected_lengths(anchors, positions, absolute, measured, stretch, *, _precomp=None):
    swivel = stretch.get("swivel")
    precomp = _precomp or _prepare_stretch_precomp(anchors.shape, measured, stretch)
    tensions = precomp.get("tensions")
    if tensions is None:
        _, directions = line_geometry(anchors, positions, swivel=swivel)
        matrix = np.concatenate([directions.transpose(0, 2, 1), precomp["selectors"]], axis=1)
        # Trial geometries can make the static system singular during fitting.
        # A tiny ridge keeps their residual finite without changing reachable loads.
        transpose = matrix.transpose(0, 2, 1)
        normal = transpose @ matrix + precomp["ridge"]
        rhs = transpose @ precomp["rhs_known"]
        tensions = np.linalg.solve(normal, rhs)[:, :, 0]
    model = stretch["model"]
    spool = stretch.get("spool_correction_mm")
    # Drum storage depends on the winding history only, not on the trial geometry.
    material = absolute if spool is None else absolute + np.where(measured, spool, 0.0)
    home_dist = home_line_lengths(anchors, swivel=swivel) if model.has_home_tension else None
    return model.corrected_distance_matrix(material, tensions, home_distance_mm=home_dist,
                                           guy_excess_n=precomp["guy_excess"])


def consistency_residuals(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    home_offsets_mm: np.ndarray,
    *,
    stretch=None,
    swivel=None,
) -> np.ndarray:
    """Per-point, per-line length misfit at each point's best effector position, in mm."""
    anchors = np.asarray(anchors, dtype=float)
    eff_swivel = swivel if swivel is not None else (stretch.get("swivel") if isinstance(stretch, dict) else None)
    positions, absolute = fit_point_positions(
        anchors, lengths_mm, home_offsets_mm, stretch=stretch, swivel=eff_swivel,
    )
    measured = np.isfinite(lengths_mm)
    dist, _ = line_geometry(anchors, positions, swivel=eff_swivel)
    return np.where(measured, dist - absolute, 0.0)


def fit_point_positions(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    home_offsets_mm,
    *,
    stretch=None,
    swivel=None,
):
    """Each point's best effector position and its stretch-corrected absolute line lengths."""
    anchors = np.asarray(anchors, dtype=float)
    dimensions = anchors.shape[1]
    eff_swivel = swivel if swivel is not None else (stretch.get("swivel") if isinstance(stretch, dict) else None)
    measured = np.isfinite(lengths_mm)
    absolute = (home_line_lengths(anchors, swivel=eff_swivel) + np.asarray(home_offsets_mm, dtype=float)
                + np.where(measured, lengths_mm, 0.0))
    positions = np.zeros((lengths_mm.shape[0], dimensions))
    damping = 1e-9 * np.eye(dimensions)
    precomp = _prepare_stretch_precomp(anchors.shape, measured, stretch) if stretch is not None else None
    for _ in range(_POSITION_ITERATIONS):
        distance, dir_to_anchor = line_geometry(anchors, positions, swivel=eff_swivel)
        direction = -dir_to_anchor * measured[:, :, None]
        corrected = (absolute if stretch is None else
                     stretch_corrected_lengths(anchors, positions, absolute, measured, stretch, _precomp=precomp))
        misfit = np.where(measured, distance - corrected, 0.0)
        normal = np.einsum("pni,pnj->pij", direction, direction) + damping
        gradient = np.einsum("pni,pn->pi", direction, misfit)
        step = np.linalg.solve(normal, gradient[:, :, None])[:, :, 0]
        positions = positions - step
        if step.size and float(np.max(np.abs(step))) < 1e-9:
            break
    if stretch is not None:
        absolute = stretch_corrected_lengths(anchors, positions, absolute, measured, stretch, _precomp=precomp)
    return positions, absolute


def _home_strain(dataset: dict, *, spring_k_multiplier: float = 1.0) -> Optional[tuple[float, np.ndarray]]:
    """Low lines hang slack at encoder zero. Approximate their measurement strain by T/EA.

    Applies only to equal-strain sweeps on HP3/HP4 that have no per-point stretch model.
    Per-point flex models already treat encoder zero as unstretched.
    """
    from autocal.equal_strain import is_equal_strain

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


def point_friction_sensitivity(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    home_offsets_mm: Sequence[float],
    stretch: dict,
    *,
    swivel=None,
) -> Dict[str, np.ndarray]:
    """Static tension amplification ||dT/dF_sensor|| and stretch sensitivity ||dL/dF_sensor|| per point.

    Quantifies how strongly a 1 N directional friction error on the active torque-controlled
    sensor motor perturbs all line tensions and modeled elastic line lengths at each pose.
    """
    anchors = np.asarray(anchors, dtype=float)
    lengths_mm = np.asarray(lengths_mm, dtype=float)
    eff_swivel = swivel if swivel is not None else stretch.get("swivel")
    positions, _ = fit_point_positions(anchors, lengths_mm, home_offsets_mm, stretch=stretch, swivel=eff_swivel)
    dist, dirs = line_geometry(anchors, positions, swivel=eff_swivel)
    num_points, num_anchors = lengths_mm.shape
    dims = anchors.shape[1]
    measured = np.isfinite(lengths_mm)
    known = _known_forces(stretch, measured)
    selectors = np.eye(num_anchors)[None, :, :] * np.isfinite(known)[:, :, None]
    matrix = np.concatenate([dirs.transpose(0, 2, 1), selectors], axis=1)
    mt = matrix.transpose(0, 2, 1)
    ridge = 1e-12 * np.eye(num_anchors)
    pinv = np.linalg.solve(mt @ matrix + ridge, mt)
    sensors = np.asarray(stretch["sensors"], dtype=int)
    dT_dF = np.array([pinv[i, :, dims + sensors[i]] for i in range(num_points)], dtype=float)

    model = stretch["model"]
    arrays = model._arrays_for(num_anchors)
    ma = arrays["ma"]
    guy = arrays["guy"]
    s_eff = arrays["s_eff"]
    c_struct = arrays["c_struct"]
    dL_dF = dT_dF * ((dist + guy[None, :] / ma[None, :]) / s_eff[None, :] + c_struct[None, :])
    return {
        "dT_dF_sensor": dT_dF,
        "dL_dF_sensor_mm_per_n": dL_dF,
        "tension_amplification": np.linalg.norm(dT_dF, axis=1),
        "stretch_sensitivity_mm_per_n": np.linalg.norm(dL_dF, axis=1),
        "sensor_force_n": np.asarray(stretch["forces"], dtype=float),
    }


def fit_pose_least_squares(
    dataset: dict,
    initial_anchors: np.ndarray,
    *,
    fit_home_offsets: bool,
    home_offset_prior_sigma_mm: float,
    use_noise_mean: bool = True,
    extra_initial_anchors: Sequence[np.ndarray] = (),
    fit_stretch_varpro: bool = False,
    varpro_allow_ripple: bool = True,
    varpro_fixed_ripple_period: Optional[int] = None,
    spring_k_multiplier: float = 1.0,
    sheave_friction_n: float = 0.0,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
) -> Dict[str, object]:
    """Fit anchors, and home length offsets once the data determines them.

    Few sweeps can leave an offset free to trade against an anchor: three HP3
    sweeps that all hold D let D's height run to its bound for a slightly smaller
    misfit. So offsets are fitted only when their posterior standard deviation at
    the offset-free fit is below half the prior's, and dropped again if they land
    beyond two prior sigmas. `home_offsets_skipped` then says why.
    """
    struct_tuple = (
        tuple(float(c) for c in structural_compliance_mm_per_n)
        if structural_compliance_mm_per_n is not None
        else None
    )
    rope_ea_opt = (
        float(rope_stiffness_n)
        if rope_stiffness_n is not None and np.isfinite(rope_stiffness_n) and float(rope_stiffness_n) > 0.0
        else None
    )

    def _attach_model(result: Dict[str, object]) -> Dict[str, object]:
        varpro = result.get("varpro")
        model = PosePhysicalModel(
            spring_k_multiplier=float(spring_k_multiplier),
            fit_home_offsets=bool(result.get("fit_home_offsets", False)) and not result.get("home_offsets_skipped"),
            home_offset_prior_sigma_mm=float(home_offset_prior_sigma_mm),
            sheave_friction_n=float(result.get("sheave_friction_n", 0.0)),
            use_noise_mean=bool(use_noise_mean),
            fit_stretch_varpro=isinstance(varpro, dict),
            varpro_fixed_ripple_period=(varpro.get("ripple_period") if isinstance(varpro, dict) else varpro_fixed_ripple_period),
            structural_compliance_mm_per_n=struct_tuple,
            rope_stiffness_n=rope_ea_opt,
        )
        return {**result, "physical_model": model}

    def _maybe_varpro(result: Dict[str, object]) -> Dict[str, object]:
        attached = _attach_model(result)
        if not fit_stretch_varpro or not attached.get("stretch_corrected"):
            return attached
        from autocal.stretch_varpro import fit_pose_varpro
        refined = fit_pose_varpro(
            dataset,
            attached,
            use_noise_mean=use_noise_mean,
            allow_ripple=varpro_allow_ripple,
            fixed_ripple_period=varpro_fixed_ripple_period,
            home_offset_prior_sigma_mm=home_offset_prior_sigma_mm,
            spring_k_multiplier=spring_k_multiplier,
            sheave_friction_n=float(attached.get("sheave_friction_n", 0.0)),
            structural_compliance_mm_per_n=struct_tuple,
            rope_stiffness_n=rope_ea_opt,
        )
        return attached if refined is None else _attach_model(refined)

    options = dict(use_noise_mean=use_noise_mean,
                   home_offset_prior_sigma_mm=home_offset_prior_sigma_mm,
                   spring_k_multiplier=spring_k_multiplier,
                   sheave_friction_n=sheave_friction_n,
                   structural_compliance_mm_per_n=struct_tuple,
                   rope_stiffness_n=rope_ea_opt)
    rigid = _fit_points(dataset, initial_anchors, fit_home_offsets=False,
                        extra_initial_anchors=extra_initial_anchors, **options)
    if not fit_home_offsets:
        return _maybe_varpro(rigid)
    from autocal.pose_planning import pose_information
    num_offsets = int(dataset["num_anchors"]) - int(dataset["dimensions"])
    lengths = dataset_line_lengths(dataset, use_noise_mean=use_noise_mean)["lengths_mm"]
    stretch = dataset_stretch(
        dataset,
        spring_k_multiplier=spring_k_multiplier,
        sheave_friction_n=sheave_friction_n,
        structural_compliance_mm_per_n=struct_tuple,
        rope_stiffness_n=rope_ea_opt,
    )
    swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), int(dataset["num_anchors"]))
    info = pose_information(rigid["anchors"], lengths, machine_type=str(dataset["machine_type"]), sigma_mm=rigid["robust_scale_mm"],
                            stretch=stretch, swivel=swivel)
    info[-num_offsets:, -num_offsets:] += np.eye(num_offsets) / home_offset_prior_sigma_mm ** 2
    offset_std = np.sqrt(np.diag(np.linalg.pinv(info))[-num_offsets:])
    if np.any(offset_std > 0.5 * home_offset_prior_sigma_mm):
        return _maybe_varpro({**rigid, "home_offsets_skipped": "undetermined"})
    fit = _fit_points(dataset, initial_anchors, fit_home_offsets=True,
                      extra_initial_anchors=[*extra_initial_anchors, rigid["anchors"]], **options)
    if np.any(np.abs(fit["home_offsets_mm"][-num_offsets:]) > 2.0 * home_offset_prior_sigma_mm):
        return _maybe_varpro({**rigid, "home_offsets_skipped": "implausible"})
    if _at_far_bound(fit["anchors"], dataset) and not _at_far_bound(rigid["anchors"], dataset):
        return _maybe_varpro({**rigid, "home_offsets_skipped": "anchor at bound"})
    return _maybe_varpro({**fit, "home_offsets_skipped": None})


def _at_far_bound(anchors: np.ndarray, dataset: dict) -> bool:
    """An anchor coordinate on a workspace-sized bound, which no measurement put there."""
    machine_type, num_anchors, dimensions = str(dataset["machine_type"]), int(dataset["num_anchors"]), int(dataset["dimensions"])
    lower, upper = get_anchor_opt_bounds(machine_type, num_anchors, dimensions)
    vector = anchors_matrix_to_opt_vec(np.asarray(anchors, dtype=float), machine_type)
    # Near-zero bounds only fix the layout's sign convention.
    far = lambda bound: np.abs(bound) > 100.0
    return bool(np.any(far(lower) & (vector - lower < 1.0)) or np.any(far(upper) & (upper - vector < 1.0)))


def _fit_points(
    dataset: dict,
    initial_anchors: np.ndarray,
    *,
    fit_home_offsets: bool,
    home_offset_prior_sigma_mm: float,
    use_noise_mean: bool,
    extra_initial_anchors: Sequence[np.ndarray],
    spool=None,
    spring_k_multiplier: float = 1.0,
    sheave_friction_n: float = 0.0,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
) -> Dict[str, object]:
    """Fit anchors, and optionally home length offsets, to all points of a sweep dataset.

    `spool` (spool_fit.SpoolTerms) adds spool parameters that regenerate every length
    from the recorded motor angles, with their own Gaussian priors.

    A soft-L1 pass sets the residual scale. A bounded arctan pass at three times that
    scale follows, so no bad point can pull harder than a fixed amount. Points whose
    misfit then exceeds `REJECT_SCALES` scales are dropped and the fit is repeated,
    which removes a line pushed aside for a few points as well as isolated glitches.
    Offsets carry a Gaussian prior of `home_offset_prior_sigma_mm`, which keeps them
    near zero when the poses cannot tell an offset from an anchor move.
    """
    machine_type = str(dataset["machine_type"])
    num_anchors, dimensions = int(dataset["num_anchors"]), int(dataset["dimensions"])
    lengths = dataset_line_lengths(dataset, use_noise_mean=use_noise_mean)["lengths_mm"]
    if not lengths.size or not np.all(np.sum(np.isfinite(lengths), axis=1) >= dimensions + 1):
        raise ValueError("Point fit requires finite measurements on at least one point")
    stretch = dataset_stretch(
        dataset,
        spring_k_multiplier=spring_k_multiplier,
        structural_compliance_mm_per_n=structural_compliance_mm_per_n,
        rope_stiffness_n=rope_stiffness_n,
    )
    swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), num_anchors)
    num_offsets = num_anchors - dimensions if fit_home_offsets else 0
    offset_lines = list(range(num_anchors - num_offsets, num_anchors))
    num_spool = 0 if spool is None else spool.start.size
    num_prior = num_offsets + (0 if spool is None else spool.num_prior)

    home_strain = _home_strain(dataset, spring_k_multiplier=spring_k_multiplier) if (fit_home_offsets and stretch is None) else None

    num_anchor_params = get_anchor_opt_bounds(machine_type, num_anchors, dimensions)[0].size
    spool_idx = num_anchor_params + num_offsets

    def unpack(x: np.ndarray):
        anchors = anchor_opt_vec_to_matrix(x[:num_anchor_params], machine_type, num_anchors, dimensions)
        offsets = np.zeros(num_anchors)
        if home_strain is not None:
            strain, extra_length = home_strain
            offsets[:3] = strain * (home_line_lengths(anchors[:3], swivel=None) + extra_length)
        offsets[offset_lines] = x[num_anchor_params:spool_idx]
        return anchors, offsets

    def residuals(x: np.ndarray, prior_scale: float, correct_stretch: bool = True, kept=None) -> np.ndarray:
        anchors, offsets = unpack(x)
        spool_x = x[spool_idx:]
        raw_used = lengths if spool is None else spool.lengths(spool_x)
        used = raw_used if kept is None else np.where(kept[:, None], raw_used, np.nan)
        eff_stretch = None
        if correct_stretch and stretch is not None:
            eff_stretch = with_sheave_friction(stretch, sheave_friction_n)
        offset_prior_weight = prior_scale / home_offset_prior_sigma_mm
        return np.concatenate([
            consistency_residuals(
                anchors, used, offsets,
                stretch=eff_stretch,
                swivel=swivel,
            ).ravel(),
            offsets[offset_lines] * offset_prior_weight,
            *([] if spool is None else [spool.prior(spool_x)]),
        ])

    def point_misfit(x: np.ndarray) -> np.ndarray:
        return np.linalg.norm(residuals(x, 0.0)[: lengths.size].reshape(lengths.shape), axis=1)

    # The same anchor bounds as the ellipse fit: they exclude mirrored layouts that
    # fit a small set of sweeps equally well.
    anchor_lb, anchor_ub = get_anchor_opt_bounds(machine_type, num_anchors, dimensions)
    spool_lb, spool_ub = (np.zeros(0), np.zeros(0)) if spool is None else (spool.lower, spool.upper)
    bounds = (np.concatenate([anchor_lb, np.full(num_offsets, -np.inf), spool_lb]),
              np.concatenate([anchor_ub, np.full(num_offsets, np.inf), spool_ub]))

    def solve(start_anchors: np.ndarray):
        anchor_start = ((anchor_lb + anchor_ub) / 2.0 if start_anchors is None else
                        anchors_matrix_to_opt_vec(np.asarray(start_anchors, dtype=float), machine_type))
        start = np.concatenate([
            np.clip(anchor_start, anchor_lb, anchor_ub),
            np.zeros(num_offsets),
            *([] if spool is None else [np.clip(spool.start, spool_lb, spool_ub)]),
        ])
        x_scale = np.concatenate([np.full(num_anchor_params, 100.0), np.ones(num_offsets),
                                  *([] if spool is None else [spool.x_scale])])
        if stretch is not None:
            # Far trial geometries can have singular static force systems. First
            # solve the well-behaved rigid problem, then refine its nearby fit.
            rigid = least_squares(residuals, start,
                args=(_MIN_SCALE_MM, False),
                bounds=bounds, x_scale=x_scale, loss=robust_loss("soft_l1", num_prior), f_scale=1.0)
            start = rigid.x
        first = least_squares(residuals, start, args=(_MIN_SCALE_MM,),
                              bounds=bounds, x_scale=x_scale, loss=robust_loss("soft_l1", num_prior), f_scale=1.0)
        kept = np.ones(len(lengths), dtype=bool)
        fit = first
        for _ in range(_REJECT_ROUNDS):
            # Bad points drag the previous fit and inflate every residual, so
            # measure the scale on the kept points of the latest fit.
            line_residuals = fit.fun[: lengths.size].reshape(lengths.shape)[kept][np.isfinite(lengths[kept])]
            scale = max(1.4826 * float(np.median(np.abs(line_residuals - np.median(line_residuals)))), _MIN_SCALE_MM)
            fit = least_squares(residuals, fit.x, args=(scale, True, kept),
                                bounds=bounds, x_scale=x_scale, loss=robust_loss("arctan", num_prior), f_scale=3.0 * scale)
            within = point_misfit(fit.x) <= REJECT_SCALES * scale
            # Too few points left means the fit, not the data, is bad.
            if np.array_equal(within, kept) or within.mean() < 0.5:
                break
            kept = within
        return fit, scale, kept

    solutions = [solve(start) for start in [initial_anchors, *extra_initial_anchors]]
    # Starts can estimate different scales. Compare them with one common arctan
    scale = min(solution[1] for solution in solutions)
    # objective, rather than rewarding a solution for choosing a smaller scale or
    # rejecting more points.
    def common_cost(solution):
        values = residuals(solution[0].x, scale)
        return float(np.sum(robust_loss("arctan", num_prior)((values / (3.0 * scale)) ** 2)[0]))
    converged = [solution for solution in solutions if solution[0].success]
    best, _, kept = min(converged or solutions, key=common_cost)
    anchors, offsets = unpack(best.x)
    per_point = point_misfit(best.x)
    return {
        "anchors": anchors,
        "spool_x": best.x[spool_idx:],
        "home_offsets_mm": offsets,
        "sheave_friction_n": float(sheave_friction_n) if stretch is not None else 0.0,
        "rms_mm": float(np.sqrt(np.mean(per_point[kept] ** 2))),
        "robust_scale_mm": float(scale),
        "point_residuals_mm": per_point,
        "rejected_points": np.flatnonzero(~kept),
        "num_points": int(lengths.shape[0]),
        "fit_home_offsets": bool(fit_home_offsets),
        "home_offsets_skipped": None,
        "stretch_corrected": stretch is not None,
        "success": bool(best.success),
        "status": int(best.status),
        "message": str(best.message),
    }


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
