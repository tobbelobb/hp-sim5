"""Line stiffness / compliance estimation from fixed-pose force-step probes.

At the end of a sweep pass, all held lines (fixed + drive + forbidden-force) stay
in position mode while the sensor motor steps its commanded force by dF (and any
other force-mode lines keep constant force, dT = 0). With per-axis compliance
    c_i = (U_i * d_i + Y_i) / (EA_cfg * U_i^2 * N_i),
and scaled compliance factor k = EA_cfg / EA_true, each held line obeys
    u_h . dp = -dm_h - k * c_h * dT_h  =>  dT_h = -(1 / (k * c_h)) * (u_h . dp + dm_h).
Substituting into static equilibrium (sum_h u_h * dT_h + u_s * dF = 0) yields the
exact d x d elastic compatibility system (valid for both determinate and redundant
held lines):
    K_sys @ dp = k * dF * u_s - sum_h (1 / c_h) * dm_h * u_h,
    K_sys = sum_h (1 / c_h) * (u_h u_h^T),
so dp = P + k * Q is strictly affine in k, and the sensor's unstretched material
length change satisfies
    dm_s_rest = -u_s . dp - k * c_s * dF = a + k * b.
Collecting (a, b, dm_s_rest) across well-conditioned probe steps gives a robust
least-squares estimate of k and the measured axial stiffness EA_meas = EA_cfg / k.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Literal, Optional, Sequence, Tuple

import numpy as np

from autocal.compliance_sysid import fit_step_transient, is_antiphase_delta
from autocal.dataset_roles import has_compliance_probes
from autocal.flex import FlexModel, replay_spool_material
from autocal.spool_replay import ProbeSpoolReplay, spool_model_key
from autocal.swivel_pulley import home_line_lengths, line_geometry, swivel_geometry_from_m669

_MIN_PLAUSIBLE_K = 0.2
_MAX_PLAUSIBLE_K = 5.0
_MIN_FORCE_STEP_N = 0.05
_MAX_STIFFNESS_COND = 1e4
_MIN_STEP_SENSITIVITY_MM = 1e-3
_MIN_SINGLE_STEP_SENSITIVITY_MM = 0.05
_MAX_RELATIVE_K_STD = 0.35

ADAPTIVE_MIN_STEPS = 8
ADAPTIVE_MIN_EFFECTIVE_STEPS = 6.0
ADAPTIVE_MIN_PROBED_SWEEPS = 2
ADAPTIVE_TARGET_SENSORS = 3
ADAPTIVE_MAX_RELATIVE_K_STD = 0.05
ADAPTIVE_MAX_MEDIAN_GAP = 0.10
_INLIER_WEIGHT_THRESHOLD = 0.5


def _line_description(dataset: dict) -> Optional[Tuple[float, np.ndarray, np.ndarray, np.ndarray]]:
    config = dataset.get("config") or {}
    m666 = config.get("m666_before_data_collection") or {}
    num_anchors = int(dataset.get("num_anchors", 0))
    if num_anchors <= 0:
        return None
    try:
        stiffness = float(m666["S"])
        strands = np.broadcast_to(np.asarray(m666.get("N", 1.0), dtype=float), (num_anchors,)).copy()
        advantage = np.broadcast_to(np.asarray(m666.get("U", 1.0), dtype=float), (num_anchors,)).copy()
        extra = np.broadcast_to(np.asarray(m666.get("Y", 0.0), dtype=float), (num_anchors,)).copy()
    except (KeyError, TypeError, ValueError):
        return None
    if (
        not np.isfinite(stiffness)
        or stiffness <= 0.0
        or not np.all(np.isfinite(strands) & (strands > 0.0))
        or not np.all(np.isfinite(advantage) & (advantage > 0.0))
        or not np.all(np.isfinite(extra) & (extra >= 0.0))
    ):
        return None
    return stiffness, strands, advantage, extra


def _structural_compliance_array(dataset: dict, num_anchors: int) -> np.ndarray:
    """Configured per-axis L3 series structural compliance (mm/N), defaulting to zeros."""
    config = dataset.get("config") or {}
    m666 = config.get("m666_before_data_collection") or {}
    raw = m666.get("structural_compliance")
    if raw is None:
        return np.zeros(num_anchors, dtype=float)
    arr = np.broadcast_to(np.asarray(raw, dtype=float), (num_anchors,)).copy()
    if not np.all(np.isfinite(arr) & (arr >= 0.0)):
        raise ValueError("structural_compliance in m666_before_data_collection must be finite and >= 0")
    return arr


def _default_forbidden_anchors(machine_type: str, num_anchors: int) -> List[int]:
    if machine_type in ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced") and num_anchors >= 4:
        return [num_anchors - 1]
    return []


def _cogging_period_deg(dataset: dict, probe: dict, sensor: int) -> float:
    positioning = probe.get("antiphase_positioning")
    if isinstance(positioning, dict):
        period = positioning.get("period_deg")
        if isinstance(period, (int, float)) and np.isfinite(period) and float(period) > 0.0:
            return float(period)
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    j_raw = m666.get("J", 200.0)
    if isinstance(j_raw, (list, tuple)) and sensor < len(j_raw):
        steps = float(j_raw[sensor])
    else:
        try:
            steps = float(j_raw)
        except (TypeError, ValueError):
            steps = 200.0
    if not np.isfinite(steps) or steps < 8.0:
        steps = 200.0
    return 1440.0 / steps


def _probe_rows(dataset: dict):
    config = dataset.get("config") or {}
    mm_raw = config.get("mm_per_degree")
    num_anchors = int(dataset.get("num_anchors", 0))
    machine_type = str(dataset.get("machine_type", ""))
    if mm_raw is None or len(mm_raw) != num_anchors:
        return
    mm_per_deg = np.asarray(mm_raw, dtype=float)
    if not np.all(np.isfinite(mm_per_deg) & (mm_per_deg != 0.0)):
        return
    default_forbidden = _default_forbidden_anchors(machine_type, num_anchors)
    for sweep_idx, sweep in enumerate(dataset.get("sweeps", [])):
        probes = (sweep.get("metadata") or {}).get("compliance_probes") or []
        for probe_idx, probe in enumerate(probes):
            if not isinstance(probe, dict):
                continue
            levels = probe.get("levels") or []
            if len(levels) < 2:
                continue
            try:
                lengths = np.array(
                    [np.asarray(level["mu_deg"], dtype=float) * mm_per_deg for level in levels],
                    dtype=float,
                )
                forces = np.array([float(level["force_n"]) for level in levels], dtype=float)
            except (KeyError, TypeError, ValueError):
                continue
            if lengths.ndim != 2 or lengths.shape[1] != num_anchors:
                continue
            if not (np.all(np.isfinite(lengths)) and np.all(np.isfinite(forces))):
                continue
            sensor = int(probe["sensor_anchor"])
            recorded_held = probe.get("held_anchors")
            if isinstance(recorded_held, list) and recorded_held:
                held = sorted({int(a) for a in recorded_held if 0 <= int(a) < num_anchors and int(a) != sensor})
            else:
                held = sorted(
                    a for a in (
                        {int(a) for a in sweep["fixed_anchors"]}
                        | {int(probe["drive_anchor"])}
                        | set(default_forbidden)
                    )
                    if 0 <= a < num_anchors and a != sensor
                )
            yield (
                sweep_idx,
                probe_idx,
                int(probe.get("direction", 0)),
                probe.get("pair_id"),
                probe.get("phase_role"),
                bool(probe.get("antiphase_verified", False)),
                probe.get("phase_levels"),
                sensor,
                held,
                forces,
                lengths,
                levels,
                mm_per_deg,
                _cogging_period_deg(dataset, probe, sensor),
            )


def _position_at_lengths(
    anchors: np.ndarray,
    length_delta_mm: np.ndarray,
    home_offsets_mm: np.ndarray,
    *,
    swivel: Optional[dict] = None,
) -> np.ndarray:
    """Solve effector position from one point's length deltas."""
    anchors = np.asarray(anchors, dtype=float)
    dims = anchors.shape[1]
    absolute = home_line_lengths(anchors, swivel=swivel) + np.asarray(home_offsets_mm, dtype=float) + length_delta_mm
    pos = np.zeros((1, dims), dtype=float)
    damping = 1e-9 * np.eye(dims)
    for _ in range(25):
        dist, dir_to_anchor = line_geometry(anchors, pos, swivel=swivel)
        direction = -dir_to_anchor[0]
        misfit = dist[0] - absolute
        normal = direction.T @ direction + damping
        grad = direction.T @ misfit
        pos = pos - np.linalg.solve(normal, grad)[None, :]
    return pos[0]


def _step_model_inputs(
    anchors: np.ndarray,
    position: np.ndarray,
    sensor: int,
    held: Sequence[int],
    d_lengths: np.ndarray,
    stiffness: float,
    strands: np.ndarray,
    advantage: np.ndarray,
    extra: np.ndarray,
    *,
    swivel: Optional[dict] = None,
    structural_compliance: Optional[np.ndarray] = None,
) -> Optional[Tuple[np.ndarray, List[int], np.ndarray, np.ndarray, np.ndarray]]:
    """Build separate rope (`c_rope`) and structural (`c_struct`) compliance inputs for one probe step.

    `d_lengths` is the step's rest-material increment on every axis (`ProbeMaterial`), not raw
    encoder motion: this function converts nothing.
    """
    dims = anchors.shape[1]
    held_idx = list(held)
    if len(held_idx) < dims or sensor in held_idx:
        return None
    dist, dir_to_anchor = line_geometry(anchors, position[None, :], swivel=swivel)
    distance = dist[0]
    unit = dir_to_anchor[0]  # (N, D) unit vectors from effector toward anchor/exit
    c_rope = (advantage * distance + extra) / (stiffness * (advantage ** 2) * strands)
    if structural_compliance is None:
        c_struct = np.zeros_like(c_rope, dtype=float)
    else:
        c_struct = np.asarray(structural_compliance, dtype=float)
        if c_struct.shape != c_rope.shape:
            return None
    if not (np.all(np.isfinite(c_rope) & (c_rope > 0.0)) and np.all(np.isfinite(c_struct) & (c_struct >= 0.0))):
        return None

    dm_held = np.asarray(d_lengths[held_idx], dtype=float)
    return unit, held_idx, c_rope, c_struct, dm_held


def _evaluate_step_compatibility(
    unit: np.ndarray,
    sensor: int,
    held_idx: Sequence[int],
    d_force: float,
    dm_held: np.ndarray,
    c_rope: np.ndarray,
    c_struct: np.ndarray,
    k_rope: float = 1.0,
) -> Optional[Tuple[float, float]]:
    """Evaluate exact elastic compatibility `(pred_dm_s, d_pred_dk_rope)` under `c_total = k_rope * c_rope + c_struct`.

    `k_rope` scales ONLY rope compliance `c_rope`, leaving L3 structural compliance `c_struct`
    strictly invariant. When `c_struct == 0`, `pred_dm_s(k_rope)` is strictly linear in `k_rope`.
    """
    c_total = float(k_rope) * c_rope + c_struct
    if not np.all(np.isfinite(c_total) & (c_total > 0.0)):
        return None
    inv_c_held = 1.0 / c_total[list(held_idx)]
    u_held = unit[list(held_idx)]  # (H, D)
    k_sys = (u_held.T * inv_c_held[None, :]) @ u_held
    eigs = np.linalg.eigvalsh(k_sys)
    if not np.all(np.isfinite(eigs)) or eigs[0] <= 0.0 or (eigs[-1] / eigs[0]) > _MAX_STIFFNESS_COND:
        return None
    rhs = d_force * unit[sensor] - (u_held.T @ (inv_c_held * dm_held))
    try:
        dp = np.linalg.solve(k_sys, rhs)
        # Exact derivative w.r.t. k_rope holding c_struct fixed:
        #   d(K_sys)/dk * dp + K_sys * d(dp)/dk + d/dk(sum_h dm_h/c_h u_h) = 0
        #   => K_sys * d(dp)/dk = sum_h (c_rope_h / c_h) * dT_h * u_h, where dT_h = (u_h.dp + dm_h) / c_h.
        dt_held = (u_held @ dp + dm_held) * inv_c_held
        rhs_dk = u_held.T @ ((c_rope[list(held_idx)] * inv_c_held) * dt_held)
        d_dp_dk = np.linalg.solve(k_sys, rhs_dk)
    except np.linalg.LinAlgError:
        return None
    pred = float(-unit[sensor] @ dp - c_total[sensor] * d_force)
    b_rope = float(-unit[sensor] @ d_dp_dk - c_rope[sensor] * d_force)
    if not (np.isfinite(pred) and np.isfinite(b_rope)):
        return None
    return pred, b_rope


def _step_terms(
    anchors: np.ndarray,
    position: np.ndarray,
    sensor: int,
    held: Sequence[int],
    d_force: float,
    d_lengths: np.ndarray,
    stiffness: float,
    strands: np.ndarray,
    advantage: np.ndarray,
    extra: np.ndarray,
    *,
    swivel: Optional[dict] = None,
    structural_compliance: Optional[np.ndarray] = None,
) -> Optional[Tuple[float, float]]:
    """Compute linearized `(a, b_rope)` at `k_rope = 1` in `dm_s_rest ~= a + k_rope * b_rope`.

    Uses exact elastic compatibility across all held lines (`c_h = k_rope * c_rope_h + c_struct_h`),
    keeping configured L3 series structural compliance `c_struct` fixed in `a` while `b_rope`
    is strictly the sensitivity to rope compliance `c_rope` (never scaling `c_struct`).
    """
    inputs = _step_model_inputs(
        anchors, position, sensor, held, d_lengths, stiffness, strands, advantage, extra,
        swivel=swivel, structural_compliance=structural_compliance,
    )
    if inputs is None:
        return None
    unit, held_idx, c_rope, c_struct, dm_held = inputs
    evaluated = _evaluate_step_compatibility(unit, sensor, held_idx, d_force, dm_held, c_rope, c_struct, k_rope=1.0)
    if evaluated is None:
        return None
    pred_1, b_rope = evaluated
    a = float(pred_1 - b_rope)
    if not (np.isfinite(a) and np.isfinite(b_rope)) or abs(b_rope) < _MIN_STEP_SENSITIVITY_MM:
        return None
    return a, b_rope


def _default_level_pairs(forces: np.ndarray) -> List[Tuple[int, int]]:
    """Step pairs from level 0 to every higher force level (skipping return-to-base repeats)."""
    pairs: List[Tuple[int, int]] = []
    f0 = float(forces[0])
    for j in range(1, len(forces)):
        if abs(float(forces[j]) - f0) >= _MIN_FORCE_STEP_N:
            pairs.append((0, j))
    return pairs


def _branch_level_pairs(forces: np.ndarray, branch: str) -> List[Tuple[int, int]]:
    if branch == "unloading":
        return [(i, i + 1) for i in range(len(forces) - 1) if forces[i] - forces[i + 1] >= _MIN_FORCE_STEP_N]
    pairs = []
    for i, j in _default_level_pairs(forces):
        if forces[j] - forces[j - 1] < _MIN_FORCE_STEP_N:
            break
        pairs.append((i, j))
    return pairs


def _resolved_shortening(levels, lengths, sensor, mm_per_degree):
    """Compare successive sensor motions with the quadrature endpoint spread."""
    spread = []
    for level in levels:
        sigma = level.get("sigma_deg")
        if sigma is None:
            spread.append(0.)  # Older probes recorded only the settled mean.
        else:
            values = np.asarray(sigma, dtype=float)
            value = values[sensor] if values.shape == (lengths.shape[1],) else np.nan
            spread.append(value if value >= 0 else np.nan)
    noise = np.asarray(spread) * abs(mm_per_degree[sensor])
    return -np.diff(lengths[:, sensor]) > np.hypot(noise[:-1], noise[1:])


def _probe_material_lengths(lengths, forces, sensor, model):
    """Sensor rest length over one probe cycle whose earlier drum history is unknown (levels only).

    Kept for historical research runners; estimators use `ProbeMaterial`, which also replays the
    held axes and the settle-trace samples.
    """
    sensor_lengths = np.asarray(lengths, dtype=float)
    levels = np.asarray(forces, dtype=float)
    motion = np.full((sensor_lengths.size, sensor + 1), np.nan)
    motion[:, sensor] = sensor_lengths
    winding = np.full_like(motion, np.nan)
    winding[0, sensor] = levels[0]
    winding[1:, sensor] = (levels[:-1] + levels[1:]) / 2
    replay = replay_spool_material(model, motion, winding, np.arange(1, sensor_lengths.size + 1),
                                   force_station="direction_force", start="unknown")
    return replay.material_mm[:, sensor].tolist(), replay.unknown_payout_mm[:, sensor].tolist()


def _trace_samples(level: dict, mm_per_deg: np.ndarray) -> Optional[np.ndarray]:
    """`(S, N)` encoder lengths of a level's settle-trace samples, or None."""
    trace = level.get("trace")
    if not isinstance(trace, dict):
        return None
    angles = trace.get("angles_deg")
    try:
        ang = np.asarray(angles, dtype=float)
    except (TypeError, ValueError):
        return None
    if ang.ndim != 2 or ang.shape[0] < 1 or ang.shape[1] != len(mm_per_deg) or not np.all(np.isfinite(ang)):
        return None
    return ang * np.asarray(mm_per_deg, dtype=float)


@dataclass(frozen=True)
class ProbeCoordinates:
    """Rest-material coordinates of one compliance probe, every axis, at one model's EA.

    Estimators take increments by subtracting coordinates at the endpoints they select, so every
    level pair and every transient sees one history.

    - `material_mm`: `(L, N)` rest material at each level (mm, positive outwards, up to a per-axis
      constant).
    - `unknown_payout_mm`: `(L, N)` cumulative encoder payout into storage of unknown winding
      tension, converted 1:1 (zero when traced).
    - `traced`: levels placed in the collection's spool trace, so the coordinates are the sweep fit's.
    - `transients`: per level `m` with a settle trace, `(start, samples, end)` material: `(N,)` at
      level `m - 1`, `(S, N)` at each sample, `(N,)` at level `m`, all from one replay.
    """

    material_mm: np.ndarray
    unknown_payout_mm: np.ndarray
    traced: bool
    transients: Dict[int, Tuple[np.ndarray, np.ndarray, np.ndarray]]


def _probe_local_replay(forces, lengths, levels, mm_per_deg, model: FlexModel):
    """One replay of a probe's whole cycle, all axes, from an unknown start (the untraced fallback).

    Rows are the levels with each level's settle-trace samples before it, so reversals inside a
    transient are replayed. Untraced probes record no held-line tension, so every axis winds at the
    interval's mean commanded sensor direction force; against a held line's own force `F_h`, wind-in
    errs by `|rho(F) - rho(F_h)|` of its travel. Payout into storage older than the probe is unknown
    and converted 1:1. Returns `(level material, level unknown, {m: (row slice of samples)}, replay)`.
    """
    forces = np.asarray(forces, dtype=float)
    rows, winding, level_rows, sample_rows = [lengths[0]], [forces[0]], [0], {}
    for m in range(1, len(levels)):
        interval = 0.5 * (forces[m - 1] + forces[m])
        samples = _trace_samples(levels[m], mm_per_deg)
        if samples is not None:
            sample_rows[m] = slice(len(rows), len(rows) + samples.shape[0])
            rows.extend(samples)
            winding.extend([interval] * samples.shape[0])
        level_rows.append(len(rows))
        rows.append(lengths[m])
        winding.append(interval)
    motion = np.asarray(rows, dtype=float)
    tensions = np.repeat(np.asarray(winding, dtype=float)[:, None], motion.shape[1], axis=1)
    replay = replay_spool_material(model, motion, tensions, np.arange(1, motion.shape[0] + 1),
                                   force_station="direction_force", start="unknown")
    return level_rows, sample_rows, replay


class ProbeMaterial:
    """The one source of compliance-probe material coordinates (S5/S6, A14).

    Traced probes take the shared spool-trace replay the sweep fit uses (`ProbeSpoolReplay`); their
    settle samples too, when the collector recorded each sample's read. Untraced probes replay their
    own cycle once, all axes and settle samples together, from an unknown start. Without drum
    storage, material is the encoder length. Results are cached per probe and model EA.
    """

    def __init__(self, dataset: dict, *, anchors=None, home_offsets_mm=None):
        self.traced = ProbeSpoolReplay(dataset, anchors=anchors, home_offsets_mm=home_offsets_mm)
        self._cache: Dict[tuple, ProbeCoordinates] = {}

    def coordinates(self, model: FlexModel, row) -> ProbeCoordinates:
        sweep_idx, probe_idx = row[0], row[1]
        forces, lengths, levels, mm_per_deg = row[9], row[10], row[11], row[12]
        lengths = np.asarray(lengths, dtype=float)
        key = (sweep_idx, probe_idx, spool_model_key(model, lengths.shape[1]))
        if key in self._cache:
            return self._cache[key]
        traced = (sweep_idx, probe_idx) in self.traced.keys
        if not model.has_spool_physics:
            transients = {}
            for m in range(1, len(levels)):
                samples = _trace_samples(levels[m], mm_per_deg)
                if samples is not None:
                    transients[m] = (lengths[m - 1], samples, lengths[m])
            coords = ProbeCoordinates(lengths, np.zeros_like(lengths), traced, transients)
        else:
            level_rows, sample_rows, local = _probe_local_replay(forces, lengths, levels, mm_per_deg, model)
            local_transients = {m: (local.material_mm[level_rows[m - 1]], local.material_mm[rows],
                                    local.material_mm[level_rows[m]]) for m, rows in sample_rows.items()}
            if traced:
                replay = self.traced.replays(model)[(sweep_idx, probe_idx)]
                material = lengths + replay.correction_mm
                transients = dict(local_transients)
                for m, sample in self.traced.sample_replays(model).get((sweep_idx, probe_idx), {}).items():
                    samples = _trace_samples(levels[m], mm_per_deg)
                    if samples is not None and samples.shape[0] == sample.length_mm.shape[0]:
                        transients[m] = (material[m - 1], samples + sample.correction_mm, material[m])
                coords = ProbeCoordinates(material, np.zeros_like(lengths), True, transients)
            else:
                coords = ProbeCoordinates(local.material_mm[level_rows], local.unknown_payout_mm[level_rows],
                                          False, local_transients)
        self._cache[key] = coords
        return coords


def _extract_adjacent_transients(
    levels: Sequence[dict],
    forces: np.ndarray,
    lengths: np.ndarray,
    mm_per_deg: np.ndarray,
    sensor: int,
    held: Sequence[int],
    anchors_arr: np.ndarray,
    offsets: np.ndarray,
    stiffness: float,
    strands: np.ndarray,
    advantage: np.ndarray,
    extra: np.ndarray,
    *,
    coordinates: ProbeCoordinates,
    swivel: Optional[dict] = None,
    structural_compliance: Optional[np.ndarray] = None,
) -> Dict[int, Dict[str, object]]:
    """Run SLS transient identification on each adjacent level transition with a trace.

    Every trace sample takes its rest material from `coordinates.transients` (the same replay as the
    transition's endpoints), so reversals and crossings into storage of another winding density
    during settling are replayed rather than scaled by one effective density.
    """
    results: Dict[int, Dict[str, object]] = {}
    for m in range(1, len(levels)):
        if m not in coordinates.transients:
            continue
        trace = levels[m].get("trace")
        t_ms = trace.get("t_ms") if isinstance(trace, dict) else None
        angles_deg = trace.get("angles_deg") if isinstance(trace, dict) else None
        if not isinstance(t_ms, list) or not isinstance(angles_deg, list) or len(t_ms) != len(angles_deg) or len(t_ms) < 2:
            continue
        d_force = float(forces[m] - forces[m - 1])
        if abs(d_force) < _MIN_FORCE_STEP_N:
            continue
        try:
            t_s = np.asarray(t_ms, dtype=float) / 1000.0
            ang = np.asarray(angles_deg, dtype=float)
        except (TypeError, ValueError):
            continue
        if ang.ndim != 2 or ang.shape[1] != len(mm_per_deg):
            continue
        start, samples, end = coordinates.transients[m]
        position = _position_at_lengths(anchors_arr, lengths[m - 1], offsets, swivel=swivel)
        terms = _step_terms(
            anchors_arr, position, sensor, held, d_force, end - start,
            stiffness, strands, advantage, extra,
            swivel=swivel, structural_compliance=structural_compliance,
        )
        if terms is None:
            continue
        a_m, b_m = terms
        dm_set_m = float(end[sensor] - start[sensor])
        k_set_m = float((dm_set_m - a_m) / b_m)
        deg_delta = ang[:, sensor] - float(ang[0, sensor])
        dm_trace_mm = samples[:, sensor] - float(samples[0, sensor])
        k_trace = (dm_trace_mm - a_m) / b_m
        fit = fit_step_transient(
            t_s,
            k_trace,
            d_force=d_force,
            k_settled=k_set_m,
            sensor_delta_deg=deg_delta,
        )
        elastic_frac = float(fit["elastic_fraction"])
        creep_frac = 1.0 - elastic_frac
        creep_mm = float(creep_frac * (dm_set_m - a_m))
        creep_deg = float(creep_frac * (float(levels[m]["mu_deg"][sensor]) - float(levels[m - 1]["mu_deg"][sensor])))
        results[m] = {
            "fit": fit,
            "a": a_m,
            "b": b_m,
            "d_force": d_force,
            "creep_mm": creep_mm,
            "creep_deg": creep_deg,
            "elastic_fraction": elastic_frac,
        }
    return results


def _continuation_loading_pairs(forces: np.ndarray) -> List[Tuple[int, int]]:
    """Same-direction loading steps after the first loading step (free of baseline reversal)."""
    pairs: List[Tuple[int, int]] = []
    for m in range(1, len(forces)):
        if forces[m] - forces[m - 1] < _MIN_FORCE_STEP_N:
            break
        if m >= 2:
            pairs.append((m - 1, m))
    return pairs


_MATERIAL_EA_RTOL = 1e-9
_MATERIAL_EA_MAX_ITERATIONS = 20
MATERIAL_EA_NOT_CONVERGED = "material_ea_not_converged"


def material_ea_converged(result: Optional[Dict[str, object]]) -> bool:
    """Whether a probe estimate's material was replayed at the EA it returns (part of acceptance).

    A result whose fixed point did not converge is internally inconsistent: it is kept for
    diagnostics but must not drive parameter updates, firmware export or adaptive-probing stops.
    """
    return isinstance(result, dict) and result.get("material_ea_converged", True) is True


def _material_ea_unconverged(result: Dict[str, object], iterations: int) -> Dict[str, object]:
    """Keep a non-converged estimate for debugging, but reject it for export."""
    out = {**result, "material_ea_iterations": iterations, "material_ea_converged": False}
    if "export_acceptable" in result:
        out.update(export_acceptable=False, identifiable=False, rejection_reason=MATERIAL_EA_NOT_CONVERGED,
                   fit_rejection_reason=result.get("rejection_reason"))
    return out


def estimate_compliance_scale(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    swivel: Optional[dict] = None,
    pairs: Optional[Sequence[Tuple[int, int]]] = None,
    branch: Optional[str] = None,
    estimator: str = "settled",
    use_transient_elastic: Optional[bool] = None,
) -> Optional[Dict[str, object]]:
    """Estimate compliance scale `k = EA_cfg / EA_true` from recorded compliance probes.

    Defaults to `estimator="settled"` (settled-endpoint slope). Pass `estimator="transient"`
    (or `use_transient_elastic=True`) to opt in to the experimental step-transient
    decomposition when `level["trace"]` time-series are present.

    Use the winding anchors frozen by the geometry fit for traced material.
    `anchors` and `home_offsets_mm` describe the probe's load geometry.

    Drum storage density depends on the rope EA being estimated (`rho = 1 / (1 + T / EA)`), so with
    drum storage the probe material is replayed at a candidate EA and the estimate is repeated at
    the EA it returns until the two agree to `_MATERIAL_EA_RTOL` (a fixed point). `material_ea_n` is
    the EA the returned material was replayed at; `material_ea_converged` says whether it agrees.
    A non-converged estimate is returned for diagnostics only (`material_ea_converged()`): it must
    not set the anchor fit's stiffness or end adaptive probing.

    Returns a diagnostics dict with `k_hat`, `stiffness_n` (`EA_cfg / k_hat`), `k_std`,
    cluster-robust between-cycle / between-sensor uncertainty, `num_steps`, and
    `source = "compliance_probe"`, or None if insufficient/implausible.
    """
    num_anchors = np.asarray(anchors).shape[0]
    m666_cfg = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    flex_model = FlexModel.from_m666(m666_cfg, num_axes=num_anchors)
    probe_material = ProbeMaterial(dataset, anchors=winding_anchors)
    kwargs = dict(swivel=swivel, pairs=pairs, branch=branch, estimator=estimator,
                  use_transient_elastic=use_transient_elastic)
    result = _estimate_compliance_scale_at(dataset, anchors, home_offsets_mm, flex_model, probe_material, **kwargs)
    if result is None or not flex_model.has_spool_physics:
        return None if result is None else {**result, "material_ea_iterations": 0, "material_ea_converged": True}
    material_ea = None
    for iteration in range(1, _MATERIAL_EA_MAX_ITERATIONS + 1):
        material_ea = float(result["stiffness_n"])
        candidate = _estimate_compliance_scale_at(dataset, anchors, home_offsets_mm,
                                                  flex_model.with_rope_stiffness(material_ea), probe_material, **kwargs)
        if candidate is None:
            return _material_ea_unconverged(result, iteration)
        result = candidate
        if abs(float(result["stiffness_n"]) - material_ea) <= _MATERIAL_EA_RTOL * material_ea:
            return {**result, "material_ea_iterations": iteration, "material_ea_converged": True}
    return _material_ea_unconverged(result, _MATERIAL_EA_MAX_ITERATIONS)


def _estimate_compliance_scale_at(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]],
    material_model: FlexModel,
    probe_material: "ProbeMaterial",
    *,
    swivel: Optional[dict] = None,
    pairs: Optional[Sequence[Tuple[int, int]]] = None,
    branch: Optional[str] = None,
    estimator: str = "settled",
    use_transient_elastic: Optional[bool] = None,
) -> Optional[Dict[str, object]]:
    """`estimate_compliance_scale` with probe material replayed at `material_model`'s EA."""
    est_mode = str(estimator or "settled").strip().lower()
    if est_mode not in ("settled", "transient", "continued"):
        raise ValueError(f"Unsupported compliance estimator {estimator!r}; expected 'settled', 'transient' or 'continued'")
    if use_transient_elastic is None:
        use_transient = est_mode == "transient"
    else:
        use_transient = bool(use_transient_elastic)
        est_mode = "transient" if use_transient else "settled"
    if est_mode == "continued" and branch == "unloading":
        raise ValueError("The continued compliance estimator requires the loading branch")
    desc = _line_description(dataset)
    if desc is None:
        return None
    stiffness, strands, advantage, extra = desc
    anchors_arr = np.asarray(anchors, dtype=float)
    num_anchors = anchors_arr.shape[0]
    if home_offsets_mm is None:
        offsets = np.zeros(num_anchors, dtype=float)
    else:
        offsets = np.asarray(home_offsets_mm, dtype=float)
    if swivel is None:
        m669 = (dataset.get("config") or {}).get("m669")
        swivel = swivel_geometry_from_m669(m669, num_anchors)
    structural_compliance = _structural_compliance_array(dataset, num_anchors)

    rows = list(_probe_rows(dataset))
    row_transients: List[Dict[int, Dict[str, object]]] = []
    companion_rev_ratios: List[float] = []
    for row in rows:
        (sweep_idx, probe_idx, _, _, phase_role, _, _, sensor, held, forces, lengths, levels, mm_per_deg, _) = row
        transients = (
            _extract_adjacent_transients(
                levels,
                forces,
                lengths,
                mm_per_deg,
                sensor,
                held,
                anchors_arr,
                offsets,
                stiffness,
                strands,
                advantage,
                extra,
                coordinates=probe_material.coordinates(material_model, row),
                swivel=swivel,
                structural_compliance=structural_compliance,
            )
            if use_transient and branch != "unloading"
            else {}
        )
        row_transients.append(transients)
        if phase_role == "antiphase" and 1 in transients and 2 in transients:
            tr1, tr2 = transients[1], transients[2]
            if (
                tr1["d_force"] > 0.0
                and tr2["d_force"] > 0.0
                and tr1["fit"]["has_trace"]
                and tr2["fit"]["has_trace"]
            ):
                k1, k2 = float(tr1["fit"]["k_el"]), float(tr2["fit"]["k_el"])
                if np.isfinite(k1) and np.isfinite(k2) and k1 > 0.0 and k2 > 0.0:
                    companion_rev_ratios.append(k1 / k2)

    friction_reversal_filtered = bool(
        pairs is None
        and branch != "unloading"
        and use_transient
        and len(companion_rev_ratios) >= 2
        and float(np.median(companion_rev_ratios)) < 0.85
    )

    observations: List[Tuple[float, float, float, int, int, Tuple[dict, ...]]] = []
    # Verified antiphase pairs are combined into a single cogging-cancelled observation
    # before Cauchy IRLS so IRLS weights matched pairs jointly rather than splitting them.
    pair_buckets = {}
    unknown_winding_payout_mm = 0.0
    fallback_unknown_payout_mm = 0.0
    num_traced_probes = 0
    num_transient_steps = 0
    has_struct_compliance = bool(np.any(structural_compliance > 0.0))
    for row, transients in zip(rows, row_transients):
        (
            sweep_idx,
            probe_idx,
            direction,
            pair_id,
            phase_role,
            antiphase_verified,
            phase_levels,
            sensor,
            held,
            forces,
            lengths,
            levels,
            mm_per_deg,
            period_deg,
        ) = row
        if pairs is not None:
            level_pairs = pairs
        elif est_mode == "continued":
            # The first pull may take up a static bearing difference. Require
            # two consecutive shortening motions at increasing commanded force.
            shortening = _resolved_shortening(levels, lengths, sensor, mm_per_deg)
            level_pairs = [(i, j) for i, j in _continuation_loading_pairs(forces)
                           if shortening[i - 1] and shortening[j - 1]]
        elif friction_reversal_filtered:
            cont = _continuation_loading_pairs(forces)
            level_pairs = cont if cont else (
                _branch_level_pairs(forces, branch) if branch is not None else _default_level_pairs(forces)
            )
        elif branch is not None:
            level_pairs = _branch_level_pairs(forces, branch)
        else:
            level_pairs = _default_level_pairs(forces)
        probe_steps = []
        coords = probe_material.coordinates(material_model, row)
        material = coords.material_mm
        if coords.traced:
            num_traced_probes += 1
        for i, j in level_pairs:
            if i >= len(forces) or j >= len(forces):
                continue
            d_force = float(forces[j] - forces[i])
            if abs(d_force) < _MIN_FORCE_STEP_N:
                continue
            position = _position_at_lengths(anchors_arr, lengths[i], offsets, swivel=swivel)
            step_inputs = _step_model_inputs(
                anchors_arr,
                position,
                sensor,
                held,
                material[j] - material[i],
                stiffness,
                strands,
                advantage,
                extra,
                swivel=swivel,
                structural_compliance=structural_compliance,
            )
            if step_inputs is None:
                continue
            unit_s, held_s, c_rope_s, c_struct_s, dm_held_s = step_inputs
            evaluated = _evaluate_step_compatibility(
                unit_s, sensor, held_s, d_force, dm_held_s, c_rope_s, c_struct_s, k_rope=1.0,
            )
            if evaluated is None:
                continue
            pred_1, b = evaluated
            a = float(pred_1 - b)
            if not (np.isfinite(a) and np.isfinite(b)) or abs(b) < _MIN_STEP_SENSITIVITY_MM:
                continue
            step_ctx = {
                "unit": unit_s,
                "sensor": sensor,
                "held_idx": held_s,
                "d_force": d_force,
                "dm_held": dm_held_s,
                "c_rope": c_rope_s,
                "c_struct": c_struct_s,
            }
            measured = float(material[j, sensor] - material[i, sensor])
            unknown_step = float(coords.unknown_payout_mm[j, sensor] - coords.unknown_payout_mm[i, sensor])
            fallback_unknown_payout_mm += unknown_step
            if branch == "unloading" and phase_role != "antiphase":
                unknown_winding_payout_mm += unknown_step

            start_deg = float(levels[i]["mu_deg"][sensor])
            el_end_deg = float(levels[j]["mu_deg"][sensor])
            used_transient = False
            if (
                use_transient
                and branch != "unloading"
                and d_force > 0.0
                and j > i
                and all(m in transients and transients[m]["d_force"] > 0.0 for m in range(i + 1, j + 1))
            ):
                creep_mm = sum(float(transients[m]["creep_mm"]) for m in range(i + 1, j + 1))
                creep_deg = sum(float(transients[m]["creep_deg"]) for m in range(i + 1, j + 1))
                measured -= creep_mm
                el_end_deg -= creep_deg
                used_transient = any(bool(transients[m]["fit"]["has_trace"]) for m in range(i + 1, j + 1))
                if used_transient:
                    num_transient_steps += 1
            probe_steps.append((a, b, measured, d_force, i, j, start_deg, el_end_deg, used_transient, step_ctx))
        if not probe_steps:
            continue
        if pair_id is not None and (antiphase_verified or phase_levels is not None):
            bucket_key = (sweep_idx, direction, str(pair_id), sensor, tuple(held))
            role = str(phase_role) if phase_role in ("primary", "antiphase") else f"probe_{probe_idx}"
            bucket = pair_buckets.setdefault(bucket_key, {"roles": {}, "period_deg": period_deg})
            bucket["roles"].setdefault(role, []).extend(probe_steps)
            if phase_levels is not None:
                bucket["phase_levels"] = phase_levels
        else:
            observations.extend((*step[:3], sweep_idx, sensor, (step[9],)) for step in probe_steps)

    num_antiphase_pairs = 0
    num_elastic_antiphase_pairs = 0
    for bucket_key, bucket in pair_buckets.items():
        b_sweep_idx = int(bucket_key[0])
        b_sensor = int(bucket_key[3])
        roles = bucket["roles"]
        period_deg = float(bucket["period_deg"])
        if "phase_levels" in bucket:
            if not roles.get("primary"):
                observations.extend((*step[:3], b_sweep_idx, b_sensor, (step[9],)) for step in roles.get("antiphase", []))
                continue
            verified = {row["primary_level"]: row["companion_level"]
                        for row in bucket["phase_levels"] if row.get("verified") is True}
            second_by_levels = {(step[4], step[5]): step for step in roles.get("antiphase", [])}
            for step1 in roles.get("primary", []):
                a, b, measured, df1, i, j, start1, el_end1, tr1, ctx1 = step1
                second = second_by_levels.get((verified.get(i), verified.get(j)))
                elastic_matched = False
                if second is None and use_transient:
                    cand = second_by_levels.get((i, j))
                    if cand is not None:
                        _, _, _, df2, _, _, start2, el_end2, tr2, _ = cand
                        tol = max(0.1, 0.05 * max(abs(df1), abs(df2)))
                        if (
                            (tr1 or tr2)
                            and abs(df1 - df2) <= tol
                            and is_antiphase_delta(start2 - start1, period_deg)
                            and is_antiphase_delta(el_end2 - el_end1, period_deg)
                        ):
                            second = cand
                            elastic_matched = True
                if second is None:
                    observations.append((a, b, measured, b_sweep_idx, b_sensor, (ctx1,)))
                else:
                    avg = tuple((x + y) / 2 for x, y in zip((a, b, measured), second[:3]))
                    observations.append((*avg, b_sweep_idx, b_sensor, (ctx1, second[9])))
                    num_antiphase_pairs += 1
                    if elastic_matched:
                        num_elastic_antiphase_pairs += 1
            continue
        if "primary" in roles and "antiphase" in roles:
            first_steps = roles["primary"]
            second_steps = roles["antiphase"]
        elif len(roles) == 2:
            first_steps, second_steps = list(roles.values())
        else:
            for steps in roles.values():
                observations.extend((*step[:3], b_sweep_idx, b_sensor, (step[9],)) for step in steps)
            continue
        used_second = set()
        matched_any = False
        for a1, b1, m1, df1, *_, ctx1 in first_steps:
            best_idx = None
            best_diff = float("inf")
            for idx2, (_, _, _, df2, *_) in enumerate(second_steps):
                if idx2 in used_second:
                    continue
                diff = abs(df1 - df2)
                tol = max(0.1, 0.05 * max(abs(df1), abs(df2)))
                if diff <= tol and diff < best_diff:
                    best_diff = diff
                    best_idx = idx2
            if best_idx is not None:
                used_second.add(best_idx)
                a2, b2, m2, *_, ctx2 = second_steps[best_idx]
                observations.append((0.5 * (a1 + a2), 0.5 * (b1 + b2), 0.5 * (m1 + m2), b_sweep_idx, b_sensor, (ctx1, ctx2)))
                num_antiphase_pairs += 1
                matched_any = True
        if not matched_any:
            observations.extend((*step[:3], b_sweep_idx, b_sensor, (step[9],)) for step in first_steps)

    if not observations:
        return None

    a_arr = np.asarray([obs[0] for obs in observations], dtype=float)
    b_arr = np.asarray([obs[1] for obs in observations], dtype=float)
    m_arr = np.asarray([obs[2] for obs in observations], dtype=float)
    obs_sweeps = [obs[3] for obs in observations]
    obs_sensors = [obs[4] for obs in observations]
    obs_contexts = [obs[5] for obs in observations]
    y_arr = m_arr - a_arr

    # Robust Cauchy IRLS initialized at the step-wise median protects the slope against
    # slipped or noisy probe steps while staying accurate on clean data.
    denom = float(np.sum(b_arr * b_arr))
    if denom <= 1e-18:
        return None
    if len(b_arr) == 1 and abs(float(b_arr[0])) < _MIN_SINGLE_STEP_SENSITIVITY_MM:
        return None

    def _eval_obs_at_k(k_val: float) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        preds = np.empty(len(obs_contexts), dtype=float)
        jacs = np.empty(len(obs_contexts), dtype=float)
        for idx_o, ctxs in enumerate(obs_contexts):
            p_sum = 0.0
            b_sum = 0.0
            for ctx in ctxs:
                ev = _evaluate_step_compatibility(
                    ctx["unit"], ctx["sensor"], ctx["held_idx"], ctx["d_force"],
                    ctx["dm_held"], ctx["c_rope"], ctx["c_struct"], k_rope=k_val,
                )
                if ev is None:
                    return None
                p_sum += ev[0]
                b_sum += ev[1]
            inv_n = 1.0 / len(ctxs)
            preds[idx_o] = p_sum * inv_n
            jacs[idx_o] = b_sum * inv_n
        return preds, jacs

    k_ols = float(np.sum(b_arr * y_arr) / denom)
    weights = np.ones_like(b_arr, dtype=float)
    if has_struct_compliance:
        # Exact nonlinear compatibility under c_total(k_rope) = k_rope * c_rope + c_struct:
        # k_rope scales ONLY rope compliance while configured structural compliance stays fixed.
        k_init = float(np.median(y_arr / b_arr)) if len(b_arr) >= 4 else k_ols
        k_hat = float(np.clip(k_init if np.isfinite(k_init) else 1.0, _MIN_PLAUSIBLE_K, _MAX_PLAUSIBLE_K))
        for _ in range(8):
            ev = _eval_obs_at_k(k_hat)
            if ev is None:
                return None
            preds, jacs = ev
            resid = m_arr - preds
            if len(b_arr) >= 4:
                mad = 1.4826 * float(np.median(np.abs(resid - np.median(resid))))
                scale = max(mad, 0.01)
                weights = 1.0 / (1.0 + (resid / (2.5 * scale)) ** 2)
            w_denom = float(np.sum(weights * jacs * jacs))
            if w_denom <= 1e-18:
                return None
            step = float(np.sum(weights * jacs * resid) / w_denom)
            k_next = float(np.clip(k_hat + step, 0.5 * _MIN_PLAUSIBLE_K, 1.5 * _MAX_PLAUSIBLE_K))
            k_hat = k_next
            if abs(step) <= 1e-10 * max(abs(k_hat), 1.0):
                break
        ev_final = _eval_obs_at_k(k_hat)
        if ev_final is None:
            return None
        preds_final, b_arr = ev_final
        resid = m_arr - preds_final
        y_arr = resid + k_hat * b_arr
        step_k = (k_hat + resid / np.where(np.abs(b_arr) > 1e-12, b_arr, np.nan)).tolist()
    else:
        step_k = (y_arr / b_arr).tolist()
        if len(b_arr) >= 4:
            k_hat = float(np.median(y_arr / b_arr))
            for _ in range(3):
                resid = y_arr - k_hat * b_arr
                mad = 1.4826 * float(np.median(np.abs(resid - np.median(resid))))
                scale = max(mad, 0.01)
                weights = 1.0 / (1.0 + (resid / (2.5 * scale)) ** 2)
                w_denom = float(np.sum(weights * b_arr * b_arr))
                if w_denom > 1e-18:
                    k_hat = float(np.sum(weights * b_arr * y_arr) / w_denom)
        else:
            k_hat = k_ols
        resid = y_arr - k_hat * b_arr

    if not np.isfinite(k_hat) or not (_MIN_PLAUSIBLE_K <= k_hat <= _MAX_PLAUSIBLE_K):
        return None
    w_denom = float(np.sum(weights * b_arr * b_arr))
    eff_n = float(np.sum(weights))
    if len(b_arr) >= 4 and eff_n < 0.6 * len(b_arr):
        return None
    if len(b_arr) >= 2 and w_denom > 1e-18 and eff_n > 1.0:
        k_std = float(np.sqrt(float(np.sum(weights * resid ** 2)) / ((eff_n - 1.0) * w_denom)))
        if not np.isfinite(k_std) or (k_std / k_hat) > _MAX_RELATIVE_K_STD:
            return None
    else:
        k_std = float("nan")
    inlier_sensors = sorted({
        sensor for sensor, weight in zip(obs_sensors, weights)
        if float(weight) >= _INLIER_WEIGHT_THRESHOLD
    })
    inlier_sweeps = {
        sweep_idx for sweep_idx, weight in zip(obs_sweeps, weights)
        if float(weight) >= _INLIER_WEIGHT_THRESHOLD
    }
    # Cluster-robust dispersion across independent probe cycles (sweep, sensor) and sensors,
    # because steps within a single force cycle share systematic pose/friction errors.
    cycle_num: Dict[Tuple[int, int], float] = {}
    cycle_den: Dict[Tuple[int, int], float] = {}
    sensor_num: Dict[int, float] = {}
    sensor_den: Dict[int, float] = {}
    for w_i, b_i, y_i, sw_i, sn_i in zip(weights, b_arr, y_arr, obs_sweeps, obs_sensors):
        if float(w_i) < _INLIER_WEIGHT_THRESHOLD:
            continue
        wb2 = float(w_i) * float(b_i) * float(b_i)
        wby = float(w_i) * float(b_i) * float(y_i)
        ck = (int(sw_i), int(sn_i))
        cycle_num[ck] = cycle_num.get(ck, 0.0) + wby
        cycle_den[ck] = cycle_den.get(ck, 0.0) + wb2
        sensor_num[int(sn_i)] = sensor_num.get(int(sn_i), 0.0) + wby
        sensor_den[int(sn_i)] = sensor_den.get(int(sn_i), 0.0) + wb2
    cycle_ks = [
        cycle_num[ck] / cycle_den[ck]
        for ck in cycle_num
        if cycle_den[ck] > 1e-18 and np.isfinite(cycle_num[ck] / cycle_den[ck])
    ]
    sensor_ks = [
        sensor_num[sn] / sensor_den[sn]
        for sn in sensor_num
        if sensor_den[sn] > 1e-18 and np.isfinite(sensor_num[sn] / sensor_den[sn])
    ]
    between_cycle_rel_se = (
        float(np.std(cycle_ks, ddof=1) / np.sqrt(len(cycle_ks)) / k_hat)
        if len(cycle_ks) >= 2 and k_hat > 0.0
        else float("nan")
    )
    between_sensor_rel_se = (
        float(np.std(sensor_ks, ddof=1) / np.sqrt(len(sensor_ks)) / k_hat)
        if len(sensor_ks) >= 2 and k_hat > 0.0
        else float("nan")
    )
    ea_measured = float(stiffness / k_hat)
    return {
        "source": "compliance_probe",
        "estimator": est_mode,
        "k_hat": float(k_hat),
        "k_std": k_std,
        "stiffness_cfg_n": float(stiffness),
        "stiffness_n": ea_measured,
        "spring_k_multiplier": float(1.0 / k_hat),
        "num_steps": int(len(b_arr)),
        "effective_steps": float(eff_n),
        "num_probe_cycles": int(len(cycle_ks)),
        "between_cycle_rel_se": between_cycle_rel_se if np.isfinite(between_cycle_rel_se) else None,
        "between_sensor_rel_se": between_sensor_rel_se if np.isfinite(between_sensor_rel_se) else None,
        "num_antiphase_pairs": int(num_antiphase_pairs),
        "num_elastic_antiphase_pairs": int(num_elastic_antiphase_pairs),
        "num_transient_steps": int(num_transient_steps),
        "num_traced_probes": int(num_traced_probes),
        "material_ea_n": float(material_model.rope_stiffness_n()) if material_model.has_spool_physics else None,
        # Sensor payout of untraced probes into storage of unknown winding tension, paid out 1:1.
        "fallback_unknown_payout_mm": float(fallback_unknown_payout_mm),
        "friction_reversal_filtered": bool(friction_reversal_filtered),
        "num_unpaired_steps": int(len(b_arr) - num_antiphase_pairs),
        "sensor_anchors": inlier_sensors,
        "num_probed_sweeps": int(len(inlier_sweeps)),
        "step_k_median": float(np.median(step_k)),
        **({"unknown_winding_payout_mm": float(unknown_winding_payout_mm)} if branch == "unloading" else {}),
    }


def assess_compliance_probe_sufficiency(
    dataset: dict,
    anchors: Optional[np.ndarray],
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    swivel: Optional[dict] = None,
    estimator: str = "settled",
    min_steps: int = ADAPTIVE_MIN_STEPS,
    min_effective_steps: float = ADAPTIVE_MIN_EFFECTIVE_STEPS,
    min_probed_sweeps: int = ADAPTIVE_MIN_PROBED_SWEEPS,
    target_sensors: int = ADAPTIVE_TARGET_SENSORS,
    max_relative_k_std: float = ADAPTIVE_MAX_RELATIVE_K_STD,
    max_median_gap: float = ADAPTIVE_MAX_MEDIAN_GAP,
) -> Dict[str, object]:
    """Decide whether collected compliance probes already yield a tight stiffness estimate."""
    if anchors is None:
        return {"sufficient": False, "should_probe": True, "reason": "no_anchors", "estimate": None}
    anchors_arr = np.asarray(anchors, dtype=float)
    if anchors_arr.ndim != 2 or anchors_arr.shape[0] == 0 or not np.all(np.isfinite(anchors_arr)):
        return {"sufficient": False, "should_probe": True, "reason": "invalid_anchors", "estimate": None}

    est = estimate_compliance_scale(
        dataset, anchors_arr, home_offsets_mm, winding_anchors=winding_anchors, swivel=swivel, estimator=estimator,
    )
    if est is None:
        return {"sufficient": False, "should_probe": True, "reason": "no_valid_estimate", "estimate": None}

    num_anchors = int(dataset.get("num_anchors", anchors_arr.shape[0]))
    machine_type = str(dataset.get("machine_type", ""))
    forbidden = _default_forbidden_anchors(machine_type, num_anchors)
    num_probeable = max(1, num_anchors - len(forbidden))
    required_sensors = min(int(target_sensors), num_probeable)

    num_steps = int(est["num_steps"])
    effective_steps = float(est["effective_steps"])
    num_sensors = len(est["sensor_anchors"])
    num_probed_sweeps = int(est["num_probed_sweeps"])
    k_hat = float(est["k_hat"])
    k_std = float(est["k_std"])
    step_rel_k_std = (k_std / k_hat) if (np.isfinite(k_std) and k_hat > 0.0) else float("inf")
    between_cycle_rel_se = est.get("between_cycle_rel_se")
    between_sensor_rel_se = est.get("between_sensor_rel_se")
    rel_candidates = [step_rel_k_std]
    if isinstance(between_cycle_rel_se, (int, float)) and np.isfinite(between_cycle_rel_se):
        rel_candidates.append(float(between_cycle_rel_se))
    if isinstance(between_sensor_rel_se, (int, float)) and np.isfinite(between_sensor_rel_se):
        rel_candidates.append(float(between_sensor_rel_se))
    rel_k_std = max(rel_candidates)
    step_k_median = float(est["step_k_median"])
    median_gap = (
        abs(k_hat - step_k_median) / k_hat
        if (np.isfinite(step_k_median) and k_hat > 0.0)
        else float("inf")
    )

    unmet: List[str] = []
    if not material_ea_converged(est):
        unmet.append(MATERIAL_EA_NOT_CONVERGED)
    if num_probed_sweeps < min_probed_sweeps:
        unmet.append(f"probed_sweeps={num_probed_sweeps}<{min_probed_sweeps}")
    if num_steps < min_steps:
        unmet.append(f"steps={num_steps}<{min_steps}")
    if effective_steps < min_effective_steps:
        unmet.append(f"effective_steps={effective_steps:.1f}<{min_effective_steps:g}")
    if num_sensors < required_sensors:
        unmet.append(f"sensors={num_sensors}<{required_sensors}")
    if rel_k_std > max_relative_k_std:
        unmet.append(f"rel_k_std={rel_k_std:.4f}>{max_relative_k_std:g}")
    if median_gap > max_median_gap:
        unmet.append(f"median_gap={median_gap:.4f}>{max_median_gap:g}")

    sufficient = not unmet
    return {
        "sufficient": sufficient,
        "should_probe": not sufficient,
        "reason": "sufficient" if sufficient else ",".join(unmet),
        "required_sensors": required_sensors,
        "rel_k_std": rel_k_std if np.isfinite(rel_k_std) else None,
        "step_rel_k_std": step_rel_k_std if np.isfinite(step_rel_k_std) else None,
        "between_cycle_rel_se": between_cycle_rel_se,
        "between_sensor_rel_se": between_sensor_rel_se,
        "median_gap": median_gap if np.isfinite(median_gap) else None,
        "estimate": est,
    }


ConfiguredStiffnessProvenance = Literal["intrinsic_known", "legacy_effective", "unverified"]
ResolvedStiffnessProvenance = Literal["intrinsic_known", "joint_identified", "effective_unseparated"]
VALID_STIFFNESS_PROVENANCES: Tuple[ConfiguredStiffnessProvenance, ...] = (
    "intrinsic_known",
    "legacy_effective",
    "unverified",
)
EXPORTABLE_M666_S_PROVENANCES = frozenset({"intrinsic_known", "joint_identified"})


def with_known_rope_storage(dataset: dict, provenance: Optional[str]) -> dict:
    """Model the rope's winding strain without changing the recorded firmware configuration."""
    if provenance != "intrinsic_known" or not dataset.get("spool_trace"):
        return dataset
    config = dataset.get("config") or {}
    m666 = config.get("m666_before_data_collection") or {}
    model = FlexModel.from_m666(m666, num_axes=int(dataset["num_anchors"]), use_intrinsic_storage=True)
    if model is None or not model.strained_spool_storage or m666.get("V") != 0:
        return dataset
    return {**dataset, "config": {**config, "m666_before_data_collection": {**m666, "V": 1}}}


def configured_stiffness_provenance(dataset: dict) -> ConfiguredStiffnessProvenance:
    """Return the declared provenance of the machine's configured `M666 S` value.

    - `"intrinsic_known"`: independently measured/supplied intrinsic rope `EA` (e.g. bench tensile test).
    - `"legacy_effective"`: explicitly marked as a legacy effective span stiffness from an older run.
    - `"unverified"`: default when provenance is absent; MUST NOT be treated as a known material property.
    """
    config = dataset.get("config") if isinstance(dataset, dict) else None
    if not isinstance(config, dict):
        return "unverified"
    m666 = config.get("m666_before_data_collection")
    raw = config.get("stiffness_provenance")
    if raw is None and isinstance(m666, dict):
        raw = m666.get("stiffness_provenance")
    if isinstance(raw, str):
        norm = raw.strip().lower()
        if norm in VALID_STIFFNESS_PROVENANCES:
            return norm
    return "unverified"


_MAX_STRUCTURAL_COMPLIANCE_MM_PER_N = 50.0
_MAX_JOINT_K_ROPE = 100.0
_MAX_L3_RESIDUAL_REL = 0.20
_MIN_L3_RESIDUAL_FLOOR_MM = 0.05


def physical_model_params_from_resolved_stiffness(
    resolved: Optional[Dict[str, object]],
) -> Tuple[float, Optional[Tuple[float, ...]], Optional[float], bool]:
    """Map a `resolve_measured_stiffness()` result to coherent `(k_mult, c_struct, rope_ea, estimated)`.

    Guarantees that anchor fitting, covariance, jackknife, sweep planning, and exported
    `M666` / `M666.1` parameters all share the exact same physical model:
      - Joint L1/L3 export (`export_m666_s=True`): sets `rope_ea` to the identified intrinsic
        rope stiffness, `c_struct` to the identified structural compliance (including explicit
        zeros when clearing a stale value), and `k_mult = 1.0`.
      - Known rope EA + identified L3 (`export_m666_1_c=True`, `export_m666_s=False`):
        preserves configured intrinsic rope EA (`rope_ea=None`, `k_mult=1.0`) and applies the
        identified `c_struct` directly without absorbing L3 into a rope-stiffness multiplier.
      - Unseparated effective span probe (`source == "compliance_probe"`): uses its effective
        `spring_k_multiplier` internally for anchor fitting while exporting neither `M666 S`
        nor `M666.1 C`.
    """
    if not isinstance(resolved, dict):
        return 1.0, None, None, False
    if bool(resolved.get("export_m666_s")):
        ea = resolved.get("intrinsic_rope_stiffness_n")
        raw_c = resolved.get("structural_compliance_mm_per_n")
        c_tuple = tuple(float(v) for v in raw_c) if raw_c is not None else None
        ea_val = float(ea) if isinstance(ea, (int, float)) and np.isfinite(ea) and float(ea) > 0.0 else None
        return 1.0, c_tuple, ea_val, True
    if bool(resolved.get("export_m666_1_c")):
        raw_c = resolved.get("structural_compliance_mm_per_n")
        c_tuple = tuple(float(v) for v in raw_c) if raw_c is not None else None
        return 1.0, c_tuple, None, True
    if resolved.get("source") == "compliance_probe":
        mult = resolved.get("spring_k_multiplier")
        if isinstance(mult, (int, float)) and np.isfinite(mult) and float(mult) > 0.0:
            return float(mult), None, None, True
    return 1.0, None, None, False


def resolve_measured_stiffness(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    varpro: Optional[dict] = None,
    swivel: Optional[dict] = None,
    estimator: str = "settled",
    stiffness_provenance: Optional[str] = None,
) -> Optional[Dict[str, object]]:
    """Resolve effective span compliance vs intrinsic rope `EA` / L3 `C_struct` export decisions.

    Separates effective span calibration results from intrinsic rope identification results:
      - When `stiffness_provenance == "intrinsic_known"` (an independently supplied rope `EA`),
        `M666 S` is NEVER overwritten (`export_m666_s = False`). If compliance probes are present,
        L3 structural compliance `C_struct` is identified holding intrinsic `EA` fixed and
        marked for export to `M666.1 C` only when optimizer convergence, residual quality,
        parameter uncertainty, and bound checks all pass (`export_acceptable = True`).
      - Otherwise (`"unverified"` or `"legacy_effective"`), `M666 S` is exported ONLY when joint
        L1/L3 identification confirms span-length/reeving separation and passes all acceptance
        checks (`export_acceptable = True`). When valid identification finds `C_struct == 0`
        while firmware currently has nonzero structural compliance configured, `M666.1 C0:...`
        is exported explicitly to clear the stale value.
      - Unseparated compliance probes and VarPro gravity fits are returned as effective span
        compliance (`interpretation = "effective_span_stiffness"`, `export_m666_s = False`)
        so they never overwrite `M666 S` or corrupt S4 strained spool storage.
      - A probe estimate whose material EA did not converge (`material_ea_converged`) sets no
        model parameter: it is attached as `unconverged_probe` (alone, a `diagnostic_only` result).
        The joint fit rejects its own non-convergence through `export_acceptable`.
    """
    provenance = (
        str(stiffness_provenance).strip().lower()
        if isinstance(stiffness_provenance, str) and stiffness_provenance.strip().lower() in VALID_STIFFNESS_PROVENANCES
        else configured_stiffness_provenance(dataset)
    )
    anchors_arr = np.asarray(anchors, dtype=float)
    num_anchors = int(anchors_arr.shape[0]) if anchors_arr.ndim == 2 else int(dataset.get("num_anchors", 0))
    probe = estimate_compliance_scale(
        dataset, anchors_arr, home_offsets_mm, winding_anchors=winding_anchors, swivel=swivel, estimator=estimator,
    )
    # A probe whose material EA did not converge is diagnostics only (`material_ea_converged`).
    unconverged_probe = None
    if probe is not None and not material_ea_converged(probe):
        unconverged_probe, probe = probe, None
    out = _resolve_measured_stiffness(dataset, anchors_arr, home_offsets_mm, varpro, probe, provenance,
                                      num_anchors=num_anchors, swivel=swivel, estimator=estimator,
                                      winding_anchors=winding_anchors)
    if unconverged_probe is None:
        return out
    if out is None:
        return {
            "source": "compliance_probe_unconverged",
            "estimator": str(estimator or "settled"),
            "interpretation": "diagnostic_only",
            "configured_stiffness_provenance": provenance,
            "export_m666_s": False,
            "export_m666_1_c": False,
            "export_blocked_reason": MATERIAL_EA_NOT_CONVERGED,
            "stiffness_n": None,
            "unconverged_probe": unconverged_probe,
        }
    return {**out, "unconverged_probe": unconverged_probe}


def _resolve_measured_stiffness(dataset, anchors_arr, home_offsets_mm, varpro, probe, provenance, *,
                                num_anchors, swivel, estimator, winding_anchors):
    """`resolve_measured_stiffness` given the (converged) probe estimate, or None."""
    configured_c_struct = _structural_compliance_array(dataset, num_anchors) if num_anchors > 0 else np.zeros(0, dtype=float)
    has_configured_l3 = bool(np.any(configured_c_struct > 1e-6))

    if provenance == "intrinsic_known":
        l3_est = (
            estimate_rope_and_structural_compliance(
                dataset, anchors_arr, home_offsets_mm, swivel=swivel,
                fixed_rope_ea=True, estimator=estimator, winding_anchors=winding_anchors,
            )
            if has_compliance_probes(dataset)
            else None
        )
        if l3_est is not None and bool(l3_est.get("export_acceptable")):
            c_hat = max(float(l3_est["structural_compliance_mm_per_n"]), 0.0)
            if c_hat <= 1e-5:
                c_hat = 0.0
            c_vec = [c_hat] * num_anchors if num_anchors > 0 else [c_hat]
            export_c = bool(c_hat > 1e-5 or has_configured_l3)
            out: Dict[str, object] = {
                "source": "compliance_probe_l3_fixed_ea",
                "estimator": str(estimator or "settled"),
                "interpretation": "structural_compliance_given_known_rope_ea",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "intrinsic_known",
                "export_m666_s": False,
                "export_m666_1_c": export_c,
                "export_blocked_reason": "intrinsic_rope_ea_preserved",
                "configured_rope_stiffness_n": float(l3_est["rope_stiffness_n"]),
                "intrinsic_rope_stiffness_n": float(l3_est["rope_stiffness_n"]),
                "structural_compliance_mm_per_n": c_vec,
                "structural_compliance_scalar_mm_per_n": c_hat,
                "structural_compliance_std_mm_per_n": float(l3_est["structural_compliance_std_mm_per_n"]),
                "l3_identification": l3_est,
                "num_steps": int(l3_est["num_steps"]),
                "k_hat": float(probe["k_hat"]) if probe is not None else 1.0,
                "stiffness_cfg_n": float(l3_est["rope_stiffness_n"]),
                "stiffness_n": float(probe["stiffness_n"]) if probe is not None else float(l3_est["rope_stiffness_n"]),
                "effective_span_stiffness_n": float(probe["stiffness_n"]) if probe is not None else None,
            }
            if probe is not None:
                out["effective_probe"] = probe
            return out
        reject_reason = (
            f"l3_rejected:{l3_est.get('rejection_reason')}"
            if isinstance(l3_est, dict) and l3_est.get("rejection_reason")
            else "intrinsic_rope_ea_preserved"
        )
        if probe is not None:
            out_diag: Dict[str, object] = {
                **probe,
                "interpretation": "effective_span_stiffness",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "intrinsic_known",
                "export_m666_s": False,
                "export_m666_1_c": False,
                "export_blocked_reason": reject_reason,
                "effective_span_stiffness_n": float(probe["stiffness_n"]),
                "intrinsic_rope_stiffness_n": float(probe["stiffness_cfg_n"]),
            }
            if l3_est is not None:
                out_diag["l3_identification"] = l3_est
            return out_diag
        if l3_est is not None:
            return {
                "source": "compliance_probe_l3_fixed_ea",
                "estimator": str(estimator or "settled"),
                "interpretation": "diagnostic_only",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "intrinsic_known",
                "export_m666_s": False,
                "export_m666_1_c": False,
                "export_blocked_reason": reject_reason,
                "configured_rope_stiffness_n": float(l3_est["rope_stiffness_n"]),
                "intrinsic_rope_stiffness_n": float(l3_est["rope_stiffness_n"]),
                "stiffness_cfg_n": float(l3_est["rope_stiffness_n"]),
                "stiffness_n": None,
                "effective_span_stiffness_n": None,
                "l3_identification": l3_est,
                "num_steps": int(l3_est["num_steps"]),
            }
    elif has_compliance_probes(dataset):
        joint_est = estimate_rope_and_structural_compliance(
            dataset, anchors_arr, home_offsets_mm, swivel=swivel,
            fixed_rope_ea=False, estimator=estimator, winding_anchors=winding_anchors,
        )
        joint_ea = (
            float(joint_est["rope_stiffness_n"])
            if (joint_est is not None and isinstance(joint_est.get("rope_stiffness_n"), (int, float)))
            else float("nan")
        )
        joint_k = (
            float(joint_est["k_rope_hat"])
            if (joint_est is not None and isinstance(joint_est.get("k_rope_hat"), (int, float)))
            else float("nan")
        )
        joint_k_std = (
            float(joint_est["k_rope_std"])
            if (joint_est is not None and isinstance(joint_est.get("k_rope_std"), (int, float)))
            else float("nan")
        )
        if (
            joint_est is not None
            and bool(joint_est.get("export_acceptable"))
            and np.isfinite(joint_ea)
            and joint_ea > 0.0
            and np.isfinite(joint_k)
            and joint_k > 0.0
        ):
            c_hat = max(float(joint_est["structural_compliance_mm_per_n"]), 0.0)
            if c_hat <= 1e-5:
                c_hat = 0.0
            c_vec = [c_hat] * num_anchors if num_anchors > 0 else [c_hat]
            out_joint: Dict[str, object] = {
                **(probe if probe is not None else {}),
                "source": "compliance_probe_joint_l1_l3",
                "estimator": str(estimator or "settled"),
                "interpretation": "intrinsic_rope_ea",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "joint_identified",
                "export_m666_s": True,
                # Explicitly export zero when valid joint identification replaces a stale nonzero L3 value.
                "export_m666_1_c": bool(c_hat > 1e-5 or has_configured_l3),
                "k_hat": joint_k,
                "k_std": joint_k_std,
                "stiffness_cfg_n": float(probe["stiffness_cfg_n"]) if probe is not None else float(joint_ea * joint_k),
                "stiffness_n": joint_ea,
                "intrinsic_rope_stiffness_n": joint_ea,
                "effective_span_stiffness_n": float(probe["stiffness_n"]) if probe is not None else None,
                "spring_k_multiplier": float(1.0 / joint_k),
                "structural_compliance_mm_per_n": c_vec,
                "structural_compliance_scalar_mm_per_n": c_hat,
                "num_steps": int(joint_est["num_steps"]),
                "joint_l1_l3": joint_est,
            }
            if probe is not None:
                out_joint["effective_probe"] = probe
            return out_joint
        if probe is not None:
            block_reason = (
                str(joint_est["rejection_reason"])
                if isinstance(joint_est, dict) and joint_est.get("rejection_reason")
                else "l1_l3_not_separated"
            )
            return {
                **probe,
                "interpretation": "effective_span_stiffness",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "effective_unseparated",
                "export_m666_s": False,
                "export_m666_1_c": False,
                "export_blocked_reason": block_reason,
                "effective_span_stiffness_n": float(probe["stiffness_n"]),
                "intrinsic_rope_stiffness_n": None,
                "joint_l1_l3": joint_est,
            }

    if isinstance(varpro, dict) and varpro.get("k_grav_identifiable"):
        ea_est = varpro.get("ea_estimated_n")
        k_grav = varpro.get("k_grav_hat")
        if (
            isinstance(ea_est, (int, float))
            and np.isfinite(ea_est)
            and float(ea_est) > 0.0
            and isinstance(k_grav, (int, float))
            and np.isfinite(k_grav)
            and _MIN_PLAUSIBLE_K <= float(k_grav) <= _MAX_PLAUSIBLE_K
        ):
            ea_cfg = float(varpro.get("ea_cfg_n", float(ea_est) * float(k_grav)))
            return {
                "source": "varpro",
                "interpretation": "effective_span_stiffness",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "intrinsic_known" if provenance == "intrinsic_known" else "effective_unseparated",
                "export_m666_s": False,
                "export_m666_1_c": False,
                "export_blocked_reason": (
                    "intrinsic_rope_ea_preserved"
                    if provenance == "intrinsic_known"
                    else "varpro_does_not_separate_l1_l3"
                ),
                "k_hat": float(k_grav),
                "k_std": float(varpro.get("ea_grav_std", float("nan"))),
                "stiffness_cfg_n": ea_cfg,
                "stiffness_n": float(ea_est),
                "effective_span_stiffness_n": float(ea_est),
                "intrinsic_rope_stiffness_n": ea_cfg if provenance == "intrinsic_known" else None,
                "spring_k_multiplier": float(1.0 / float(k_grav)),
                "num_steps": 0,
            }
    return None


def estimate_rope_and_structural_compliance(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    swivel: Optional[dict] = None,
    fixed_rope_ea: bool = False,
    estimator: str = "settled",
) -> Optional[Dict[str, object]]:
    """Diagnose L1 intrinsic rope compliance (1/EA) and L3 constant series structural compliance (mm/N).

    The residual replays probe material at each candidate EA. With `estimator="transient"`, the
    creep each transient subtracts is also material, so the transients are replayed at the fitted
    EA and the fit repeated until the two agree to `_MATERIAL_EA_RTOL` (`material_ea_converged`).
    Convergence is part of acceptance: a non-converged fit is returned for diagnostics with
    `export_acceptable = False` and `rejection_reason = "material_ea_not_converged"` (the fit's own
    reason, if any, in `fit_rejection_reason`). See `_rope_and_structural_compliance_at`.
    """
    num_anchors = np.asarray(anchors).shape[0]
    m666_cfg = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    flex_model = FlexModel.from_m666(m666_cfg, num_axes=num_anchors,
                                    use_intrinsic_storage=bool(dataset.get("spool_trace")))
    probe_material = ProbeMaterial(dataset, anchors=winding_anchors)
    kwargs = dict(swivel=swivel, fixed_rope_ea=fixed_rope_ea, estimator=estimator, probe_material=probe_material)
    result = _rope_and_structural_compliance_at(dataset, anchors, home_offsets_mm, **kwargs)
    iterate = (str(estimator or "").strip().lower() == "transient" and flex_model is not None
               and flex_model.has_spool_physics
               and not fixed_rope_ea)
    if result is None or not iterate:
        return None if result is None else {**result, "material_ea_iterations": 0, "material_ea_converged": True}
    for iteration in range(1, _MATERIAL_EA_MAX_ITERATIONS + 1):
        material_ea = float(result["rope_stiffness_n"])
        if not np.isfinite(material_ea) or material_ea <= 0.0:
            return _material_ea_unconverged(result, iteration - 1)
        candidate = _rope_and_structural_compliance_at(dataset, anchors, home_offsets_mm,
                                                       transient_model=flex_model.with_rope_stiffness(material_ea),
                                                       **kwargs)
        if candidate is None:
            return _material_ea_unconverged(result, iteration)
        result = candidate
        if abs(float(result["rope_stiffness_n"]) - material_ea) <= _MATERIAL_EA_RTOL * material_ea:
            return {**result, "material_ea_iterations": iteration, "material_ea_converged": True}
    return _material_ea_unconverged(result, _MATERIAL_EA_MAX_ITERATIONS)


def _rope_and_structural_compliance_at(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    swivel: Optional[dict] = None,
    fixed_rope_ea: bool = False,
    estimator: str = "settled",
    probe_material: Optional["ProbeMaterial"] = None,
    transient_model: Optional[FlexModel] = None,
) -> Optional[Dict[str, object]]:
    """The joint L1/L3 fit, with transients (if any) replayed at `transient_model`'s EA.

    Reuses the production compliance-probe observation selection (continued-loading shortening checks,
    transient creep subtraction and reversal filtering, geometry conditioning checks, and verified
    antiphase pair averaging) with robust residual loss (`soft_l1` when `>= 4` observations).

    When `fixed_rope_ea=False` (joint 2-parameter fit), reevaluates S4 strained spool storage
    at each candidate rope `EA = EA_cfg / k_rope` inside the residual loop so winding material
    transfer stays physically self-consistent with the candidate rope property.
    When `fixed_rope_ea=True`, holds intrinsic rope `EA` fixed at `M666 S` (e.g. from an independent
    bench tensile measurement) and identifies L3 `C_struct` directly without modifying `M666 S`.

    `export_acceptable` enforces optimizer convergence, interior (non-upper-bound) solution,
    acceptable fit residuals relative to probe signal, and bounded parameter uncertainty before
    allowing automatic firmware export.
    """
    from scipy.optimize import least_squares

    est_mode = str(estimator or "settled").strip().lower()
    if est_mode not in ("settled", "transient", "continued"):
        raise ValueError(f"Unsupported compliance estimator {estimator!r}; expected 'settled', 'transient' or 'continued'")
    use_transient = est_mode == "transient"

    desc = _line_description(dataset)
    if desc is None:
        return None
    stiffness, strands, advantage, extra = desc
    anchors_arr = np.asarray(anchors, dtype=float)
    num_anchors = anchors_arr.shape[0]
    offsets = np.zeros(num_anchors, dtype=float) if home_offsets_mm is None else np.asarray(home_offsets_mm, dtype=float)
    if swivel is None:
        m669 = (dataset.get("config") or {}).get("m669")
        swivel = swivel_geometry_from_m669(m669, num_anchors)
    m666_cfg = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    flex_model = FlexModel.from_m666(m666_cfg, num_axes=num_anchors,
                                    use_intrinsic_storage=bool(dataset.get("spool_trace")))
    if transient_model is None:
        transient_model = flex_model
    structural_compliance_cfg = _structural_compliance_array(dataset, num_anchors)
    if probe_material is None:
        probe_material = ProbeMaterial(dataset, anchors=winding_anchors)

    rows = list(_probe_rows(dataset))
    row_transients: List[Dict[int, Dict[str, object]]] = []
    companion_rev_ratios: List[float] = []
    for row in rows:
        (sweep_idx, probe_idx, _, _, phase_role, _, _, sensor, held, forces, lengths, levels, mm_per_deg, _) = row
        transients = (
            _extract_adjacent_transients(
                levels, forces, lengths, mm_per_deg, sensor, held, anchors_arr, offsets,
                stiffness, strands, advantage, extra,
                coordinates=probe_material.coordinates(transient_model, row),
                swivel=swivel, structural_compliance=structural_compliance_cfg,
            )
            if use_transient
            else {}
        )
        row_transients.append(transients)
        if phase_role == "antiphase" and 1 in transients and 2 in transients:
            tr1, tr2 = transients[1], transients[2]
            if tr1["d_force"] > 0.0 and tr2["d_force"] > 0.0 and tr1["fit"]["has_trace"] and tr2["fit"]["has_trace"]:
                k1, k2 = float(tr1["fit"]["k_el"]), float(tr2["fit"]["k_el"])
                if np.isfinite(k1) and np.isfinite(k2) and k1 > 0.0 and k2 > 0.0:
                    companion_rev_ratios.append(k1 / k2)

    friction_reversal_filtered = bool(
        use_transient and len(companion_rev_ratios) >= 2 and float(np.median(companion_rev_ratios)) < 0.85
    )

    obs_groups: List[Tuple[dict, ...]] = []
    pair_buckets: Dict[tuple, dict] = {}
    for row, transients in zip(rows, row_transients):
        (
            sweep_idx, probe_idx, direction, pair_id, phase_role, antiphase_verified, phase_levels,
            sensor, held, forces, lengths, levels, mm_per_deg, period_deg,
        ) = row
        held_idx = list(held)
        if len(held_idx) < anchors_arr.shape[1] or sensor in held_idx:
            continue
        if est_mode == "continued":
            shortening = _resolved_shortening(levels, lengths, sensor, mm_per_deg)
            level_pairs = [(i, j) for i, j in _continuation_loading_pairs(forces)
                           if shortening[i - 1] and shortening[j - 1]]
        elif friction_reversal_filtered:
            cont = _continuation_loading_pairs(forces)
            level_pairs = cont if cont else _default_level_pairs(forces)
        else:
            level_pairs = _default_level_pairs(forces)

        probe_steps = []
        for i, j in level_pairs:
            if i >= len(forces) or j >= len(forces):
                continue
            d_force = float(forces[j] - forces[i])
            if abs(d_force) < _MIN_FORCE_STEP_N:
                continue
            position = _position_at_lengths(anchors_arr, lengths[i], offsets, swivel=swivel)
            dist, dir_to_anchor = line_geometry(anchors_arr, position[None, :], swivel=swivel)
            distance = dist[0]
            unit = dir_to_anchor[0]
            c_rope_unit = (advantage * distance + extra) / (stiffness * (advantage ** 2) * strands)
            if not np.all(np.isfinite(c_rope_unit) & (c_rope_unit > 0.0)):
                continue
            # Reject poorly conditioned held-line geometries using the same threshold as estimate_compliance_scale.
            u_h = unit[held_idx]
            k_geom = (u_h.T * (1.0 / c_rope_unit[held_idx])[None, :]) @ u_h
            eigs = np.linalg.eigvalsh(k_geom)
            if not np.all(np.isfinite(eigs)) or eigs[0] <= 0.0 or (eigs[-1] / eigs[0]) > _MAX_STIFFNESS_COND:
                continue
            d_len = lengths[j] - lengths[i]
            raw_dm_held = np.asarray(d_len[held_idx], dtype=float)
            raw_dm_s = float(d_len[sensor])
            if not (np.all(np.isfinite(raw_dm_held)) and np.isfinite(raw_dm_s)):
                continue
            creep_mm = 0.0
            creep_deg = 0.0
            used_transient = False
            if (
                use_transient
                and d_force > 0.0
                and j > i
                and all(m in transients and transients[m]["d_force"] > 0.0 for m in range(i + 1, j + 1))
            ):
                creep_mm = sum(float(transients[m]["creep_mm"]) for m in range(i + 1, j + 1))
                creep_deg = sum(float(transients[m]["creep_deg"]) for m in range(i + 1, j + 1))
                used_transient = any(bool(transients[m]["fit"]["has_trace"]) for m in range(i + 1, j + 1))
            step_item = {
                "sensor": sensor,
                "held_idx": held_idx,
                "d_force": d_force,
                "unit": unit,
                "c_rope_unit": c_rope_unit,
                "raw_dm_held": raw_dm_held,
                "raw_dm_s": raw_dm_s,
                "creep_mm": creep_mm,
                "i": i,
                "j": j,
                "row": row,
                "traced_probe": (sweep_idx, probe_idx) if (sweep_idx, probe_idx) in probe_material.traced.keys else None,
                "start_deg": float(levels[i]["mu_deg"][sensor]),
                "el_end_deg": float(levels[j]["mu_deg"][sensor]) - creep_deg,
                "used_transient": used_transient,
            }
            probe_steps.append(step_item)
        if not probe_steps:
            continue
        if pair_id is not None and (antiphase_verified or phase_levels is not None):
            bucket_key = (sweep_idx, direction, str(pair_id), sensor, tuple(held_idx))
            role = str(phase_role) if phase_role in ("primary", "antiphase") else f"probe_{probe_idx}"
            bucket = pair_buckets.setdefault(bucket_key, {"roles": {}, "period_deg": period_deg})
            bucket["roles"].setdefault(role, []).extend(probe_steps)
            if phase_levels is not None:
                bucket["phase_levels"] = phase_levels
        else:
            obs_groups.extend((step_item,) for step_item in probe_steps)

    for bucket in pair_buckets.values():
        roles = bucket["roles"]
        period_deg = float(bucket["period_deg"])
        if "phase_levels" in bucket:
            if not roles.get("primary"):
                obs_groups.extend((s,) for s in roles.get("antiphase", []))
                continue
            verified = {row["primary_level"]: row["companion_level"]
                        for row in bucket["phase_levels"] if row.get("verified") is True}
            second_by_levels = {(s["i"], s["j"]): s for s in roles.get("antiphase", [])}
            for s1 in roles.get("primary", []):
                s2 = second_by_levels.get((verified.get(s1["i"]), verified.get(s1["j"])))
                if s2 is None and use_transient:
                    cand = second_by_levels.get((s1["i"], s1["j"]))
                    if cand is not None:
                        tol = max(0.1, 0.05 * max(abs(s1["d_force"]), abs(cand["d_force"])))
                        if (
                            (s1["used_transient"] or cand["used_transient"])
                            and abs(s1["d_force"] - cand["d_force"]) <= tol
                            and is_antiphase_delta(cand["start_deg"] - s1["start_deg"], period_deg)
                            and is_antiphase_delta(cand["el_end_deg"] - s1["el_end_deg"], period_deg)
                        ):
                            s2 = cand
                obs_groups.append((s1,) if s2 is None else (s1, s2))
            continue
        if "primary" in roles and "antiphase" in roles:
            first_steps, second_steps = roles["primary"], roles["antiphase"]
        elif len(roles) == 2:
            first_steps, second_steps = list(roles.values())
        else:
            for steps in roles.values():
                obs_groups.extend((s,) for s in steps)
            continue
        used_second = set()
        matched_any = False
        for s1 in first_steps:
            best_idx = None
            best_diff = float("inf")
            for idx2, s2 in enumerate(second_steps):
                if idx2 in used_second:
                    continue
                diff = abs(s1["d_force"] - s2["d_force"])
                tol = max(0.1, 0.05 * max(abs(s1["d_force"]), abs(s2["d_force"])))
                if diff <= tol and diff < best_diff:
                    best_diff = diff
                    best_idx = idx2
            if best_idx is not None:
                used_second.add(best_idx)
                obs_groups.append((s1, second_steps[best_idx]))
                matched_any = True
        if not matched_any:
            obs_groups.extend((s,) for s in first_steps)

    min_samples = 2 if fixed_rope_ea else 3
    if len(obs_groups) < min_samples:
        return None

    has_spool = bool(flex_model is not None and flex_model.has_spool_physics)
    # Observations (like `num_steps`) whose every step takes its material from the shared trace replay.
    num_traced_steps = int(sum(all(step_item["traced_probe"] is not None for step_item in grp) for grp in obs_groups))

    def _step_residual_and_meas(step_item: dict, k_rope: float, c_struct: float, cand_model: Optional[FlexModel]) -> Tuple[float, float]:
        sensor = step_item["sensor"]
        held_idx = step_item["held_idx"]
        d_force = step_item["d_force"]
        unit = step_item["unit"]
        c_rope_unit = step_item["c_rope_unit"]
        if cand_model is not None:
            # The probe's material coordinates at the candidate EA (`ProbeMaterial`).
            material = probe_material.coordinates(cand_model, step_item["row"]).material_mm
            dm = material[step_item["j"]] - material[step_item["i"]]
            dm_held = np.asarray(dm[held_idx], dtype=float)
            measured = float(dm[sensor])
        else:
            dm_held = step_item["raw_dm_held"]
            measured = step_item["raw_dm_s"]
        measured -= step_item["creep_mm"]
        c_total = np.maximum(k_rope * c_rope_unit + c_struct, 1e-12)
        inv_c = 1.0 / c_total[held_idx]
        u_h = unit[held_idx]
        k_sys = (u_h.T * inv_c[None, :]) @ u_h
        rhs = d_force * unit[sensor] - (u_h.T @ (inv_c * dm_held))
        dp = np.linalg.solve(k_sys + 1e-12 * np.eye(k_sys.shape[0]), rhs)
        pred = float(-unit[sensor] @ dp - c_total[sensor] * d_force)
        return measured - pred, measured

    def eval_residuals(k_rope: float, c_struct: float) -> np.ndarray:
        cand_model = None
        if has_spool:
            ea_cand = (float(stiffness) / float(k_rope)) if float(k_rope) > 1e-12 else float("inf")
            cand_model = flex_model.with_rope_stiffness(ea_cand)
        out = np.empty(len(obs_groups), dtype=float)
        for idx, grp in enumerate(obs_groups):
            r_sum = 0.0
            for step_item in grp:
                r_s, _ = _step_residual_and_meas(step_item, k_rope, c_struct, cand_model)
                r_sum += r_s
            out[idx] = r_sum / len(grp)
        return out

    def _signal_rms_at(k_rope: float, c_struct: float) -> float:
        cand_model = None
        if has_spool:
            ea_cand = (float(stiffness) / float(k_rope)) if float(k_rope) > 1e-12 else float("inf")
            cand_model = flex_model.with_rope_stiffness(ea_cand)
        vals = np.empty(len(obs_groups), dtype=float)
        for idx, grp in enumerate(obs_groups):
            m_sum = 0.0
            for step_item in grp:
                _, m_s = _step_residual_and_meas(step_item, k_rope, c_struct, cand_model)
                m_sum += m_s
            vals[idx] = m_sum / len(grp)
        return float(np.sqrt(np.mean(vals ** 2))) if vals.size else 0.0

    mean_c_rope = float(np.mean([
        float(step_item["c_rope_unit"][step_item["sensor"]])
        for grp in obs_groups
        for step_item in grp
    ]))
    signal_rms_init = _signal_rms_at(1.0, 0.0)
    loss_mode = "soft_l1" if len(obs_groups) >= 4 else "linear"
    loss_kwargs = (
        {"loss": loss_mode, "f_scale": max(0.05, 0.05 * signal_rms_init), "x_scale": "jac"}
        if loss_mode == "soft_l1"
        else {"loss": "linear", "x_scale": "jac"}
    )

    if fixed_rope_ea:
        sol = least_squares(
            lambda p: eval_residuals(1.0, float(p[0])),
            np.array([0.01]),
            bounds=([0.0], [_MAX_STRUCTURAL_COMPLIANCE_MM_PER_N]),
            xtol=1e-10,
            ftol=1e-10,
            **loss_kwargs,
        )
        k_rope_hat = 1.0
        c_struct_hat = float(sol.x[0])
        res = sol.fun
        rms_mm = float(np.sqrt(np.mean(res ** 2)))
        signal_rms_mm = _signal_rms_at(k_rope_hat, c_struct_hat)
        dof = max(len(obs_groups) - 1, 1)
        sigma_sq = float(np.sum(res ** 2)) / dof
        j_col = sol.jac[:, 0]
        j_norm_sq = float(j_col @ j_col)
        c_struct_std = float(np.sqrt(sigma_sq / j_norm_sq)) if j_norm_sq > 1e-18 else float("nan")

        opt_ok = bool(sol.success)
        at_upper_bound = bool(c_struct_hat >= 0.99 * _MAX_STRUCTURAL_COMPLIANCE_MM_PER_N)
        sensitivity_ok = bool(j_norm_sq > 1e-12 and signal_rms_mm >= _MIN_STEP_SENSITIVITY_MM)
        resid_limit = max(_MIN_L3_RESIDUAL_FLOOR_MM, _MAX_L3_RESIDUAL_REL * signal_rms_mm)
        resid_ok = bool(np.isfinite(rms_mm) and rms_mm <= resid_limit)
        std_limit = max(0.005, _MAX_RELATIVE_K_STD * max(c_struct_hat, mean_c_rope))
        unc_ok = bool(np.isfinite(c_struct_std) and c_struct_std <= std_limit)

        rejection_reason: Optional[str] = None
        if not opt_ok:
            rejection_reason = "optimizer_failed"
        elif at_upper_bound:
            rejection_reason = "at_upper_bound"
        elif not sensitivity_ok:
            rejection_reason = "low_sensitivity"
        elif not resid_ok:
            rejection_reason = "poor_fit_residual"
        elif not unc_ok:
            rejection_reason = "high_uncertainty"

        export_acceptable = rejection_reason is None
        return {
            "k_rope_hat": k_rope_hat,
            "k_rope_std": 0.0,
            "rope_stiffness_n": float(stiffness),
            "structural_compliance_mm_per_n": c_struct_hat,
            "structural_compliance_std_mm_per_n": c_struct_std,
            "corr_l1_l3": 0.0,
            "jacobian_cond": 1.0 if j_norm_sq > 1e-18 else float("inf"),
            "rms_mm": rms_mm,
            "signal_rms_mm": signal_rms_mm,
            "num_steps": int(len(obs_groups)),
            "num_traced_steps": num_traced_steps,
            "opt_success": opt_ok,
            "at_upper_bound": at_upper_bound,
            "identifiable": export_acceptable,
            "export_acceptable": export_acceptable,
            "rejection_reason": rejection_reason,
            "fixed_rope_ea": True,
        }

    sol = least_squares(
        lambda p: eval_residuals(float(p[0]), float(p[1])),
        np.array([1.0, 0.01]),
        bounds=([0.0, 0.0], [_MAX_JOINT_K_ROPE, _MAX_STRUCTURAL_COMPLIANCE_MM_PER_N]),
        xtol=1e-10,
        ftol=1e-10,
        **loss_kwargs,
    )
    k_rope_hat = float(sol.x[0])
    c_struct_hat = float(sol.x[1])
    res = sol.fun
    rms_mm = float(np.sqrt(np.mean(res ** 2)))
    signal_rms_mm = _signal_rms_at(k_rope_hat, c_struct_hat)
    dof = max(len(obs_groups) - 2, 1)
    sigma_sq = float(np.sum(res ** 2)) / dof
    jtj = sol.jac.T @ sol.jac
    col_norms = np.linalg.norm(sol.jac, axis=0)
    if col_norms.size == 2 and np.all(col_norms > 1e-18):
        svals = np.linalg.svd(sol.jac / col_norms[None, :], compute_uv=False)
        cond = float(svals[0] / svals[-1]) if svals.size >= 2 and svals[-1] > 0.0 else float("inf")
    else:
        cond = float("inf")
    cov = np.linalg.pinv(jtj) * sigma_sq
    k_rope_std = float(np.sqrt(max(cov[0, 0], 0.0)))
    c_struct_std = float(np.sqrt(max(cov[1, 1], 0.0)))
    denom_corr = k_rope_std * c_struct_std
    corr = float(cov[0, 1] / denom_corr) if denom_corr > 1e-18 else float("nan")
    ea_est = float(stiffness / k_rope_hat) if k_rope_hat > 1e-12 else float("inf")

    opt_ok = bool(sol.success)
    at_upper_bound = bool(
        c_struct_hat >= 0.99 * _MAX_STRUCTURAL_COMPLIANCE_MM_PER_N
        or k_rope_hat >= 0.99 * _MAX_JOINT_K_ROPE
        or k_rope_hat <= 1e-6
    )
    well_conditioned = bool(np.isfinite(cond) and cond < 20.0 and (not np.isfinite(corr) or abs(corr) < 0.98))
    resid_limit = max(_MIN_L3_RESIDUAL_FLOOR_MM, _MAX_L3_RESIDUAL_REL * signal_rms_mm)
    resid_ok = bool(np.isfinite(rms_mm) and signal_rms_mm >= _MIN_STEP_SENSITIVITY_MM and rms_mm <= resid_limit)
    c_std_limit = max(0.005, _MAX_RELATIVE_K_STD * max(c_struct_hat, mean_c_rope * max(k_rope_hat, 1e-6)))
    unc_ok = bool(
        np.isfinite(k_rope_std)
        and k_rope_hat > 0.0
        and (k_rope_std / k_rope_hat) <= _MAX_RELATIVE_K_STD
        and np.isfinite(c_struct_std)
        and c_struct_std <= c_std_limit
    )

    rejection_reason = None
    if not opt_ok:
        rejection_reason = "optimizer_failed"
    elif at_upper_bound:
        rejection_reason = "at_upper_bound"
    elif not well_conditioned:
        rejection_reason = "l1_l3_not_separated"
    elif not resid_ok:
        rejection_reason = "poor_fit_residual"
    elif not unc_ok:
        rejection_reason = "high_uncertainty"

    export_acceptable = rejection_reason is None
    return {
        "k_rope_hat": k_rope_hat,
        "k_rope_std": k_rope_std,
        "rope_stiffness_n": ea_est,
        "structural_compliance_mm_per_n": c_struct_hat,
        "structural_compliance_std_mm_per_n": c_struct_std,
        "corr_l1_l3": corr,
        "jacobian_cond": cond,
        "rms_mm": rms_mm,
        "signal_rms_mm": signal_rms_mm,
        "num_steps": int(len(obs_groups)),
        "num_traced_steps": num_traced_steps,
        "opt_success": opt_ok,
        "at_upper_bound": at_upper_bound,
        "identifiable": export_acceptable,
        "export_acceptable": export_acceptable,
        "rejection_reason": rejection_reason,
        "fixed_rope_ea": False,
    }
