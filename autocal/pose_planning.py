"""Sweep ranking by the information each candidate adds to the point-based fit.

A candidate sweep is scored by the effector positions it would visit, not by the
ellipse it would trace. Home length offsets are part of the parameter set, so a
candidate that leaves them indistinguishable from an anchor move scores low. For
a Hangprinter that favours sweeps with a shortened D line: with D at one length
every position lies on a single sphere around the D anchor.
"""
from __future__ import annotations

from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

from autocal.active_learning import SweepConfig
from autocal.range_information import (
    HOME_OFFSET_PRIOR_SIGMA_MM, point_informations, pose_information, pose_jacobian, project_pose_orthogonal, range_columns,
    sheave_friction_jacobian, with_fixed_estimate_uncertainty,
)
from autocal.range_model import StretchInputs, fit_point_positions, load_response

_CIRCLE_SAMPLES = 360
# A position counts as reachable while each of the sweep's lines carries at least
# this share of the largest pretension. 0.25 reproduces where recorded HP3 sweeps turn.
SWEEP_PRETENSION_SHARE = 0.25
# A position is planned only this share of each anchor's home distance away from it, or further.
ANCHOR_CLEARANCE_SHARE = 0.10


def _fixed_length_circle(anchors: np.ndarray, cfg: SweepConfig, angles: Optional[np.ndarray] = None) -> np.ndarray:
    """Positions that keep the sweep's fixed lines at their lengths, as a closed curve."""
    dimensions = anchors.shape[1]
    centres = anchors[list(cfg.fixed_anchors)]
    radii = np.linalg.norm(centres, axis=1) + np.asarray(cfg.fixed_deltas_mm, dtype=float)
    if angles is None:
        angles = np.linspace(-np.pi, np.pi, _CIRCLE_SAMPLES, endpoint=False)
    if dimensions == 2:
        if radii[0] <= 0.0:
            return np.zeros((0, 2))
        return centres[0] + radii[0] * np.stack([np.cos(angles), np.sin(angles)], axis=1)
    between = centres[1] - centres[0]
    distance = float(np.linalg.norm(between))
    if distance == 0.0:
        return np.zeros((0, 3))
    axis = between / distance
    along = (distance ** 2 + radii[0] ** 2 - radii[1] ** 2) / (2.0 * distance)
    radius_squared = radii[0] ** 2 - along ** 2
    if np.any(radii <= 0.0) or radius_squared <= 0.0:
        return np.zeros((0, 3))
    first = np.cross(axis, np.eye(3)[int(np.argmin(np.abs(axis)))])
    first /= np.linalg.norm(first)
    second = np.cross(axis, first)
    return (centres[0] + along * axis
            + np.sqrt(radius_squared) * (np.cos(angles)[:, None] * first + np.sin(angles)[:, None] * second))


def _reachable_positions(anchors, cfg, curve, min_pretension_share):
    to_anchor = anchors[None, :, :] - curve[:, None, :]
    clearance = np.linalg.norm(to_anchor, axis=2)
    lines = [*cfg.fixed_anchors, cfg.drive_anchor, cfg.sensor_anchor]
    reachable = np.all(clearance >= ANCHOR_CLEARANCE_SHARE * np.linalg.norm(anchors, axis=1), axis=1)
    reachable &= np.all(clearance[:, lines] > 0.0, axis=1)
    directions = to_anchor[reachable][:, lines] / clearance[reachable][:, lines, None]
    # The pretension is the one combination of line pulls that cancels out.
    pretension = np.linalg.svd(np.transpose(directions, (0, 2, 1)))[2][:, -1, :]
    pretension *= np.sign(np.sum(pretension, axis=1))[:, None]
    reachable[reachable] = np.min(pretension, axis=1) > min_pretension_share * np.max(pretension, axis=1)
    return reachable


def predict_sweep_positions(
    anchors: np.ndarray, cfg: SweepConfig, points: int, min_pretension_share: float,
) -> np.ndarray:
    """Effector positions a sweep would visit: where its fixed, drive and sensor lines can all pull."""
    anchors = np.asarray(anchors, dtype=float)
    curve = _fixed_length_circle(anchors, cfg)
    if curve.shape[0] == 0:
        return curve
    reachable = _reachable_positions(anchors, cfg, curve, min_pretension_share)
    # Start in the reachable stretch nearest home and stay on it.
    order = np.roll(np.arange(curve.shape[0]), -int(np.argmin(np.where(reachable, np.inf, 0.0))))
    reachable_ordered = reachable[order]
    if not np.any(reachable_ordered):
        return np.zeros((0, anchors.shape[1]))
    home_distance = np.where(reachable_ordered, np.linalg.norm(curve[order], axis=1), np.inf)
    nearest = int(np.argmin(home_distance))
    start, end = nearest, nearest
    while start > 0 and reachable_ordered[start - 1]:
        start -= 1
    while end < reachable_ordered.size - 1 and reachable_ordered[end + 1]:
        end += 1
    stretch = order[start:end + 1]
    if stretch.size < 2:
        return np.zeros((0, anchors.shape[1]))
    if stretch.size < points:
        step_rad = 2.0 * np.pi / _CIRCLE_SAMPLES
        start_rad = -np.pi + stretch[0] * step_rad
        end_rad = start_rad + (stretch.size - 1) * step_rad
        resampled = _fixed_length_circle(anchors, cfg, np.linspace(start_rad, end_rad, points))
        if not np.all(_reachable_positions(anchors, cfg, resampled, min_pretension_share)):
            # Reject the arc rather than joining points across a newly detected gap.
            return curve[:0]
        return resampled
    return curve[stretch[np.round(np.linspace(0, stretch.size - 1, points)).astype(int)]]


def schur_anchor_information(
    joint_info: np.ndarray,
    num_anchor_params: int,
    nuisance_prior_diag: Sequence[float],
) -> np.ndarray:
    """Schur-complement effective anchor information marginalizing out linear stretch nuisances.

    I_eff(a) = I_aa - I_ap (I_pp + Lambda_prior)^{-1} I_pa.
    Automatically zeroes out apparent z_D information that can be mimicked by rescaling stretch
    or motor force.
    """
    joint_info = np.asarray(joint_info, dtype=float)
    k = int(num_anchor_params)
    i_aa = joint_info[:k, :k]
    if joint_info.shape[0] <= k:
        return i_aa
    i_ap = joint_info[:k, k:]
    i_pp = joint_info[k:, k:] + np.diag(np.asarray(nuisance_prior_diag, dtype=float))
    return i_aa - i_ap @ np.linalg.solve(i_pp, i_ap.T)


def _candidate_stretch_basis(
    stretch_basis: StretchInputs,
    cfg: SweepConfig,
    num_points: int,
    num_anchors: int,
    *,
    force_scale: float = 1.0,
    base_sensor_force_n: Optional[float | np.ndarray] = None,
    extra_sensor_force_n: Optional[float] = None,
    max_extra_force_n: Optional[float] = None,
) -> dict:
    """Build a synthetic per-point stretch basis for a candidate (sweep, force_scale) action."""
    if base_sensor_force_n is None:
        base_sensor_force_n = float(np.median(stretch_basis["forces"])) if len(stretch_basis["forces"]) else 2.0
    base_arr = np.broadcast_to(np.asarray(base_sensor_force_n, dtype=float), (num_anchors,))
    sensors = np.full(num_points, int(cfg.sensor_anchor), dtype=int)
    # Match the two-direction collector: second half reverses drive/sensor roles.
    if num_points >= 2:
        sensors[num_points // 2:] = int(cfg.drive_anchor)
    forces = base_arr[sensors] * float(force_scale)
    known = np.full((num_points, num_anchors), np.nan)
    active = {*cfg.fixed_anchors, cfg.drive_anchor, cfg.sensor_anchor}
    if extra_sensor_force_n is not None and np.isfinite(extra_sensor_force_n) and extra_sensor_force_n > 0.0:
        ext_f = float(extra_sensor_force_n) * float(force_scale)
        if max_extra_force_n is not None and np.isfinite(max_extra_force_n):
            ext_f = min(float(max_extra_force_n), ext_f)
        for axis in range(num_anchors):
            if axis not in active:
                known[:, axis] = ext_f
    return {
        "model": stretch_basis["model"],
        "weight": stretch_basis.get("weight", 0.0),
        "passive": stretch_basis.get("passive", 0.0),
        "swivel": stretch_basis.get("swivel"),
        "sensors": sensors,
        "known": known,
        "forces": forces,
        # Line directions of an uncollected sweep are unknown, so plan without sheave friction.
        "sheave_friction_n": 0.0,
    }


def point_joint_stretch_information(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    positions: np.ndarray,
    *,
    machine_type: str,
    sigma_mm: float,
    stretch_basis: StretchInputs,
) -> np.ndarray:
    """Analytic joint Fisher information over (anchors, home_offsets, dk_grav, dalpha_sensor).

    Costs zero extra finite differences: the geometric and linear stretch nuisance columns
    (gravity compliance 1/EA and sensor-force compliance alpha/EA) are computed
    analytically and pose-eliminated together.
    """
    anchors = np.asarray(anchors, dtype=float)
    measured = np.isfinite(lengths_mm)
    num_anchors, dimensions = anchors.shape
    # Candidate positions and their range derivatives use the straight-line planning geometry.
    j_anchor, direction = range_columns(anchors, positions, measured, machine_type, num_anchors - dimensions)
    loads = load_response(anchors, positions, measured, stretch_basis)
    t_cmd = loads.nominal_n - loads.gravity_n
    cols = [loads.rope_mm_per_n * loads.gravity_n, loads.total_mm_per_n * t_cmd]
    b_psi = np.stack(cols, axis=2) * measured[:, :, None]
    j_full = np.concatenate([j_anchor, -b_psi], axis=2)
    j_proj = project_pose_orthogonal(direction, measured, j_full)
    return np.einsum("pnk,pnl->kl", j_proj, j_proj) / (sigma_mm ** 2)


def rank_candidates_force_aware(
    anchors: np.ndarray,
    *,
    machine_type: str,
    observed_lengths_mm: np.ndarray,
    candidates: Sequence[SweepConfig],
    points_per_sweep: int,
    sigma_mm: float,
    regularization: float,
    top_k: int,
    measure_extra_ranges: bool = False,
    observed_stretch=None,
    candidate_force_scales: Sequence[float] = (1.0,),
    base_sensor_force_n: Optional[float | np.ndarray] = None,
    base_extra_force_n: Optional[float] = None,
    max_extra_force_n: Optional[float] = None,
    effective_scale_fn: Optional[Callable[[SweepConfig, float], Optional[float]]] = None,
    nuisance_prior_sigma: Tuple[float, float] = (0.35, 0.35),
) -> List[Tuple[float, SweepConfig, float]]:
    """Rank (sweep, force_scale) candidates by Schur-complement Ds-optimal anchor information gain.

    When `observed_stretch` is provided, marginalizes out both gravity compliance (1/EA) and
    sensor-force compliance (alpha/EA) via the Schur complement so confounded single-force
    sweeps on the z_D <-> alpha/EA ridge no longer receive inflated scores. When
    `base_sensor_force_n` (and `base_extra_force_n`) are provided, candidates are evaluated at
    those exact intended Newtons rather than inferring a baseline from past recorded forces.
    When `effective_scale_fn` is provided, candidates are pre-ranked analytically and feasibility
    / force capping is evaluated lazily in ranked order with branch-and-bound early stopping.
    """
    anchors = np.asarray(anchors, dtype=float)
    num_anchors, dimensions = anchors.shape
    num_offsets = num_anchors - dimensions
    home_lengths = np.linalg.norm(anchors, axis=1)
    options = dict(machine_type=machine_type, sigma_mm=sigma_mm)
    basis = observed_stretch
    force_scales = tuple(float(s) for s in candidate_force_scales) or (1.0,)

    def _resolve_lazy(
        pre_ranked: List[Tuple[float, SweepConfig, float]],
        rescore_fn: Callable[[SweepConfig, float], Optional[float]],
    ) -> List[Tuple[float, SweepConfig, float]]:
        if effective_scale_fn is None:
            return pre_ranked[:top_k]
        verified: List[Tuple[float, SweepConfig, float]] = []
        seen_eff: dict[int, List[float]] = {}
        min_eval = max(int(top_k), 8)
        for upper_gain, cfg, req in pre_ranked:
            if len(verified) >= min_eval:
                verified.sort(key=lambda item: (round(item[0], 6), -item[2]), reverse=True)
                if verified[min(int(top_k), len(verified)) - 1][0] >= upper_gain + 1e-6:
                    break
            eff = effective_scale_fn(cfg, req)
            if eff is None or not np.isfinite(eff) or eff <= 0.0:
                continue
            eff_f = float(eff)
            prev_list = seen_eff.setdefault(id(cfg), [])
            if any(abs(eff_f - prev) <= 1e-3 for prev in prev_list):
                continue
            prev_list.append(eff_f)
            if abs(eff_f - req) <= 1e-4:
                gain = upper_gain
            else:
                gain = rescore_fn(cfg, eff_f)
                if gain is None or not np.isfinite(gain):
                    continue
            verified.append((float(gain), cfg, eff_f))
        verified.sort(key=lambda item: (round(item[0], 6), -item[2]), reverse=True)
        return verified[:top_k]

    if not isinstance(basis, dict) or basis.get("model") is None:
        base = pose_information(anchors, observed_lengths_mm, stretch=observed_stretch, **options)
        prior = np.full(base.shape[0], float(regularization))
        prior[base.shape[0] - num_offsets:] += 1.0 / HOME_OFFSET_PRIOR_SIGMA_MM ** 2
        base = base + np.diag(prior)
        base_logdet = np.linalg.slogdet(base)[1]
        gain_by_cfg: dict[int, float] = {}
        scored: List[Tuple[float, SweepConfig, float]] = []
        for cfg in candidates:
            positions = predict_sweep_positions(anchors, cfg, points_per_sweep, SWEEP_PRETENSION_SHARE)
            if positions.shape[0] == 0:
                continue
            lengths = np.linalg.norm(anchors[None, :, :] - positions[:, None, :], axis=2) - home_lengths
            active = [*cfg.fixed_anchors, cfg.drive_anchor, cfg.sensor_anchor]
            if not measure_extra_ranges:
                lengths[:, [axis for axis in range(num_anchors) if axis not in active]] = np.nan
            info_c = pose_information(anchors, lengths, positions=positions, **options)
            gain = float(np.linalg.slogdet(base + info_c)[1] - base_logdet)
            if np.isfinite(gain):
                gain_by_cfg[id(cfg)] = gain
                for scale in force_scales:
                    scored.append((gain, cfg, scale))
        scored.sort(key=lambda item: (round(item[0], 6), -item[2]), reverse=True)
        return _resolve_lazy(scored, lambda cfg, _s: gain_by_cfg.get(id(cfg)))

    # Joint observed information over (anchors, home_offsets, dk_grav, dalpha_sensor).
    obs_positions, _ = fit_point_positions(
        anchors, observed_lengths_mm, np.zeros(num_anchors), stretch=observed_stretch,
    )
    base_joint = point_joint_stretch_information(
        anchors, observed_lengths_mm, obs_positions,
        machine_type=machine_type, sigma_mm=sigma_mm, stretch_basis=basis,
    )
    num_geom = base_joint.shape[0] - 2
    prior_geom = np.full(num_geom, float(regularization))
    prior_geom[num_geom - num_offsets:] += 1.0 / HOME_OFFSET_PRIOR_SIGMA_MM ** 2
    base_joint[:num_geom, :num_geom] += np.diag(prior_geom)
    nuis_prior = [1.0 / (float(s) ** 2) for s in nuisance_prior_sigma]
    base_eff = schur_anchor_information(base_joint, num_geom, nuis_prior)
    base_logdet = float(np.linalg.slogdet(base_eff)[1])

    recorded_extra = np.asarray(basis["known"], dtype=float)
    extra_known = recorded_extra[np.isfinite(recorded_extra)]
    if base_extra_force_n is not None:
        extra_force = float(base_extra_force_n) if measure_extra_ranges else None
    else:
        extra_force = float(np.median(extra_known)) if (measure_extra_ranges and extra_known.size) else None
    if base_sensor_force_n is not None:
        base_sensor_force: float | np.ndarray = base_sensor_force_n
    else:
        base_sensor_force = float(np.min(basis["forces"])) if len(basis["forces"]) else 2.0

    geom_cache: dict[int, Tuple[np.ndarray, np.ndarray]] = {}

    def _score_candidate(cfg: SweepConfig, scale: float) -> Optional[float]:
        cached = geom_cache.get(id(cfg))
        if cached is None:
            return None
        positions, lengths = cached
        cand_basis = _candidate_stretch_basis(
            basis, cfg, positions.shape[0], num_anchors,
            force_scale=scale,
            base_sensor_force_n=base_sensor_force,
            extra_sensor_force_n=extra_force,
            max_extra_force_n=max_extra_force_n,
        )
        info_c = point_joint_stretch_information(
            anchors, lengths, positions,
            machine_type=machine_type, sigma_mm=sigma_mm, stretch_basis=cand_basis,
        )
        eff = schur_anchor_information(base_joint + info_c, num_geom, nuis_prior)
        gain = float(np.linalg.slogdet(eff)[1] - base_logdet)
        return gain if np.isfinite(gain) else None

    scored = []
    for cfg in candidates:
        positions = predict_sweep_positions(anchors, cfg, points_per_sweep, SWEEP_PRETENSION_SHARE)
        if positions.shape[0] == 0:
            continue
        lengths = np.linalg.norm(anchors[None, :, :] - positions[:, None, :], axis=2) - home_lengths
        active = [*cfg.fixed_anchors, cfg.drive_anchor, cfg.sensor_anchor]
        if not measure_extra_ranges:
            lengths[:, [axis for axis in range(num_anchors) if axis not in active]] = np.nan
        geom_cache[id(cfg)] = (positions, lengths)
        for scale in force_scales:
            gain = _score_candidate(cfg, scale)
            if gain is not None:
                scored.append((gain, cfg, scale))
    # Prefer lower force on near-ties so hysteresis does not pre-stretch lines unnecessarily.
    scored.sort(key=lambda item: (round(item[0], 6), -item[2]), reverse=True)
    return _resolve_lazy(scored, _score_candidate)


def rank_candidates_pose_information(
    anchors: np.ndarray,
    *,
    machine_type: str,
    observed_lengths_mm: np.ndarray,
    candidates: Sequence[SweepConfig],
    points_per_sweep: int,
    sigma_mm: float,
    regularization: float,
    top_k: int,
    measure_extra_ranges: bool = False,
    observed_stretch=None,
) -> List[Tuple[float, SweepConfig]]:
    """Rank candidates by the gain in log-determinant of the point-fit information.

    Uses Schur-complement Ds-optimal scoring automatically when `observed_stretch` is supplied.
    """
    ranked = rank_candidates_force_aware(
        anchors,
        machine_type=machine_type,
        observed_lengths_mm=observed_lengths_mm,
        candidates=candidates,
        points_per_sweep=points_per_sweep,
        sigma_mm=sigma_mm,
        regularization=regularization,
        top_k=top_k,
        measure_extra_ranges=measure_extra_ranges,
        observed_stretch=observed_stretch,
        candidate_force_scales=(1.0,),
    )
    return [(score, cfg) for score, cfg, _ in ranked]
