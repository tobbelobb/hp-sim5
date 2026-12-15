"""Golub-Pereyra Variable Projection (VarPro) for quasi-static cable stretch and real-world nuisances.

Static equilibrium is linear in cable tensions, so elastic stretch splits cleanly into a
gravity-driven part (proportional to 1/EA) and a sensor-force-driven part (proportional to
alpha_m / EA and periodic cogging / EA).
Retained peak-load line compliance hysteresis also enters the pose-eliminated range residual
linearly.

Eliminating these nuisance parameters analytically in a closed-form inner linear solve inside
the outer geometric least-squares loop:
  1. Adds zero finite-difference dimensions to the outer optimizer.
  2. Exposes whether true EA (1/EA via gravity mg) actually separated from motor force scale
     (alpha / EA) before exporting stiffness to config.g.
  3. Protects anchor geometry against wrong configured stiffness, motor cogging, line
     compliance hysteresis.
"""
from __future__ import annotations

from typing import Dict, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import least_squares

from autocal.flex import _rope_compliance
from autocal.swivel_pulley import line_geometry
from autocal.pose_observations import PoseObservations, dataset_stretch
from autocal.range_model import fit_point_positions, force_superposition, load_response
from autocal.range_information import geometric_jacobian, project_pose_orthogonal
from autocal.pose_fit import HOME_OFFSET_PRIOR_SIGMA_MM, REJECT_SCALES, _at_far_bound, robust_loss
from autocal.theoretical_ellipse import (
    anchor_opt_vec_to_matrix,
    anchors_matrix_to_opt_vec,
    get_anchor_opt_bounds,
)

# Prior sigmas for dimensionless/physical nuisance deviations around nominal config.g values.
PRIOR_K_SIGMA = 0.35
PRIOR_ALPHA_SPLIT_SIGMA = 0.35
PRIOR_RIPPLE_N_SIGMA = 1.5
PRIOR_HYST_SIGMA = 0.6

# Safety gates: skip VarPro when the nominal fit is already near-exact, and only enable extra
# hysteresis blocks when residual exceeds the noise floor and drops substantially.
_EXACT_BASELINE_RMS_MM = 0.015
_EXTRA_NUISANCE_RMS_FLOOR_MM = 0.015
_MIN_NUIS_SCALE_MM = 0.003
_MIN_ROBUST_SCALE_MM = 0.02
_K_BOUNDS = (0.45, 2.2)
_MAX_K_POSTERIOR_RATIO = 0.70
_PERIODS = np.arange(1, 401)


def dataset_stretch_basis(
    dataset: dict,
    *,
    use_noise_mean: bool = True,
    spring_k_multiplier: float = 1.0,
    sheave_friction_n: float = 0.0,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
) -> Optional[Dict[str, object]]:
    """Observed stretch plus the encoder phases and sweep groups used by VarPro."""
    stretch = dataset_stretch(
        dataset, require_pose_evidence=False, spring_k_multiplier=spring_k_multiplier,
        sheave_friction_n=sheave_friction_n, structural_compliance_mm_per_n=structural_compliance_mm_per_n,
        rope_stiffness_n=rope_stiffness_n,
    )
    if stretch is None:
        return None
    angles, sweeps = _encoder_phases(dataset, use_noise_mean)
    # Older analysis scripts inspect the linear basis directly.
    vec = stretch["model"]._arrays_for(int(dataset["num_anchors"]))
    return {**stretch, "angles": angles, "sweep_idx": sweeps, "ea_cfg": stretch["model"].effective_stiffness_n(0),
            **{name: vec[name].copy() for name in ("ma", "guy", "strands", "c_struct")}}


def _encoder_phases(dataset, use_noise_mean):
    n = int(dataset["num_anchors"])
    rows = [(i, point) for i, sweep in enumerate(dataset.get("sweeps", [])) for point in sweep.get("data_points", [])]
    angles = np.full((len(rows), n), np.nan)
    for row, (_, point) in enumerate(rows):
        raw = point.get("mu") if use_noise_mean else None
        if raw is None:
            raw = point.get("raw_angles_deg")
        if raw is not None and len(raw) == n:
            angles[row] = np.deg2rad(np.asarray(raw, dtype=float))
    return angles, np.array([i for i, _ in rows], dtype=int)


def static_tension_superposition(anchors, positions, measured, basis, *, force_scale=1.0):
    """Gravity, command and total tension components in the historical tuple order."""
    measured = np.asarray(measured, dtype=bool)
    dist, directions = line_geometry(anchors, positions, swivel=basis.get("swivel"))
    gravity, unit, known, nominal = force_superposition(directions, measured, basis, force_scale=force_scale)
    _, _, total = compliance_basis_components(dist, basis)
    return dist, directions, gravity, unit, known, nominal, total


def compliance_basis_components(dist, basis):
    """Rope, structural and total axis compliances for an explicit linear analysis basis."""
    if "ma" not in basis:
        model = basis["model"]
        rope, total = model.span_compliance_components(dist, reference_ea_n=model.effective_stiffness_n(0))
        return rope, np.broadcast_to(model._arrays_for(dist.shape[1])["c_struct"], rope.shape).copy(), total
    ma = np.asarray(basis["ma"], dtype=float)
    stiffness = float(basis["ea_cfg"]) * ma**2 * np.asarray(basis["strands"], dtype=float)
    rope = _rope_compliance(np.asarray(dist, dtype=float), ma, np.asarray(basis["guy"], dtype=float), stiffness)
    structural = np.broadcast_to(np.asarray(basis.get("c_struct", 0.0), dtype=float), rope.shape).copy()
    return rope, structural, rope + structural


def _robust_mad_scale(values: np.ndarray, floor: float) -> float:
    return max(1.4826 * float(np.median(np.abs(values - np.median(values)))), floor)


def _posterior_cov(
    j_geom_m: np.ndarray,
    x_nuis_m: np.ndarray,
    row_sqrt_w: Optional[np.ndarray],
    sigma: float,
    num_anchor_params: int,
    num_offsets: int,
    nuis_prior_inv: Sequence[float],
) -> np.ndarray:
    jac = np.hstack([j_geom_m, -x_nuis_m])
    if row_sqrt_w is not None:
        jac = jac * row_sqrt_w[:, None]
    info = (jac.T @ jac) / (sigma ** 2)
    prior = np.r_[
        np.full(num_anchor_params, 1e-6),
        np.full(num_offsets, 1.0 / HOME_OFFSET_PRIOR_SIGMA_MM ** 2),
        np.asarray(nuis_prior_inv, dtype=float) ** 2,
    ]
    return np.linalg.pinv(info + np.diag(prior))


def _detect_ripple_period(
    r0: np.ndarray,
    j_geom: np.ndarray,
    t_unit: np.ndarray,
    known: np.ndarray,
    g: np.ndarray,
    angles: np.ndarray,
    direction: np.ndarray,
    measured: np.ndarray,
    groups: np.ndarray,
    kept: np.ndarray,
    sensor_motors: np.ndarray,
) -> Optional[Tuple[int, float]]:
    """Fast blind spatial-harmonic scan (1..400 periods/turn) validated by leave-one-sweep-out CV."""
    num_points, n = measured.shape
    num_motors = len(sensor_motors)
    if num_motors == 0 or not np.all(np.isfinite(angles[kept][:, sensor_motors])) or len(np.unique(groups[kept])) < 4:
        return None

    b_force = np.stack([t_unit[:, :, m] * np.isfinite(known[:, m])[:, None] * g for m in sensor_motors], axis=2)
    a_force = project_pose_orthogonal(direction, measured, b_force)
    mask = (kept[:, None] & measured).ravel()
    y = r0.ravel()[mask]
    g_mat = j_geom.reshape(-1, j_geom.shape[2])[mask]
    a_f = a_force.reshape(-1, num_motors)[mask]
    pt_idx = np.repeat(np.arange(num_points), n)[mask]
    grp = groups[pt_idx]
    theta = (angles[pt_idx][:, sensor_motors]) % (2.0 * np.pi)
    sc = _robust_mad_scale(y, _MIN_ROBUST_SCALE_MM)
    w = 1.0 / np.sqrt(1.0 + (y / (3.0 * sc)) ** 2)

    def scan_candidates(sel: np.ndarray, cand_periods: np.ndarray) -> Tuple[np.ndarray, float]:
        gw, yw = g_mat[sel] * w[sel, None], y[sel] * w[sel]
        u, sv, _ = np.linalg.svd(gw, full_matrices=False)
        u = u[:, sv > 1e-6 * sv[0]] if sv.size else u
        yr = yw - u @ (u.T @ yw)
        af_w, th_s = a_f[sel] * w[sel, None], theta[sel]
        gains = np.empty(len(cand_periods))
        for start in range(0, len(cand_periods), 50):
            ps = cand_periods[start:start + 50]
            ph = th_s[:, :, None] * ps[None, None, :]
            h_blk = np.concatenate([af_w[:, :, None] * np.sin(ph), af_w[:, :, None] * np.cos(ph)], axis=1).transpose(0, 2, 1)
            flat = h_blk.reshape(len(yr), -1)
            proj = (flat - u @ (u.T @ flat)).reshape(h_blk.shape)
            lhs = np.einsum("rhi,rhj->hij", proj, proj) + 1e-6 * np.eye(2 * num_motors)
            rhs = np.einsum("rhi,r->hi", proj, yr)
            beta = np.linalg.solve(lhs, rhs[..., None])[..., 0]
            gains[start:start + 50] = np.einsum("hi,hi->h", rhs, beta)
        return gains, float(yr @ yr)

    scores_all, denom_all = scan_candidates(np.ones(len(y), dtype=bool), _PERIODS)
    top_idx = np.argsort(scores_all)[-8:][::-1]
    full_period = int(_PERIODS[top_idx[0]])
    if float(scores_all[top_idx[0]]) / max(denom_all, 1e-12) < 0.35:
        return None

    top_cands = _PERIODS[top_idx]
    uniq = np.unique(grp)
    ph_full = theta * full_period
    h_full = np.concatenate([a_f * np.sin(ph_full), a_f * np.cos(ph_full)], axis=1)
    reg = np.r_[np.full(g_mat.shape[1], 1e-10), np.full(2 * num_motors, 1e-5)]
    base_sse = corr_sse = 0.0
    agree = 0
    for g_id in uniq:
        tr = grp != g_id
        te = ~tr
        fold_gains, _ = scan_candidates(tr, top_cands)
        agree += int(int(top_cands[int(np.argmax(fold_gains))]) == full_period)
        gw, yw = g_mat[tr] * w[tr, None], y[tr] * w[tr]
        b0 = np.linalg.lstsq(gw, yw, rcond=1e-6)[0]
        x_tr = np.hstack([g_mat[tr], h_full[tr]]) * w[tr, None]
        b1 = np.linalg.solve(x_tr.T @ x_tr + np.diag(reg), x_tr.T @ yw)
        base_sse += float(np.sum((y[te] - g_mat[te] @ b0) ** 2))
        corr_sse += float(np.sum((y[te] - np.hstack([g_mat[te], h_full[te]]) @ b1) ** 2))

    cv_gain = 1.0 - corr_sse / max(base_sse, 1e-12)
    required_agree = len(uniq) if len(uniq) <= 10 else max(len(uniq) - 1, int(np.ceil(0.85 * len(uniq))))
    return (full_period, float(cv_gain)) if (agree >= required_agree and cv_gain >= 0.65) else None


def stretch_identifiability_diagnostics(
    anchors: np.ndarray,
    positions: np.ndarray,
    measured: np.ndarray,
    basis: dict,
    *,
    machine_type: str,
    num_offsets: int,
    sigma_mm: float,
    kept: Optional[np.ndarray] = None,
    active_a: Optional[np.ndarray] = None,
    active_prior_inv: Optional[np.ndarray] = None,
    k_grav_hat: Optional[float] = 1.0,
    k_sensor_hat: Optional[float] = None,
    has_gravity: bool = True,
    split_alpha: bool = True,
    lev_weights: Optional[np.ndarray] = None,
) -> Dict[str, object]:
    """Diagnose whether true EA (via gravity mg) separated from motor force scale alpha."""
    sigma = max(float(sigma_mm), _MIN_NUIS_SCALE_MM)
    mask_pts = np.ones(len(positions), dtype=bool) if kept is None else np.asarray(kept, dtype=bool)
    mask = (mask_pts[:, None] & measured).ravel()
    row_sqrt_w = (
        np.repeat(np.sqrt(np.maximum(np.asarray(lev_weights, dtype=float), 0.0)), anchors.shape[0])[mask]
        if lev_weights is not None else None
    )

    loads = load_response(anchors, positions, measured, basis)
    direction = -loads.directions * measured[:, :, None]
    j_geom, _ = geometric_jacobian(
        anchors, positions, measured, machine_type, num_offsets, swivel=basis.get("swivel")
    )
    num_geom = j_geom.shape[2]
    num_anchor_params = num_geom - num_offsets
    j_geom_m = j_geom.reshape(-1, num_geom)[mask]

    # Gravity-vs-sensor split: col 0 = dk_grav (rope 1/EA via gravity), col 1 = dalpha_sensor (on total compliance).
    pos_mask = (loads.nominal_n > 0.0).astype(float)
    b_split = np.stack([
        loads.rope_mm_per_n * loads.gravity_n * pos_mask,
        loads.total_mm_per_n * (loads.nominal_n - loads.gravity_n) * pos_mask,
    ], axis=2) * measured[:, :, None]
    a_split_m = project_pose_orthogonal(direction, measured, b_split).reshape(-1, 2)[mask]
    cov_split = _posterior_cov(
        j_geom_m, a_split_m, row_sqrt_w, sigma, num_anchor_params, num_offsets,
        (1.0 / PRIOR_K_SIGMA, 1.0 / PRIOR_ALPHA_SPLIT_SIGMA),
    )
    ea_grav_std = float(np.sqrt(max(cov_split[num_geom, num_geom], 0.0)))
    alpha_sensor_std = float(np.sqrt(max(cov_split[num_geom + 1, num_geom + 1], 0.0)))

    if active_a is not None and active_a.shape[2] > 0:
        x_nuis = active_a.reshape(-1, active_a.shape[2])[mask]
        cov_act = _posterior_cov(
            j_geom_m, x_nuis, row_sqrt_w, sigma, num_anchor_params, num_offsets, active_prior_inv,
        )
        if split_alpha and has_gravity and active_a.shape[2] >= 2:
            c_grav = cov_act[num_geom, num_geom]
            c_sens = c_grav + cov_act[num_geom + 1, num_geom + 1] + 2.0 * cov_act[num_geom, num_geom + 1]
            ea_grav_std = max(ea_grav_std, float(np.sqrt(max(c_grav, 0.0))))
            k_joint_std = float(np.sqrt(max(c_sens, 0.0)))
        else:
            k_joint_std = float(np.sqrt(max(cov_act[num_geom, num_geom], 0.0)))
        svals = np.linalg.svd(x_nuis, compute_uv=False).tolist()
    else:
        k_joint_std = alpha_sensor_std
        svals = np.linalg.svd(a_split_m, compute_uv=False).tolist()

    k_sensor_eff = float(1.0 if (k_sensor_hat is None and k_grav_hat is None) else (k_grav_hat if k_sensor_hat is None else k_sensor_hat))
    ea_separated = bool(split_alpha and has_gravity and ea_grav_std < min(0.5 * PRIOR_K_SIGMA, 0.10))
    k_grav_out = float(k_grav_hat) if (split_alpha and has_gravity and k_grav_hat is not None) else None
    ea_estimated_n = float(basis["model"].effective_stiffness_n(0) / k_grav_out) if (k_grav_out is not None and k_grav_out > 0.0) else None
    alpha_hat = float(k_sensor_eff / k_grav_out) if (k_grav_out is not None and k_grav_out > 0.0) else None
    return {
        "k_hat": k_sensor_eff, "k_grav_hat": k_grav_out, "k_sensor_hat": k_sensor_eff,
        "alpha_hat": alpha_hat, "k_joint_std": k_joint_std, "ea_estimated_n": ea_estimated_n,
        "ea_grav_std": ea_grav_std, "alpha_sensor_std": alpha_sensor_std,
        "ea_separated_for_config_g": ea_separated, "nuisance_singular_values": [float(v) for v in svals],
    }


def _estimate_force_leverage_weights(
    r_corr: np.ndarray,
    leverage: np.ndarray,
    kept: np.ndarray,
) -> Optional[np.ndarray]:
    """Return heteroscedastic weights downweighting force-amplified poses under random friction."""
    if int(np.sum(kept)) < 20:
        return None
    lev_k = leverage[kept]
    if float(np.percentile(lev_k, 80)) <= 1.4 * max(float(np.percentile(lev_k, 20)), 1e-9):
        return None
    pt_misfit = np.linalg.norm(r_corr, axis=1)
    hi = kept & (leverage >= np.percentile(lev_k, 70))
    lo = kept & (leverage <= np.percentile(lev_k, 30))
    s_hi = float(np.median(pt_misfit[hi]))
    s_lo = float(np.median(pt_misfit[lo]))
    l_hi = float(np.median(leverage[hi]))
    l_lo = float(np.median(leverage[lo]))
    # Only activate when high-leverage points actually show materially larger random residuals.
    if s_hi <= 1.35 * max(s_lo, _MIN_ROBUST_SCALE_MM) or l_hi <= 1.2 * max(l_lo, 1e-9):
        return None
    sigma_f_sq = max(0.0, (s_hi ** 2 - s_lo ** 2) / max(l_hi ** 2 - l_lo ** 2, 1e-9))
    sigma_e_sq = max(_MIN_ROBUST_SCALE_MM ** 2, s_lo ** 2 - sigma_f_sq * (l_lo ** 2))
    var_p = sigma_e_sq + sigma_f_sq * (leverage ** 2)
    return float(np.median(var_p[kept])) / var_p


def _solve_varpro_inner(
    r0: np.ndarray,
    a_mat: np.ndarray,
    p_inv: np.ndarray,
    nuis_scale: float,
    w_pt: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Solve the regularized weighted VarPro inner problem:
        min_psi sum_p w_pt[p] * ||r0[p] - A[p] @ psi||^2 + ||(nuis_scale * p_inv) * psi||^2.
    Uses sqrt(w_pt) so the normal equations Xw.T @ Xw apply statistical weights `w_pt`
    (matching the outer objective's sqrt(lev_weights) residual scaling).
    """
    q = a_mat.shape[2]
    if q == 0:
        return r0, np.zeros(0), np.zeros(0)
    n = r0.shape[1]
    y = r0.ravel()
    x_mat = a_mat.reshape(-1, q)
    if w_pt is not None:
        sqrt_w = np.sqrt(np.maximum(np.repeat(w_pt, n), 0.0))
        xw, yw = x_mat * sqrt_w[:, None], y * sqrt_w
    else:
        xw, yw = x_mat, y
    lam = (nuis_scale * p_inv) ** 2
    psi = np.linalg.solve(xw.T @ xw + np.diag(lam), xw.T @ yw)
    r_corr = (y - x_mat @ psi).reshape(r0.shape)
    prior_res = (nuis_scale * p_inv) * psi
    return r_corr, psi, prior_res


def fit_pose_varpro(
    dataset: dict,
    baseline: dict,
    *,
    use_noise_mean: bool = True,
    allow_ripple: bool = True,
    fixed_ripple_period: Optional[int] = None,
    allow_real_world_nuisance: bool = True,
    home_offset_prior_sigma_mm: float = HOME_OFFSET_PRIOR_SIGMA_MM,
    spring_k_multiplier: float = 1.0,
    sheave_friction_n: float = 0.0,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
) -> Optional[Dict[str, object]]:
    """Refine a baseline point fit with guarded Golub-Pereyra VarPro over stretch & nuisances.

    Returns an upgraded fit dict (same keys as fit_pose_least_squares plus `varpro` diagnostics),
    or None if the baseline is already exact or VarPro is not supported / fails safety guards.
    """
    if not _can_refine(baseline):
        return None
    stretch = dataset_stretch(
        dataset, spring_k_multiplier=spring_k_multiplier,
        sheave_friction_n=sheave_friction_n, structural_compliance_mm_per_n=structural_compliance_mm_per_n,
        rope_stiffness_n=rope_stiffness_n, require_pose_evidence=False,
        winding_anchors=getattr(baseline.get("physical_model"), "winding_anchors", None),
    )
    observations = PoseObservations.from_dataset(dataset, stretch, use_noise_mean=use_noise_mean)
    return refine_pose_varpro(
        dataset, baseline, observations, use_noise_mean=use_noise_mean, allow_ripple=allow_ripple,
        fixed_ripple_period=fixed_ripple_period, allow_real_world_nuisance=allow_real_world_nuisance,
        home_offset_prior_sigma_mm=home_offset_prior_sigma_mm,
    )


def _can_refine(baseline):
    rms = float(baseline.get("rms_mm", np.nan))
    return (baseline.get("success") and baseline.get("stretch_corrected")
            and np.isfinite(rms) and rms >= _EXACT_BASELINE_RMS_MM)


def refine_pose_varpro(dataset, baseline, observations: PoseObservations, *, use_noise_mean, allow_ripple,
                       fixed_ripple_period, home_offset_prior_sigma_mm, allow_real_world_nuisance=True):
    """Refine the same material and range observations used by the baseline fit."""
    machine_type, d = observations.machine_type, observations.dimensions
    lengths, basis = observations.lengths_mm, observations.stretch
    num_points, n = lengths.shape
    if not _can_refine(baseline) or basis is None or num_points < n + d + 2:
        return None
    rms_base = float(baseline["rms_mm"])
    measured = np.isfinite(lengths)
    num_sweeps = len(dataset.get("sweeps", []))
    sweep_idx = observations.sweep_index
    angles, _ = _encoder_phases(dataset, use_noise_mean)
    cmd_mat = basis["known"].copy()
    cmd_mat[np.arange(num_points), basis["sensors"]] = basis["forces"]
    sensor_motors = np.flatnonzero(np.isfinite(cmd_mat).any(axis=0))

    fit_home_offsets = bool(baseline.get("fit_home_offsets", False)) and not baseline.get("home_offsets_skipped")
    num_offsets = n - d if fit_home_offsets else 0
    offset_lines = list(range(n - num_offsets, n))
    anchor_lb, anchor_ub = get_anchor_opt_bounds(machine_type, n, d)
    num_anchor_params = anchor_lb.size

    kept_init = np.ones(num_points, dtype=bool)
    rejected_base = baseline.get("rejected_points")
    if rejected_base is not None and len(rejected_base):
        kept_init[np.asarray(rejected_base, dtype=int)] = False

    a0, o0 = np.asarray(baseline["anchors"], dtype=float), np.asarray(baseline["home_offsets_mm"], dtype=float)
    pos0, abs0 = fit_point_positions(a0, lengths, o0, stretch=basis)
    loads0 = load_response(a0, pos0, measured, basis)
    r0_base = np.where(measured, loads0.distances_mm - abs0, 0.0)
    j_geom0, dir0 = geometric_jacobian(a0, pos0, measured, machine_type, num_offsets, swivel=basis.get("swivel"))
    has_gravity = bool(basis["weight"] > 0.0 and np.max(np.abs(loads0.gravity_n)) > 1e-6)

    def build_blocks(anchors: np.ndarray, offsets: np.ndarray, kept_mask: Optional[np.ndarray], active_blocks: Tuple[str, ...]):
        used = lengths if kept_mask is None else np.where(kept_mask[:, None], lengths, np.nan)
        meas = np.isfinite(used)
        positions, abs_corr = fit_point_positions(anchors, used, offsets, stretch=basis)
        loads = load_response(anchors, positions, meas, basis)
        t_grav, t_nom = loads.gravity_n, loads.nominal_n
        g_rope, g_total = loads.rope_mm_per_n, loads.total_mm_per_n
        direction = -loads.directions * meas[:, :, None]
        r0 = np.where(meas, loads.distances_mm - abs_corr, 0.0)
        t_sens = loads.per_command[np.arange(num_points), :, basis["sensors"]]
        leverage = np.linalg.norm(
            project_pose_orthogonal(direction, meas, (t_sens * g_total * meas)[:, :, None])[:, :, 0], axis=1
        )

        cols, p_inv, names = [], [], []
        def add_col(col, prior_sigma, name):
            cols.append(col)
            p_inv.append(1.0 / prior_sigma)
            names.append(name)

        if "k" in active_blocks:
            pos_mask = (t_nom > 0.0).astype(float)
            if has_gravity and "alpha_split" in active_blocks:
                add_col(g_rope * t_nom * pos_mask, PRIOR_K_SIGMA, "dk_grav")
                add_col(g_total * (t_nom - t_grav) * pos_mask, PRIOR_ALPHA_SPLIT_SIGMA, "dalpha_scale")
            else:
                add_col(g_rope * np.maximum(t_nom, 0.0), PRIOR_K_SIGMA, "dk_common")
        if "ripple" in active_blocks and ripple_period is not None:
            ph = (angles % (2.0 * np.pi)) * ripple_period
            for m in sensor_motors:
                base_col = loads.per_command[:, :, m] * np.isfinite(loads.known_n[:, m]).astype(float)[:, None] * g_total
                add_col(base_col * np.sin(ph[:, m])[:, None], PRIOR_RIPPLE_N_SIGMA, f"rip_s_m{m}")
                add_col(base_col * np.cos(ph[:, m])[:, None], PRIOR_RIPPLE_N_SIGMA, f"rip_c_m{m}")
        if "hyst" in active_blocks:
            t_pos = np.maximum(t_nom, 0.0)
            add_col(g_rope * (np.maximum.accumulate(t_pos, axis=0) - t_pos), PRIOR_HYST_SIGMA, "dhyst_ret")

        if not cols:
            return r0, np.zeros((num_points, n, 0)), np.zeros(0), names, positions, meas, leverage
        a_mat = project_pose_orthogonal(direction, meas, np.stack(cols, axis=2) * meas[:, :, None])
        return r0, a_mat, np.asarray(p_inv, dtype=float), names, positions, meas, leverage

    ripple_period: Optional[int] = fixed_ripple_period
    ripple_cv_gain: Optional[float] = None
    if ripple_period is None and allow_ripple:
        _, a_k0, _, _, _, _, _ = build_blocks(a0, o0, None, ("k", "alpha_split") if has_gravity else ("k",))
        detected = _detect_ripple_period(
            r0_base, np.concatenate([j_geom0, -a_k0], axis=2), loads0.per_command, loads0.known_n,
            loads0.total_mm_per_n, angles, dir0, measured, sweep_idx, kept_init, sensor_motors,
        )
        if detected is not None:
            ripple_period, ripple_cv_gain = detected

    active_list = ["k"] + (["ripple"] if ripple_period is not None else [])
    mask_f = (kept_init[:, None] & measured).ravel()
    y_lin = r0_base.ravel()[mask_f]
    g_lin = j_geom0.reshape(-1, j_geom0.shape[2])[mask_f]
    sc0 = _robust_mad_scale(y_lin, _MIN_ROBUST_SCALE_MM)

    def _lin_fit(blocks: Sequence[str]) -> Tuple[float, float, np.ndarray]:
        _, a_c, p_c, _, _, _, _ = build_blocks(a0, o0, None, tuple(blocks))
        x_mat = np.hstack([g_lin, a_c.reshape(-1, a_c.shape[2])[mask_f]])
        reg = np.r_[np.full(g_lin.shape[1], 1e-10), (sc0 * p_c) ** 2]
        res = y_lin - x_mat @ np.linalg.solve(x_mat.T @ x_mat + np.diag(reg), x_mat.T @ y_lin)
        sse = float(np.sum(res ** 2))
        return float(np.sqrt(sse / max(int(np.sum(kept_init)), 1))), sse, res

    if allow_real_world_nuisance and num_sweeps >= 4:
        cur_rms, cur_sse, _ = _lin_fit(active_list)
        if cur_rms > _EXTRA_NUISANCE_RMS_FLOOR_MM and cur_sse > 0.0:
            if 1.0 - _lin_fit([*active_list, "hyst"])[1] / cur_sse >= 0.25:
                active_list.append("hyst")

    ea_sep_threshold = min(0.5 * PRIOR_K_SIGMA, 0.10)
    if has_gravity:
        cur_rms, cur_sse, res_lin = _lin_fit(active_list)
        diag0 = stretch_identifiability_diagnostics(
            a0, pos0, measured, basis, machine_type=machine_type, num_offsets=num_offsets,
            sigma_mm=_robust_mad_scale(res_lin, _MIN_NUIS_SCALE_MM), kept=kept_init, has_gravity=True, split_alpha=True,
        )
        split_needed = (
            diag0["ea_grav_std"] < ea_sep_threshold
            or (cur_rms > _EXTRA_NUISANCE_RMS_FLOOR_MM and cur_sse > 0.0
                and 1.0 - _lin_fit([*active_list, "alpha_split"])[1] / cur_sse >= 0.25)
        )
        if split_needed:
            active_list.append("alpha_split")

    active_blocks = tuple(active_list)

    def unpack(x: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        anchors = anchor_opt_vec_to_matrix(x[:num_anchor_params], machine_type, n, d)
        offsets = np.zeros(n)
        offsets[offset_lines] = x[num_anchor_params:num_anchor_params + num_offsets]
        return anchors, offsets

    start = np.concatenate([np.clip(anchors_matrix_to_opt_vec(a0, machine_type), anchor_lb, anchor_ub), o0[offset_lines]])
    bounds = (
        np.concatenate([anchor_lb, np.full(num_offsets, -np.inf)]),
        np.concatenate([anchor_ub, np.full(num_offsets, np.inf)]),
    )
    x_scale = np.concatenate([np.full(num_anchor_params, 100.0), np.ones(num_offsets)])

    def _run_varpro_solve(blocks: Tuple[str, ...], x_start: np.ndarray):
        _, _, _, c_names, _, _, _ = build_blocks(a0, o0, None, blocks)
        num_prior = num_offsets + len(c_names)
        split_alpha = bool(has_gravity and "alpha_split" in blocks)

        def _weighted_inner(r0, a_mat, p_inv, nuis_scale, pt_weights, lev_weights):
            w_in = pt_weights if lev_weights is None else (lev_weights if pt_weights is None else pt_weights * lev_weights)
            r_corr, psi, prior_res = _solve_varpro_inner(r0, a_mat, p_inv, nuis_scale, w_pt=w_in)
            eff_r = r_corr * np.sqrt(lev_weights)[:, None] if lev_weights is not None else r_corr
            return r_corr, eff_r, psi, prior_res

        def residuals_fn(x, prior_weight, nuis_scale, kept=None, pt_weights=None, lev_weights=None):
            anchors, offsets = unpack(x)
            r0, a_mat, p_inv, _, _, _, _ = build_blocks(anchors, offsets, kept, blocks)
            _, eff_r, _, prior_res = _weighted_inner(r0, a_mat, p_inv, nuis_scale, pt_weights, lev_weights)
            return np.concatenate([eff_r.ravel(), offsets[offset_lines] * prior_weight, prior_res])

        fit_res = least_squares(
            residuals_fn, x_start, args=(_MIN_ROBUST_SCALE_MM / home_offset_prior_sigma_mm, 0.05),
            bounds=bounds, x_scale=x_scale, loss=robust_loss("soft_l1", num_prior), f_scale=1.0, max_nfev=80,
        )

        kept, scale, nuis_scale = np.ones(num_points, dtype=bool), 0.05, 0.05
        pt_weights, lev_weights = np.ones(num_points), None
        for _ in range(3):
            r0, a_mat, p_inv, _, _, _, lev = build_blocks(*unpack(fit_res.x), kept, blocks)
            r_corr, _, _, _ = _weighted_inner(r0, a_mat, p_inv, nuis_scale, pt_weights * kept, None)
            lev_weights = _estimate_force_leverage_weights(r_corr, lev, kept) if allow_real_world_nuisance else None
            eff_r = r_corr * np.sqrt(lev_weights)[:, None] if lev_weights is not None else r_corr
            lr = eff_r[kept][measured[kept]]
            mad = _robust_mad_scale(lr, 0.0)
            scale, nuis_scale = max(mad, _MIN_ROBUST_SCALE_MM), max(mad, _MIN_NUIS_SCALE_MM)
            pt_weights = 1.0 / (1.0 + (np.linalg.norm(eff_r, axis=1) / (3.0 * scale)) ** 2)
            fit_res = least_squares(
                residuals_fn, fit_res.x,
                args=(scale / home_offset_prior_sigma_mm, nuis_scale, kept, pt_weights * kept, lev_weights),
                bounds=bounds, x_scale=x_scale, loss=robust_loss("arctan", num_prior), f_scale=3.0 * scale, max_nfev=60,
            )
            r0, a_mat, p_inv, _, _, _, _ = build_blocks(*unpack(fit_res.x), None, blocks)
            _, eff_r, _, _ = _weighted_inner(r0, a_mat, p_inv, nuis_scale, pt_weights * kept, lev_weights)
            within = np.linalg.norm(eff_r, axis=1) <= REJECT_SCALES * scale
            if np.array_equal(within, kept) or within.mean() < 0.5:
                break
            kept = within

        anchors_final, offsets_final = unpack(fit_res.x)
        r0, a_mat, p_inv, col_names, pos_f, meas_f, _ = build_blocks(anchors_final, offsets_final, None, blocks)
        r_corr, _, psi, _ = _weighted_inner(r0, a_mat, p_inv, nuis_scale, pt_weights * kept, lev_weights)
        per_point = np.linalg.norm(r_corr, axis=1)
        rms_vp = float(np.sqrt(np.mean(per_point[kept] ** 2)))
        psi_dict = dict(zip(col_names, psi.tolist()))
        k_grav_hat = 1.0 + float(psi_dict.get("dk_grav", 0.0)) if split_alpha else None
        k_sensor_hat = (
            float(k_grav_hat) + float(psi_dict.get("dalpha_scale", 0.0))
            if split_alpha else 1.0 + float(psi_dict.get("dk_common", 0.0))
        )

        diag = stretch_identifiability_diagnostics(
            anchors_final, pos_f, meas_f, basis, machine_type=machine_type, num_offsets=num_offsets,
            sigma_mm=nuis_scale, kept=kept, active_a=a_mat, active_prior_inv=p_inv,
            k_grav_hat=k_grav_hat, k_sensor_hat=k_sensor_hat,
            has_gravity=has_gravity, split_alpha=split_alpha, lev_weights=lev_weights,
        )
        diag.update({
            "active_blocks": list(blocks), "ripple_period": ripple_period,
            "ripple_cv_gain": ripple_cv_gain, "force_leverage_weighted": lev_weights is not None, "psi": psi_dict,
        })
        ok = not (
            not fit_res.success
            or not (_K_BOUNDS[0] <= k_sensor_hat <= _K_BOUNDS[1])
            or (split_alpha and k_grav_hat is not None and not (_K_BOUNDS[0] <= k_grav_hat <= _K_BOUNDS[1]))
            or diag["k_joint_std"] >= _MAX_K_POSTERIOR_RATIO * PRIOR_K_SIGMA
            or rms_vp > 1.05 * rms_base
            or (_at_far_bound(anchors_final, dataset) and not _at_far_bound(a0, dataset))
        )
        return ok, fit_res, anchors_final, offsets_final, rms_vp, scale, per_point, kept, diag

    ok, fit, anchors_final, offsets_final, rms_vp, scale, per_point, kept, diag = _run_varpro_solve(active_blocks, start)
    # If gravity separation emerged after anchor convergence (e.g. initial residual inflated sigma_lin),
    # perform one warm-started polish with `alpha_split` so `ea_estimated_n` is separated from alpha.
    if ok and has_gravity and "alpha_split" not in active_blocks and diag["ea_grav_std"] < ea_sep_threshold:
        split_res = _run_varpro_solve((*active_blocks, "alpha_split"), fit.x)
        if split_res[0]:
            ok, fit, anchors_final, offsets_final, rms_vp, scale, per_point, kept, diag = split_res

    if not ok:
        return None

    return {
        **baseline,
        "anchors": anchors_final,
        "home_offsets_mm": offsets_final,
        "rms_mm": rms_vp,
        "robust_scale_mm": float(scale),
        "point_residuals_mm": per_point,
        "rejected_points": np.flatnonzero(~kept),
        "success": bool(fit.success),
        "status": int(fit.status),
        "message": str(fit.message),
        "varpro": diag,
    }
