"""Fit rope and structural compliance together and check whether the two are distinguishable."""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from autocal.flex import FlexModel
from autocal.probes.material import _probe_rows, ProbeMaterial
from autocal.probes.mechanics import (
    _line_description,
    _MAX_STIFFNESS_COND,
    _MIN_STEP_SENSITIVITY_MM,
    _position_at_lengths,
    _structural_compliance_array,
)
from autocal.probes.scale import _MAX_RELATIVE_K_STD
from autocal.probes.steps import (
    _extract_row_transients,
    _group_antiphase_buckets,
    _MIN_FORCE_STEP_N,
    _parse_estimator,
    _record_probe_steps,
    _select_level_pairs,
    _transient_creep_for_step,
)
from autocal.swivel_pulley import line_geometry, swivel_geometry_from_m669

_MAX_STRUCTURAL_COMPLIANCE_MM_PER_N = 50.0
_MAX_JOINT_K_ROPE = 100.0
_MAX_L3_RESIDUAL_REL = 0.20
_MIN_L3_RESIDUAL_FLOOR_MM = 0.05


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
    """The joint L1/L3 fit, with transients (if any) replayed at `transient_model`'s EA."""
    from scipy.optimize import least_squares

    est_mode, use_transient = _parse_estimator(estimator)
    desc = _line_description(dataset)
    if desc is None:
        return None
    stiffness, strands, advantage, extra = desc
    anchors_arr = np.asarray(anchors, dtype=float)
    num_anchors = anchors_arr.shape[0]
    offsets = np.zeros(num_anchors, dtype=float) if home_offsets_mm is None else np.asarray(home_offsets_mm, dtype=float)
    if swivel is None:
        swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), num_anchors)
    m666_cfg = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    flex_model = FlexModel.from_m666(m666_cfg, num_axes=num_anchors,
                                    use_intrinsic_storage=bool(dataset.get("spool_trace")))
    if transient_model is None:
        transient_model = flex_model
    structural_compliance_cfg = _structural_compliance_array(dataset, num_anchors)
    if probe_material is None:
        probe_material = ProbeMaterial(dataset, anchors=winding_anchors)

    rows = list(_probe_rows(dataset))
    row_transients, friction_reversal_filtered = _extract_row_transients(
        rows, anchors_arr, offsets, stiffness, strands, advantage, extra, probe_material, transient_model,
        swivel=swivel, structural_compliance=structural_compliance_cfg, use_transient=use_transient,
    )

    ungrouped: List[Tuple[int, int, Tuple[dict, ...]]] = []
    pair_buckets: Dict[tuple, dict] = {}
    for row, transients in zip(rows, row_transients):
        (sweep_idx, probe_idx, _, _, _, _, _, sensor, held, forces, lengths, levels, mm_per_deg, _) = row
        held_idx = list(held)
        if len(held_idx) < anchors_arr.shape[1] or sensor in held_idx:
            continue
        level_pairs = _select_level_pairs(
            forces, lengths, levels, sensor, mm_per_deg,
            pairs=None, est_mode=est_mode, branch=None,
            friction_reversal_filtered=friction_reversal_filtered,
        )
        probe_steps = []
        for i, j in level_pairs:
            if i >= len(forces) or j >= len(forces):
                continue
            d_force = float(forces[j] - forces[i])
            if abs(d_force) < _MIN_FORCE_STEP_N:
                continue
            position = _position_at_lengths(anchors_arr, lengths[i], offsets, swivel=swivel)
            dist, dir_to_anchor = line_geometry(anchors_arr, position[None, :], swivel=swivel)
            distance, unit = dist[0], dir_to_anchor[0]
            c_rope_unit = (advantage * distance + extra) / (stiffness * (advantage ** 2) * strands)
            if not np.all(np.isfinite(c_rope_unit) & (c_rope_unit > 0.0)):
                continue
            u_h = unit[held_idx]
            eigs = np.linalg.eigvalsh((u_h.T * (1.0 / c_rope_unit[held_idx])[None, :]) @ u_h)
            if not np.all(np.isfinite(eigs)) or eigs[0] <= 0.0 or (eigs[-1] / eigs[0]) > _MAX_STIFFNESS_COND:
                continue
            d_len = lengths[j] - lengths[i]
            raw_dm_held, raw_dm_s = np.asarray(d_len[held_idx], dtype=float), float(d_len[sensor])
            if not (np.all(np.isfinite(raw_dm_held)) and np.isfinite(raw_dm_s)):
                continue
            creep_mm, creep_deg, used_transient = _transient_creep_for_step(
                transients, i, j, d_force, use_transient=use_transient,
            )
            probe_steps.append({
                "sensor": sensor, "held_idx": held_idx, "d_force": d_force,
                "unit": unit, "c_rope_unit": c_rope_unit,
                "raw_dm_held": raw_dm_held, "raw_dm_s": raw_dm_s, "creep_mm": creep_mm,
                "i": i, "j": j, "row": row,
                "traced_probe": (sweep_idx, probe_idx) if (sweep_idx, probe_idx) in probe_material.traced.keys else None,
                "start_deg": float(levels[i]["mu_deg"][sensor]),
                "el_end_deg": float(levels[j]["mu_deg"][sensor]) - creep_deg,
                "used_transient": used_transient,
            })
        _record_probe_steps(row, held_idx, probe_steps, pair_buckets, ungrouped)

    matched_groups, _, _ = _group_antiphase_buckets(pair_buckets, use_transient=use_transient)
    obs_groups = [grp for _, _, grp in (*ungrouped, *matched_groups)]
    if len(obs_groups) < (2 if fixed_rope_ea else 3):
        return None

    has_spool = bool(flex_model is not None and flex_model.has_spool_physics)
    num_traced_steps = int(sum(all(s["traced_probe"] is not None for s in grp) for grp in obs_groups))

    def _eval_groups(k_rope: float, c_struct: float) -> Tuple[np.ndarray, np.ndarray]:
        cand_model = None
        if has_spool:
            ea_cand = (float(stiffness) / float(k_rope)) if float(k_rope) > 1e-12 else float("inf")
            cand_model = flex_model.with_rope_stiffness(ea_cand)
        res_out = np.empty(len(obs_groups), dtype=float)
        meas_out = np.empty(len(obs_groups), dtype=float)
        for idx, grp in enumerate(obs_groups):
            r_sum = m_sum = 0.0
            for s in grp:
                sensor, held_idx, d_force, unit = s["sensor"], s["held_idx"], s["d_force"], s["unit"]
                if cand_model is not None:
                    mat = probe_material.coordinates(cand_model, s["row"]).material_mm
                    dm = mat[s["j"]] - mat[s["i"]]
                    dm_held, measured = np.asarray(dm[held_idx], dtype=float), float(dm[sensor])
                else:
                    dm_held, measured = s["raw_dm_held"], s["raw_dm_s"]
                measured -= s["creep_mm"]
                c_total = np.maximum(k_rope * s["c_rope_unit"] + c_struct, 1e-12)
                inv_c = 1.0 / c_total[held_idx]
                u_h = unit[held_idx]
                k_sys = (u_h.T * inv_c[None, :]) @ u_h
                rhs = d_force * unit[sensor] - (u_h.T @ (inv_c * dm_held))
                dp = np.linalg.solve(k_sys + 1e-12 * np.eye(k_sys.shape[0]), rhs)
                pred = float(-unit[sensor] @ dp - c_total[sensor] * d_force)
                r_sum += measured - pred
                m_sum += measured
            inv_n = 1.0 / len(grp)
            res_out[idx] = r_sum * inv_n
            meas_out[idx] = m_sum * inv_n
        return res_out, meas_out

    def _signal_rms_at(k_rope: float, c_struct: float) -> float:
        _, vals = _eval_groups(k_rope, c_struct)
        return float(np.sqrt(np.mean(vals ** 2))) if vals.size else 0.0

    mean_c_rope = float(np.mean([float(s["c_rope_unit"][s["sensor"]]) for grp in obs_groups for s in grp]))
    signal_rms_init = _signal_rms_at(1.0, 0.0)
    loss_kwargs = (
        {"loss": "soft_l1", "f_scale": max(0.05, 0.05 * signal_rms_init), "x_scale": "jac"}
        if len(obs_groups) >= 4
        else {"loss": "linear", "x_scale": "jac"}
    )

    if fixed_rope_ea:
        sol = least_squares(
            lambda p: _eval_groups(1.0, float(p[0]))[0],
            np.array([0.01]), bounds=([0.0], [_MAX_STRUCTURAL_COMPLIANCE_MM_PER_N]),
            xtol=1e-10, ftol=1e-10, **loss_kwargs,
        )
        k_rope_hat, c_struct_hat = 1.0, float(sol.x[0])
    else:
        sol = least_squares(
            lambda p: _eval_groups(float(p[0]), float(p[1]))[0],
            np.array([1.0, 0.01]), bounds=([0.0, 0.0], [_MAX_JOINT_K_ROPE, _MAX_STRUCTURAL_COMPLIANCE_MM_PER_N]),
            xtol=1e-10, ftol=1e-10, **loss_kwargs,
        )
        k_rope_hat, c_struct_hat = float(sol.x[0]), float(sol.x[1])

    res = sol.fun
    rms_mm = float(np.sqrt(np.mean(res ** 2)))
    signal_rms_mm = _signal_rms_at(k_rope_hat, c_struct_hat)
    dof = max(len(obs_groups) - (1 if fixed_rope_ea else 2), 1)
    sigma_sq = float(np.sum(res ** 2)) / dof
    resid_limit = max(_MIN_L3_RESIDUAL_FLOOR_MM, _MAX_L3_RESIDUAL_REL * signal_rms_mm)

    if fixed_rope_ea:
        j_col = sol.jac[:, 0]
        j_norm_sq = float(j_col @ j_col)
        k_rope_std, corr = 0.0, 0.0
        c_struct_std = float(np.sqrt(sigma_sq / j_norm_sq)) if j_norm_sq > 1e-18 else float("nan")
        cond = 1.0 if j_norm_sq > 1e-18 else float("inf")
        ea_est = float(stiffness)
        at_upper_bound = bool(c_struct_hat >= 0.99 * _MAX_STRUCTURAL_COMPLIANCE_MM_PER_N)
        cond_ok, cond_reason = bool(j_norm_sq > 1e-12 and signal_rms_mm >= _MIN_STEP_SENSITIVITY_MM), "low_sensitivity"
        resid_ok = bool(np.isfinite(rms_mm) and rms_mm <= resid_limit)
        std_limit = max(0.005, _MAX_RELATIVE_K_STD * max(c_struct_hat, mean_c_rope))
        unc_ok = bool(np.isfinite(c_struct_std) and c_struct_std <= std_limit)
    else:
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
        at_upper_bound = bool(
            c_struct_hat >= 0.99 * _MAX_STRUCTURAL_COMPLIANCE_MM_PER_N
            or k_rope_hat >= 0.99 * _MAX_JOINT_K_ROPE
            or k_rope_hat <= 1e-6
        )
        cond_ok = bool(np.isfinite(cond) and cond < 20.0 and (not np.isfinite(corr) or abs(corr) < 0.98))
        cond_reason = "l1_l3_not_separated"
        resid_ok = bool(np.isfinite(rms_mm) and signal_rms_mm >= _MIN_STEP_SENSITIVITY_MM and rms_mm <= resid_limit)
        c_std_limit = max(0.005, _MAX_RELATIVE_K_STD * max(c_struct_hat, mean_c_rope * max(k_rope_hat, 1e-6)))
        unc_ok = bool(
            np.isfinite(k_rope_std) and k_rope_hat > 0.0 and (k_rope_std / k_rope_hat) <= _MAX_RELATIVE_K_STD
            and np.isfinite(c_struct_std) and c_struct_std <= c_std_limit
        )

    opt_ok = bool(sol.success)
    checks = (
        (not opt_ok, "optimizer_failed"),
        (at_upper_bound, "at_upper_bound"),
        (not cond_ok, cond_reason),
        (not resid_ok, "poor_fit_residual"),
        (not unc_ok, "high_uncertainty"),
    )
    rejection_reason = next((reason for failed, reason in checks if failed), None)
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
        "fixed_rope_ea": bool(fixed_rope_ea),
    }
