"""Fit a robust compliance scale with structural compliance held fixed."""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from autocal.flex import FlexModel
from autocal.probes.material import _probe_rows, ProbeMaterial
from autocal.probes.mechanics import (
    _evaluate_step_compatibility,
    _line_description,
    _MIN_STEP_SENSITIVITY_MM,
    _position_at_lengths,
    _step_model_inputs,
    _structural_compliance_array,
)
from autocal.probes.steps import (
    _extract_row_transients,
    _group_antiphase_buckets,
    _MIN_FORCE_STEP_N,
    _parse_estimator,
    _record_probe_steps,
    _select_level_pairs,
    _transient_creep_for_step,
)
from autocal.swivel_pulley import swivel_geometry_from_m669

_MIN_PLAUSIBLE_K = 0.2
_MAX_PLAUSIBLE_K = 5.0
_MIN_SINGLE_STEP_SENSITIVITY_MM = 0.05
_MAX_RELATIVE_K_STD = 0.35
_INLIER_WEIGHT_THRESHOLD = 0.5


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
    est_mode, use_transient = _parse_estimator(estimator, use_transient_elastic=use_transient_elastic, branch=branch)
    desc = _line_description(dataset)
    if desc is None:
        return None
    stiffness, strands, advantage, extra = desc
    anchors_arr = np.asarray(anchors, dtype=float)
    num_anchors = anchors_arr.shape[0]
    offsets = np.zeros(num_anchors, dtype=float) if home_offsets_mm is None else np.asarray(home_offsets_mm, dtype=float)
    if swivel is None:
        swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), num_anchors)
    structural_compliance = _structural_compliance_array(dataset, num_anchors)

    rows = list(_probe_rows(dataset))
    row_transients, rev_detected = _extract_row_transients(
        rows, anchors_arr, offsets, stiffness, strands, advantage, extra, probe_material, material_model,
        swivel=swivel, structural_compliance=structural_compliance, use_transient=use_transient, branch=branch,
    )
    friction_reversal_filtered = bool(pairs is None and rev_detected)

    # Verified antiphase pairs are combined into a single cogging-cancelled observation
    # before Cauchy IRLS so IRLS weights matched pairs jointly rather than splitting them.
    ungrouped: List[Tuple[int, int, Tuple[dict, ...]]] = []
    pair_buckets: Dict[tuple, dict] = {}
    unknown_winding_payout_mm = 0.0
    fallback_unknown_payout_mm = 0.0
    num_traced_probes = 0
    num_transient_steps = 0
    has_struct_compliance = bool(np.any(structural_compliance > 0.0))
    for row, transients in zip(rows, row_transients):
        (_, _, _, _, phase_role, _, _, sensor, held, forces, lengths, levels, mm_per_deg, _) = row
        level_pairs = _select_level_pairs(
            forces, lengths, levels, sensor, mm_per_deg,
            pairs=pairs, est_mode=est_mode, branch=branch,
            friction_reversal_filtered=friction_reversal_filtered,
        )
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
                anchors_arr, position, sensor, held, material[j] - material[i],
                stiffness, strands, advantage, extra,
                swivel=swivel, structural_compliance=structural_compliance,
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
            measured = float(material[j, sensor] - material[i, sensor])
            unknown_step = float(coords.unknown_payout_mm[j, sensor] - coords.unknown_payout_mm[i, sensor])
            fallback_unknown_payout_mm += unknown_step
            if branch == "unloading" and phase_role != "antiphase":
                unknown_winding_payout_mm += unknown_step
            creep_mm, creep_deg, used_transient = _transient_creep_for_step(
                transients, i, j, d_force, use_transient=use_transient, branch=branch,
            )
            if used_transient:
                num_transient_steps += 1
            probe_steps.append({
                "a": a, "b": b, "measured": measured - creep_mm,
                "d_force": d_force, "i": i, "j": j,
                "start_deg": float(levels[i]["mu_deg"][sensor]),
                "el_end_deg": float(levels[j]["mu_deg"][sensor]) - creep_deg,
                "used_transient": used_transient,
                "ctx": {
                    "unit": unit_s, "sensor": sensor, "held_idx": held_s, "d_force": d_force,
                    "dm_held": dm_held_s, "c_rope": c_rope_s, "c_struct": c_struct_s,
                },
            })
        _record_probe_steps(row, held, probe_steps, pair_buckets, ungrouped)

    matched_groups, num_antiphase_pairs, num_elastic_antiphase_pairs = _group_antiphase_buckets(
        pair_buckets, use_transient=use_transient,
    )
    all_groups = [*ungrouped, *matched_groups]
    if not all_groups:
        return None

    observations = [
        (
            float(np.mean([s["a"] for s in grp])),
            float(np.mean([s["b"] for s in grp])),
            float(np.mean([s["measured"] for s in grp])),
            sw_idx, sn_idx, tuple(s["ctx"] for s in grp),
        )
        for sw_idx, sn_idx, grp in all_groups
    ]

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
