"""Time-series system identification for fixed-pose compliance force-step probes.

During each force step (F_prev -> F_target), the collector records encoder samples
throughout the transition and settling window (`level["trace"]`). Normalizing the
sensor's rest-length trajectory by the step's elastic compatibility sensitivity `b`
yields a dimensionless creep-compliance curve `k(t)`:

    k(t) = k_el + k_creep * (1 - exp(-max(0, t - t_delay) / tau_load))

Fitting this Standard Linear Solid (Zener) step response via 1D Variable Projection
over `tau_load` cleanly separates:
  - Instantaneous elastic compliance `k_el` -> true elastic stiffness `EA_el = EA_cfg / k_el`
  - Viscoelastic/hysteretic creep fraction `h = k_creep / k_el`
  - Loading retardation time constant `tau_load`
  - Stick-slip breakaway delay `t_delay` and mid-transient slip events
  - Friction reversal asymmetry (comparing elastic loading vs unloading)
  - Recovery regime / bounds on `tau_rec` from primary -> companion and inter-sweep
    creep re-appearance plus post-unloading drift.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

_FIT_START_MIN_S = 0.045
_POST_EARLY_CHECK_S = 0.075
_MIN_TRACE_SAMPLES = 6
_MIN_TRACE_SPAN_S = 0.35
_MAX_FIRST_SAMPLE_S = 0.25
_MIN_CREEP_REL = 0.025
_MIN_CREEP_POST75_REL = 0.018
_MIN_CREEP_SNR = 3.0
_MAX_SLS_RSS_RATIO = 0.45
_MAX_SLS_RMS_OVER_CREEP = 0.25
_MIN_TAU_S = 0.05
_MAX_TAU_S = 4.0
_MIN_ELASTIC_FRACTION = 0.25
_PHASE_TOLERANCE_DEG = 45.0


def electrical_phase_shift(sensor_delta_deg: float, period_deg: float) -> float:
    return float((abs(float(sensor_delta_deg)) % float(period_deg)) * 360.0 / float(period_deg))


def is_antiphase_delta(sensor_delta_deg: float, period_deg: float, tol_deg: float = _PHASE_TOLERANCE_DEG) -> bool:
    if not (np.isfinite(sensor_delta_deg) and np.isfinite(period_deg) and period_deg > 0.0):
        return False
    return abs(electrical_phase_shift(sensor_delta_deg, period_deg) - 180.0) <= tol_deg


def _robust_mad(values: np.ndarray) -> float:
    if len(values) < 2:
        return 0.0
    med = float(np.median(values))
    return float(1.4826 * np.median(np.abs(values - med)))


def _solve_sls_varpro(
    t_rel: np.ndarray,
    k_vals: np.ndarray,
    tau_min: float,
    tau_max: float,
) -> Tuple[float, float, float, float]:
    """Globally solve min_{k_el, k_c >= 0, tau} ||k_el + k_c*(1 - exp(-t/tau)) - k_vals||^2."""
    n = float(len(t_rel))
    s_y = float(np.sum(k_vals))

    def _eval_tau(tau: float) -> Tuple[float, float, float, float]:
        phi = 1.0 - np.exp(-t_rel / tau)
        s_p, s_pp, s_py = float(np.sum(phi)), float(np.sum(phi * phi)), float(np.sum(phi * k_vals))
        det = n * s_pp - s_p * s_p
        if det <= 1e-18:
            k_el, k_c = s_y / n, 0.0
        else:
            k_el, k_c = (s_pp * s_y - s_p * s_py) / det, (n * s_py - s_p * s_y) / det
        if k_c < 0.0:
            k_el, k_c = s_y / n, 0.0
        if k_el < 0.05:
            k_el = 0.05
            k_c = max(0.0, float(np.sum(phi * (k_vals - k_el)) / max(s_pp, 1e-18)))
        rss = float(np.sum((k_el + k_c * phi - k_vals) ** 2))
        return rss, k_el, k_c, tau

    taus = np.geomspace(tau_min, tau_max, 64)
    coarse = [_eval_tau(float(tau)) for tau in taus]
    best_idx = min(range(len(coarse)), key=lambda i: coarse[i][0])
    lo, hi = float(taus[max(0, best_idx - 1)]), float(taus[min(len(taus) - 1, best_idx + 1)])
    best_rss, k_el, k_c, best_tau = min([coarse[best_idx], *(_eval_tau(float(t)) for t in np.linspace(lo, hi, 25))], key=lambda r: r[0])
    return k_el, k_c, best_tau, best_rss


def fit_step_transient(
    t_s: Sequence[float],
    k_obs: Sequence[float],
    *,
    d_force: float,
    k_settled: Optional[float] = None,
    sensor_delta_deg: Optional[Sequence[float]] = None,
) -> Dict[str, object]:
    """Identify elastic jump, viscoelastic creep, loading tau, and stick-slip from one step trace."""
    t_arr = np.asarray(t_s, dtype=float)
    k_arr = np.asarray(k_obs, dtype=float)
    valid = np.isfinite(t_arr) & np.isfinite(k_arr)
    t_arr = t_arr[valid]
    k_arr = k_arr[valid]

    post_mask = t_arr > 0.0
    t_post = t_arr[post_mask]
    k_post = k_arr[post_mask]
    if k_settled is None or not np.isfinite(k_settled):
        k_set = float(np.median(k_post[-min(5, len(k_post)):])) if len(k_post) else float("nan")
    else:
        k_set = float(k_settled)

    base_out: Dict[str, object] = {
        "has_trace": bool(len(t_post) >= _MIN_TRACE_SAMPLES),
        "num_samples": int(len(t_post)),
        "span_s": float(t_post[-1] - t_post[0]) if len(t_post) >= 2 else 0.0,
        "k_settled": k_set,
        "k_el": k_set,
        "k_creep": 0.0,
        "elastic_fraction": 1.0,
        "h_step": 0.0,
        "tau_load_s": None,
        "creep_detected": False,
        "breakaway_delay_s": 0.0,
        "stick_slip_events": 0,
        "rms_k": None,
        "unload_drift_deg_per_s": None,
    }
    if (
        not np.isfinite(k_set)
        or len(t_post) < _MIN_TRACE_SAMPLES
        or (t_post[-1] - t_post[0]) < _MIN_TRACE_SPAN_S
        or t_post[0] > _MAX_FIRST_SAMPLE_S
    ):
        return base_out

    # Unloading steps: measure slow post-unloading recovery drift in sensor angle.
    if d_force < 0.0:
        if sensor_delta_deg is not None:
            deg_arr = np.asarray(sensor_delta_deg, dtype=float)[valid][post_mask]
            late_mask = t_post >= 0.25
            if np.sum(late_mask) >= 4 and (t_post[late_mask][-1] - t_post[late_mask][0]) >= 0.4:
                tl = t_post[late_mask]
                dl = deg_arr[late_mask]
                slope = float(np.polyfit(tl - tl[0], dl, 1)[0])
                if np.isfinite(slope):
                    base_out["unload_drift_deg_per_s"] = slope
        return base_out

    # Loading steps: fit SLS creep model on samples after the fast inertial transient.
    fit_mask = t_post >= _FIT_START_MIN_S
    if int(np.sum(fit_mask)) < _MIN_TRACE_SAMPLES:
        fit_mask = np.ones_like(t_post, dtype=bool)
    tm = t_post[fit_mask]
    km = k_post[fit_mask]

    tail_n = max(4, len(km) // 4)
    k_late = float(np.median(km[-tail_n:]))
    sigma_k = max(_robust_mad(km[-tail_n:]), 0.003)
    k_early = float(km[0])
    dk_raw = k_late - k_early

    # Guard against underdamped mechanical overshoot/ringing masquerading as creep.
    mid_idx = max(2, len(km) // 2)
    if float(np.max(km[:mid_idx])) > k_late + max(0.05 * abs(k_late), 4.0 * sigma_k):
        return base_out

    # Require genuine growth AFTER 75 ms so a single 50 ms inertial ramp sample never triggers creep.
    post75 = km[tm >= _POST_EARLY_CHECK_S]
    if len(post75) < 4:
        return base_out
    dk_post75 = k_late - float(post75[0])
    if (
        dk_raw <= max(_MIN_CREEP_REL * abs(k_late), _MIN_CREEP_SNR * sigma_k)
        or dk_post75 <= max(_MIN_CREEP_POST75_REL * abs(k_late), 2.5 * sigma_k)
    ):
        return base_out

    # Detect stick-slip breakaway delay only when an initial flat plateau strictly improves the SLS fit.
    plateau_tol = max(0.02 * dk_raw, 2.0 * sigma_k)
    delay_idx = 0
    while delay_idx + 1 < len(km) - 4 and abs(km[delay_idx + 1] - k_early) <= plateau_tol:
        delay_idx += 1
    cand_delay = float(tm[delay_idx]) if delay_idx > 0 else 0.0

    # Count mid-transient stick-slip pauses (zero-step stall followed by a renewed jump).
    diffs = np.diff(km)
    stick_events = 0
    for idx in range(len(diffs) - 1):
        if km[idx] < k_late - 0.15 * dk_raw and abs(diffs[idx]) <= 0.003 and diffs[idx + 1] > 0.015:
            stick_events += 1
    base_out["stick_slip_events"] = int(stick_events)

    dt_early = float(np.median(np.diff(tm[: min(6, len(tm))]))) if len(tm) >= 2 else 0.05
    tau_min = max(_MIN_TAU_S, 1.2 * dt_early)
    k_el, k_creep, tau_load, rss_sls = _solve_sls_varpro(tm, km, tau_min, _MAX_TAU_S)
    t_delay = 0.0
    if cand_delay > 0.0:
        t_rel_d = np.maximum(0.0, tm - cand_delay)
        k_el_d, k_creep_d, tau_d, rss_d = _solve_sls_varpro(t_rel_d, km, tau_min, _MAX_TAU_S)
        if rss_d < 0.75 * rss_sls:
            k_el, k_creep, tau_load, rss_sls = k_el_d, k_creep_d, tau_d, rss_d
            t_delay = cand_delay
    base_out["breakaway_delay_s"] = t_delay
    rss_const = float(np.sum((km - float(np.mean(km))) ** 2))
    rms_sls = float(np.sqrt(rss_sls / len(km)))

    if (
        k_el <= 0.1
        or k_creep <= _MIN_CREEP_REL * k_el
        or rss_const <= 1e-18
        or (rss_sls / rss_const) > _MAX_SLS_RSS_RATIO
        or rms_sls > _MAX_SLS_RMS_OVER_CREEP * k_creep
        or tau_load >= 0.9 * _MAX_TAU_S
    ):
        return base_out

    total_fit = k_el + k_creep
    elastic_fraction = float(np.clip(k_el / total_fit, _MIN_ELASTIC_FRACTION, 1.0))
    k_el_consistent = float(k_set * elastic_fraction)
    k_creep_consistent = float(k_set * (1.0 - elastic_fraction))
    base_out.update({
        "k_el": k_el_consistent,
        "k_creep": k_creep_consistent,
        "elastic_fraction": elastic_fraction,
        "h_step": float(k_creep / k_el),
        "tau_load_s": float(tau_load),
        "creep_detected": True,
        "rms_k": rms_sls,
    })
    return base_out


def _summary_stats(values: Sequence[float]) -> Optional[Dict[str, object]]:
    finite = [float(v) for v in values if v is not None and np.isfinite(v)]
    if not finite:
        return None
    q25, q50, q75 = np.percentile(finite, [25.0, 50.0, 75.0])
    return {
        "count": int(len(finite)),
        "median": float(q50),
        "iqr": [float(q25), float(q75)],
        "range": [float(min(finite)), float(max(finite))],
    }


def _probe_clock_s(levels: Sequence[dict], idx: int) -> Optional[float]:
    if idx < 0 or idx >= len(levels):
        return None
    raw = levels[idx].get("clock_ms")
    if isinstance(raw, (int, float)) and np.isfinite(raw):
        return float(raw) / 1000.0
    return None


def identify_compliance_system(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    swivel: Optional[dict] = None,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
) -> Optional[Dict[str, object]]:
    """Aggregate time-series step identifications across all probes in `dataset`.

    Separates elastic stiffness, viscoelastic hysteretic fraction, loading time constant,
    friction/stick-slip observables, recovery time constant (or honest bounds), and
    antiphase cogging diagnostics without requiring extra physical wait cycles.
    """
    from collections import defaultdict
    from autocal.compliance import (
        ProbeMaterial, _extract_adjacent_transients, _line_description, _probe_rows, estimate_compliance_scale,
    )
    from autocal.flex import FlexModel
    from autocal.swivel_pulley import swivel_geometry_from_m669

    desc = _line_description(dataset)
    if desc is None:
        return None
    stiffness, strands, advantage, extra = desc
    anchors_arr = np.asarray(anchors, dtype=float)
    num_anchors = anchors_arr.shape[0]
    offsets = np.zeros(num_anchors, dtype=float) if home_offsets_mm is None else np.asarray(home_offsets_mm, dtype=float)
    if swivel is None:
        swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), num_anchors)
    flex_model = FlexModel.from_m666((dataset.get("config") or {}).get("m666_before_data_collection") or {}, num_axes=num_anchors)

    est_kw = dict(swivel=swivel, winding_anchors=winding_anchors)
    elastic_est = estimate_compliance_scale(dataset, anchors_arr, offsets, branch="loading", use_transient_elastic=True, **est_kw)
    settled_loading_est = estimate_compliance_scale(dataset, anchors_arr, offsets, branch="loading", use_transient_elastic=False, **est_kw)
    unloading_est = estimate_compliance_scale(dataset, anchors_arr, offsets, branch="unloading", use_transient_elastic=False, **est_kw)

    acc: Dict[str, List[float]] = defaultdict(list)
    stick_slip_steps = loading_trace_steps = 0
    cycle_records: Dict[Tuple[int, int, str, int], Dict[str, dict]] = {}
    primary_by_sensor: Dict[int, List[dict]] = defaultdict(list)

    probe_material = ProbeMaterial(dataset, anchors=winding_anchors)
    material_ea = (elastic_est or {}).get("material_ea_n")
    material_model = flex_model.with_rope_stiffness(material_ea) if material_ea else flex_model
    for row in _probe_rows(dataset):
        (sweep_idx, _probe_idx, direction, pair_id, phase_role, _, _, sensor, held,
         forces, lengths, levels, mm_per_deg, _) = row
        transients = _extract_adjacent_transients(
            levels, forces, lengths, mm_per_deg, sensor, held, anchors_arr, offsets,
            stiffness, strands, advantage, extra, coordinates=probe_material.coordinates(material_model, row), swivel=swivel,
        )
        if not transients:
            continue

        is_companion = phase_role == "antiphase"
        step_h, step_k_el, step_k_set = [], [], []
        for _m, tr in sorted(transients.items()):
            fit, d_force = tr["fit"], float(tr["d_force"])
            if not fit["has_trace"]:
                continue
            if d_force > 0.0:
                loading_trace_steps += 1
                h_step = float(fit["h_step"])
                step_h.append(h_step)
                step_k_el.append(float(fit["k_el"]))
                step_k_set.append(float(fit["k_settled"]))
                acc["breakaway_delays"].append(float(fit["breakaway_delay_s"]))
                if int(fit["stick_slip_events"]) > 0 or float(fit["breakaway_delay_s"]) > 0.0:
                    stick_slip_steps += 1
                if not is_companion:
                    acc["primary_h"].append(h_step)
                if fit["creep_detected"]:
                    acc["creep_h"].append(h_step)
                    if fit["tau_load_s"] is not None:
                        acc["tau_load"].append(float(fit["tau_load_s"]))
            elif d_force < 0.0:
                acc["unload_df_abs"].append(abs(d_force))
                if fit["unload_drift_deg_per_s"] is not None:
                    acc["unload_drifts"].append(float(fit["unload_drift_deg_per_s"]))

        if 1 in transients and 2 in transients:
            tr1, tr2 = transients[1], transients[2]
            if tr1["d_force"] > 0.0 and tr2["d_force"] > 0.0 and tr1["fit"]["has_trace"] and tr2["fit"]["has_trace"]:
                k1, k2 = float(tr1["fit"]["k_el"]), float(tr2["fit"]["k_el"])
                if np.isfinite(k1) and np.isfinite(k2) and k1 > 1e-6 and k2 > 1e-6:
                    ratio_ea = float(k1 / k2)
                    if is_companion:
                        acc["comp_rev_friction"].append(float(0.5 * tr1["d_force"] * max(0.0, 1.0 - ratio_ea)))
                        acc["comp_ea_ratios"].append(ratio_ea)
                    else:
                        ea1, ea2 = float(stiffness) / k1, float(stiffness) / k2
                        f1_mid, f2_mid = 0.5 * (float(forces[0]) + float(forces[1])), 0.5 * (float(forces[1]) + float(forces[2]))
                        acc["step1_ea"].append(ea1)
                        acc["step2_ea"].append(ea2)
                        acc["step1_fmid"].append(f1_mid)
                        acc["step2_fmid"].append(f2_mid)
                        acc["primary_ea_ratios"].append(ratio_ea)
                        if f2_mid - f1_mid > 1e-3:
                            acc["primary_dea_df"].append(float((ea2 - ea1) / (f2_mid - f1_mid)))

        if step_h:
            rec = {
                "sweep_idx": sweep_idx, "sensor": sensor,
                "h_median": float(np.median(step_h)), "h_max": float(max(step_h)),
                "k_el_median": float(np.median(step_k_el)), "k_set_median": float(np.median(step_k_set)),
                "t_start_s": _probe_clock_s(levels, 0), "t_end_s": _probe_clock_s(levels, len(levels) - 1),
            }
            if pair_id is not None:
                cycle_records.setdefault((sweep_idx, direction, str(pair_id), sensor), {})["antiphase" if is_companion else "primary"] = rec
            if not is_companion:
                primary_by_sensor[sensor].append(rec)

    if loading_trace_steps == 0:
        return None

    for pair in cycle_records.values():
        prim, comp = pair.get("primary"), pair.get("antiphase")
        if prim is None or comp is None:
            continue
        k_el_mean = 0.5 * (prim["k_el_median"] + comp["k_el_median"])
        if k_el_mean > 1e-6:
            acc["between_half_el_spread"].append(abs(prim["k_el_median"] - comp["k_el_median"]) / k_el_mean)
        if comp["h_median"] < 0.05 and comp["k_set_median"] > 1e-6:
            acc["cycle_ratio_h"].append(max(0.0, prim["k_set_median"] / comp["k_set_median"] - 1.0))
        if prim["h_max"] >= 0.05 and prim["t_end_s"] is not None and comp["t_start_s"] is not None:
            dt_pair = comp["t_start_s"] - prim["t_end_s"]
            if dt_pair > 0.5:
                rec_frac = float(np.clip(comp["h_max"] / prim["h_max"], 0.0, 1.0))
                acc["comp_retention"].append(1.0 - rec_frac)
                if rec_frac < 0.15:
                    acc["tau_rec_lb"].append(float(-dt_pair / np.log(1.0 - 0.15)))

    for sensor_recs in primary_by_sensor.values():
        ordered = sorted((r for r in sensor_recs if r["t_start_s"] is not None and r["t_end_s"] is not None), key=lambda r: r["t_start_s"])
        for earlier, later in zip(ordered, ordered[1:]):
            dt_sweep = later["t_start_s"] - earlier["t_end_s"]
            if dt_sweep > 10.0 and earlier["h_max"] >= 0.05 and float(np.clip(later["h_max"] / earlier["h_max"], 0.0, 1.0)) >= 0.5:
                acc["tau_rec_ub"].append(float(-dt_sweep / np.log(0.5)))

    reversal_friction_n = unload_to_elastic_ratio = None
    if elastic_est is not None and unloading_est is not None:
        k_el_hat, k_un_hat = float(elastic_est["k_hat"]), float(unloading_est["k_hat"])
        if k_el_hat > 1e-6 and k_un_hat > 1e-6:
            unload_to_elastic_ratio = float(k_el_hat / k_un_hat)
            if acc["unload_df_abs"]:
                reversal_friction_n = float(max(0.0, 0.5 * float(np.median(acc["unload_df_abs"])) * (1.0 - k_un_hat / k_el_hat)))

    med = lambda key: float(np.median(acc[key])) if acc[key] else None
    h_hat = med("creep_h") or 0.0
    tau_load_hat = med("tau_load")
    tau_rec_lb = med("tau_rec_lb")
    tau_rec_ub = float(np.min(acc["tau_rec_ub"])) if acc["tau_rec_ub"] else None
    bounds_consistent = not (tau_rec_lb is not None and tau_rec_ub is not None and tau_rec_lb > tau_rec_ub)
    if not bounds_consistent:
        tau_rec_lb = tau_rec_ub = None
    rec_status = "unidentified" if acc["creep_h"] else "not_applicable_no_transient"

    ratio_med = med("primary_ea_ratios")
    if ratio_med is None:
        nonlin_status = "insufficient_force_levels"
    elif ratio_med >= 1.10 and (len(acc["primary_ea_ratios"]) == 1 or float(np.percentile(acc["primary_ea_ratios"], 25.0)) > 1.02):
        nonlin_status = "detected_stiffening"
    elif ratio_med <= 0.88:
        nonlin_status = "confounded_by_friction_reversal"
    else:
        nonlin_status = "linear_within_uncertainty"

    creep_stats = _summary_stats(acc["creep_h"])
    primary_stats = _summary_stats(acc["primary_h"])
    cycle_stats = _summary_stats(acc["cycle_ratio_h"])
    tau_stats = _summary_stats(acc["tau_load"])
    return {
        "elastic_stiffness_n": float(elastic_est["stiffness_n"]) if elastic_est else None,
        "settled_loading_stiffness_n": float(settled_loading_est["stiffness_n"]) if settled_loading_est else None,
        "unloading_stiffness_n": float(unloading_est["stiffness_n"]) if unloading_est else None,
        "elastic_estimate": elastic_est,
        "apparent_transient_compliance": {
            "apparent_transient_fraction": h_hat, "apparent_transient_tau_s": tau_load_hat,
            "transient_steps": creep_stats, "primary_loading_steps": primary_stats,
            "primary_vs_companion_ratio": cycle_stats, "tau_distribution_s": tau_stats,
            "note": (
                "Apparent exponential step compliance; cannot separate cable viscoelastic creep "
                "from pulley bearing friction, motor torque dynamics, held-motor trajectories, "
                "command latency, or prior loading history from single load steps."
            ),
        },
        "hysteretic_fraction": {
            "estimate": h_hat, "attribution": "apparent_transient_unattributed",
            "transient_creeping_steps": creep_stats, "primary_loading_steps": primary_stats,
            "primary_vs_companion_ratio": cycle_stats,
        },
        "loading_time_constant_s": {
            "estimate": tau_load_hat, "attribution": "apparent_transient_unattributed", "distribution": tau_stats,
        },
        "force_dependent_stiffness": {
            "status": nonlin_status, "ea_low_n": med("step1_ea"), "ea_high_n": med("step2_ea"),
            "force_low_mid_n": med("step1_fmid"), "force_high_mid_n": med("step2_fmid"),
            "ea_high_to_low_ratio": ratio_med, "d_ea_per_n": med("primary_dea_df"),
            "companion_ea_high_to_low_ratio": med("comp_ea_ratios"),
            "primary_ratio_distribution": _summary_stats(acc["primary_ea_ratios"]),
        },
        "friction_and_stick_slip": {
            "reversal_friction_n": reversal_friction_n, "companion_reversal_friction_n": med("comp_rev_friction"),
            "friction_reversal_filtered": bool(elastic_est.get("friction_reversal_filtered")) if elastic_est else False,
            "unloading_to_elastic_stiffness_ratio": unload_to_elastic_ratio,
            "breakaway_delay_s": _summary_stats(acc["breakaway_delays"]),
            "stick_slip_step_count": int(stick_slip_steps), "loading_steps_analyzed": int(loading_trace_steps),
        },
        "slow_recovery": {
            "tau_rec_s": None, "apparent_lower_bound_s": tau_rec_lb, "apparent_upper_bound_s": tau_rec_ub,
            "bounds_consistent": bool(bounds_consistent),
            "companion_retention_ratio": _summary_stats(acc["comp_retention"]),
            "unload_drift_deg_per_s": _summary_stats(acc["unload_drifts"]),
            "note": (
                "Recovery time constant is unidentified from ordinary sweep probes because "
                "inter-probe loading history and pulley/motor friction are uncontrolled."
            ),
        },
        "cogging": {
            "antiphase_pairs": int(elastic_est["num_antiphase_pairs"]) if elastic_est else 0,
            "elastic_antiphase_pairs": int(elastic_est["num_elastic_antiphase_pairs"]) if elastic_est else 0,
            "between_half_elastic_spread": _summary_stats(acc["between_half_el_spread"]),
        },
        "identifiability": {
            "apparent_elastic_stiffness": "observed" if elastic_est is not None else "unidentified",
            "apparent_transient_compliance": "observed" if acc["creep_h"] else "not_observed",
            "cable_hysteresis": "unidentified", "hysteretic_fraction": "unidentified",
            "loading_time_constant": "unidentified" if tau_load_hat is not None else "not_applicable_no_transient",
            "force_dependent_stiffness": nonlin_status, "friction_and_stick_slip": "observed",
            "recovery_time_constant": rec_status,
        },
    }
