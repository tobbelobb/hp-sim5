"""Phase checks and single-step response fits for compliance probes."""
from __future__ import annotations

from typing import Dict, Optional, Sequence, Tuple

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
    taus = np.geomspace(tau_min, tau_max, 64)
    best_rss = float("inf")
    best_params = (float(k_vals[-1]), 0.0, float(tau_min))

    def _eval_tau(tau: float) -> Tuple[float, float, float]:
        phi = 1.0 - np.exp(-t_rel / tau)
        n = float(len(t_rel))
        s_p = float(np.sum(phi))
        s_pp = float(np.sum(phi * phi))
        s_y = float(np.sum(k_vals))
        s_py = float(np.sum(phi * k_vals))
        det = n * s_pp - s_p * s_p
        if det <= 1e-18:
            k_el = s_y / n
            k_c = 0.0
        else:
            k_el = (s_pp * s_y - s_p * s_py) / det
            k_c = (n * s_py - s_p * s_y) / det
        if k_c < 0.0:
            k_c = 0.0
            k_el = s_y / n
        if k_el < 0.05:
            k_el = 0.05
            k_c = max(0.0, float(np.sum(phi * (k_vals - k_el)) / max(s_pp, 1e-18)))
        pred = k_el + k_c * phi
        rss = float(np.sum((pred - k_vals) ** 2))
        return rss, k_el, k_c

    best_idx = 0
    for idx, tau in enumerate(taus):
        rss, k_el, k_c = _eval_tau(float(tau))
        if rss < best_rss:
            best_rss = rss
            best_params = (k_el, k_c, float(tau))
            best_idx = idx

    # Local golden-section / grid refinement around best coarse tau.
    lo = float(taus[max(0, best_idx - 1)])
    hi = float(taus[min(len(taus) - 1, best_idx + 1)])
    for tau in np.linspace(lo, hi, 25):
        rss, k_el, k_c = _eval_tau(float(tau))
        if rss < best_rss:
            best_rss = rss
            best_params = (k_el, k_c, float(tau))

    return best_params[0], best_params[1], best_params[2], best_rss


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
