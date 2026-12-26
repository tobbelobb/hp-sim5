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

from autocal.compliance import estimate_compliance_scale
from autocal.flex import FlexModel
from autocal.probes.material import ProbeMaterial, _probe_rows
from autocal.probes.mechanics import _line_description
from autocal.probes.steps import _extract_adjacent_transients
from autocal.probes.transients import electrical_phase_shift as electrical_phase_shift
from autocal.probes.transients import fit_step_transient as fit_step_transient
from autocal.probes.transients import is_antiphase_delta as is_antiphase_delta
from autocal.swivel_pulley import swivel_geometry_from_m669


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
    flex_model = FlexModel.from_m666(m666_cfg, num_axes=num_anchors)

    elastic_est = estimate_compliance_scale(
        dataset, anchors_arr, offsets, swivel=swivel, winding_anchors=winding_anchors, branch="loading", use_transient_elastic=True,
    )
    settled_loading_est = estimate_compliance_scale(
        dataset, anchors_arr, offsets, swivel=swivel, winding_anchors=winding_anchors, branch="loading", use_transient_elastic=False,
    )
    unloading_est = estimate_compliance_scale(
        dataset, anchors_arr, offsets, swivel=swivel, winding_anchors=winding_anchors, branch="unloading", use_transient_elastic=False,
    )

    primary_h_values: List[float] = []
    creep_h_values: List[float] = []
    tau_load_values: List[float] = []
    breakaway_delays: List[float] = []
    stick_slip_steps = 0
    loading_trace_steps = 0
    unload_drifts: List[float] = []
    unload_df_abs: List[float] = []
    companion_rev_friction_n: List[float] = []
    primary_step1_ea: List[float] = []
    primary_step2_ea: List[float] = []
    primary_step1_fmid: List[float] = []
    primary_step2_fmid: List[float] = []
    primary_ea_ratios: List[float] = []
    primary_dea_df: List[float] = []
    companion_ea_ratios: List[float] = []
    cycle_records: Dict[Tuple[int, int, str, int], Dict[str, dict]] = {}
    primary_by_sensor: Dict[int, List[dict]] = {}

    probe_material = ProbeMaterial(dataset, anchors=winding_anchors)
    # The transient decomposition's material, at the EA the elastic estimate found when it has one.
    material_ea = (elastic_est or {}).get("material_ea_n")
    material_model = flex_model.with_rope_stiffness(material_ea) if material_ea else flex_model
    for row in _probe_rows(dataset):
        sweep_idx, direction, pair_id = row.sweep_idx, row.direction, row.pair_id
        sensor, forces, levels = row.sensor, row.forces_n, row.levels
        transients = _extract_adjacent_transients(
            row,
            anchors_arr,
            offsets,
            stiffness,
            strands,
            advantage,
            extra,
            coordinates=probe_material.coordinates(material_model, row),
            swivel=swivel,
        )
        if not transients:
            continue

        is_companion = row.phase_role == "antiphase"
        step_h_list: List[float] = []
        step_k_el_list: List[float] = []
        step_k_set_list: List[float] = []
        for _, tr in sorted(transients.items()):
            fit = tr["fit"]
            d_force = float(tr["d_force"])
            if not fit["has_trace"]:
                continue
            if d_force > 0.0:
                loading_trace_steps += 1
                h_step = float(fit["h_step"])
                step_h_list.append(h_step)
                step_k_el_list.append(float(fit["k_el"]))
                step_k_set_list.append(float(fit["k_settled"]))
                breakaway_delays.append(float(fit["breakaway_delay_s"]))
                if int(fit["stick_slip_events"]) > 0 or float(fit["breakaway_delay_s"]) > 0.0:
                    stick_slip_steps += 1
                if not is_companion:
                    primary_h_values.append(h_step)
                if fit["creep_detected"]:
                    creep_h_values.append(h_step)
                    if fit["tau_load_s"] is not None:
                        tau_load_values.append(float(fit["tau_load_s"]))
            elif d_force < 0.0:
                unload_df_abs.append(abs(d_force))
                if fit["unload_drift_deg_per_s"] is not None:
                    unload_drifts.append(float(fit["unload_drift_deg_per_s"]))

        if 1 in transients and 2 in transients:
            tr1, tr2 = transients[1], transients[2]
            if (
                tr1["d_force"] > 0.0
                and tr2["d_force"] > 0.0
                and tr1["fit"]["has_trace"]
                and tr2["fit"]["has_trace"]
            ):
                k1, k2 = float(tr1["fit"]["k_el"]), float(tr2["fit"]["k_el"])
                if np.isfinite(k1) and np.isfinite(k2) and k1 > 1e-6 and k2 > 1e-6:
                    # Ratio of high-load to low-load tangent stiffness: EA_2 / EA_1 = k_1 / k_2.
                    # Note: motor friction reversal on step 0->1 lowers k1 (raises apparent EA_1),
                    # which biases ratio DOWN (<1), never UP (>1).
                    ratio_ea = float(k1 / k2)
                    if is_companion:
                        companion_rev_friction_n.append(float(0.5 * tr1["d_force"] * max(0.0, 1.0 - k1 / k2)))
                        companion_ea_ratios.append(ratio_ea)
                    else:
                        ea_nom = float(stiffness)
                        ea1 = float(ea_nom / k1)
                        ea2 = float(ea_nom / k2)
                        f1_mid = 0.5 * (float(forces[0]) + float(forces[1]))
                        f2_mid = 0.5 * (float(forces[1]) + float(forces[2]))
                        primary_step1_ea.append(ea1)
                        primary_step2_ea.append(ea2)
                        primary_step1_fmid.append(f1_mid)
                        primary_step2_fmid.append(f2_mid)
                        primary_ea_ratios.append(ratio_ea)
                        if f2_mid - f1_mid > 1e-3:
                            primary_dea_df.append(float((ea2 - ea1) / (f2_mid - f1_mid)))

        if step_h_list:
            rec = {
                "sweep_idx": sweep_idx,
                "sensor": sensor,
                "h_median": float(np.median(step_h_list)),
                "h_max": float(max(step_h_list)),
                "k_el_median": float(np.median(step_k_el_list)),
                "k_set_median": float(np.median(step_k_set_list)),
                "t_start_s": _probe_clock_s(levels, 0),
                "t_end_s": _probe_clock_s(levels, len(levels) - 1),
            }
            if pair_id is not None:
                key = (sweep_idx, direction, str(pair_id), sensor)
                role = "antiphase" if is_companion else "primary"
                cycle_records.setdefault(key, {})[role] = rec
            if not is_companion:
                primary_by_sensor.setdefault(sensor, []).append(rec)

    if loading_trace_steps == 0:
        return None

    # Hysteresis cross-check from primary-vs-companion cycles and recovery analysis.
    cycle_ratio_h: List[float] = []
    between_half_el_spread: List[float] = []
    tau_rec_direct: List[float] = []
    tau_rec_lower_bounds: List[float] = []
    tau_rec_upper_bounds: List[float] = []
    companion_retention_ratios: List[float] = []

    for pair in cycle_records.values():
        prim = pair.get("primary")
        comp = pair.get("antiphase")
        if prim is None or comp is None:
            continue
        k_el_mean = 0.5 * (prim["k_el_median"] + comp["k_el_median"])
        if k_el_mean > 1e-6:
            between_half_el_spread.append(abs(prim["k_el_median"] - comp["k_el_median"]) / k_el_mean)
        if comp["h_median"] < 0.05 and comp["k_set_median"] > 1e-6:
            cycle_ratio_h.append(max(0.0, prim["k_set_median"] / comp["k_set_median"] - 1.0))
        if prim["h_max"] >= 0.05 and prim["t_end_s"] is not None and comp["t_start_s"] is not None:
            dt_pair = comp["t_start_s"] - prim["t_end_s"]
            if dt_pair > 0.5:
                rec_frac = float(np.clip(comp["h_max"] / prim["h_max"], 0.0, 1.0))
                companion_retention_ratios.append(1.0 - rec_frac)
                if 0.15 <= rec_frac <= 0.85:
                    tau_rec_direct.append(float(-dt_pair / np.log(1.0 - rec_frac)))
                elif rec_frac < 0.15:
                    # Less than 15% recovered over dt_pair -> lower bound on tau_rec.
                    tau_rec_lower_bounds.append(float(-dt_pair / np.log(1.0 - 0.15)))

    # Inter-sweep same-sensor recovery upper bound (if a later sweep recovers fresh creep).
    for sensor_recs in primary_by_sensor.values():
        ordered = [r for r in sensor_recs if r["t_start_s"] is not None and r["t_end_s"] is not None]
        ordered.sort(key=lambda r: r["t_start_s"])
        for earlier, later in zip(ordered, ordered[1:]):
            dt_sweep = later["t_start_s"] - earlier["t_end_s"]
            if dt_sweep > 10.0 and earlier["h_max"] >= 0.05:
                rec_frac = float(np.clip(later["h_max"] / earlier["h_max"], 0.0, 1.0))
                if rec_frac >= 0.5:
                    tau_rec_upper_bounds.append(float(-dt_sweep / np.log(0.5)))

    # Friction reversal asymmetry between elastic loading and settled unloading.
    reversal_friction_n = None
    unload_to_elastic_ratio = None
    if elastic_est is not None and unloading_est is not None:
        k_el_hat = float(elastic_est["k_hat"])
        k_un_hat = float(unloading_est["k_hat"])
        if k_el_hat > 1e-6 and k_un_hat > 1e-6:
            unload_to_elastic_ratio = float(k_el_hat / k_un_hat)  # EA_unload / EA_elastic
            if unload_df_abs:
                med_df = float(np.median(unload_df_abs))
                reversal_friction_n = float(max(0.0, 0.5 * med_df * (1.0 - k_un_hat / k_el_hat)))

    h_hat = float(np.median(creep_h_values)) if creep_h_values else 0.0
    tau_load_hat = float(np.median(tau_load_values)) if tau_load_values else None
    # Successive probe ratios during ordinary sweeps have confounded loading history, pulley
    # friction, motor settling, and held-motor motion; never claim recovery identification from
    # them. Retain raw retention ratios and apparent bounds strictly as unidentified observables.
    tau_rec_apparent_lb = float(np.median(tau_rec_lower_bounds)) if tau_rec_lower_bounds else None
    tau_rec_apparent_ub = float(np.min(tau_rec_upper_bounds)) if tau_rec_upper_bounds else None
    bounds_consistent = True
    if (
        tau_rec_apparent_lb is not None
        and tau_rec_apparent_ub is not None
        and tau_rec_apparent_lb > tau_rec_apparent_ub
    ):
        bounds_consistent = False
        tau_rec_apparent_lb = None
        tau_rec_apparent_ub = None

    if not creep_h_values:
        rec_status = "not_applicable_no_transient"
    else:
        rec_status = "unidentified"

    # Experimental force-dependent tangent stiffness EA(F) from existing [1x->2x] vs [2x->3x] steps.
    ea_low_med = float(np.median(primary_step1_ea)) if primary_step1_ea else None
    ea_high_med = float(np.median(primary_step2_ea)) if primary_step2_ea else None
    f_low_med = float(np.median(primary_step1_fmid)) if primary_step1_fmid else None
    f_high_med = float(np.median(primary_step2_fmid)) if primary_step2_fmid else None
    ratio_med = float(np.median(primary_ea_ratios)) if primary_ea_ratios else None
    dea_df_med = float(np.median(primary_dea_df)) if primary_dea_df else None
    comp_ratio_med = float(np.median(companion_ea_ratios)) if companion_ea_ratios else None
    if ratio_med is None:
        nonlin_status = "insufficient_force_levels"
    elif ratio_med >= 1.10 and (len(primary_ea_ratios) == 1 or float(np.percentile(primary_ea_ratios, 25.0)) > 1.02):
        # True load-stiffening pushes EA_high/EA_low > 1; friction reversal only biases it < 1.
        nonlin_status = "detected_stiffening"
    elif ratio_med <= 0.88:
        nonlin_status = "confounded_by_friction_reversal"
    else:
        nonlin_status = "linear_within_uncertainty"

    return {
        "elastic_stiffness_n": float(elastic_est["stiffness_n"]) if elastic_est else None,
        "settled_loading_stiffness_n": float(settled_loading_est["stiffness_n"]) if settled_loading_est else None,
        "unloading_stiffness_n": float(unloading_est["stiffness_n"]) if unloading_est else None,
        "elastic_estimate": elastic_est,
        "apparent_transient_compliance": {
            "apparent_transient_fraction": h_hat,
            "apparent_transient_tau_s": tau_load_hat,
            "transient_steps": _summary_stats(creep_h_values),
            "primary_loading_steps": _summary_stats(primary_h_values),
            "primary_vs_companion_ratio": _summary_stats(cycle_ratio_h),
            "tau_distribution_s": _summary_stats(tau_load_values),
            "note": (
                "Apparent exponential step compliance; cannot separate cable viscoelastic creep "
                "from pulley bearing friction, motor torque dynamics, held-motor trajectories, "
                "command latency, or prior loading history from single load steps."
            ),
        },
        "hysteretic_fraction": {
            "estimate": h_hat,
            "attribution": "apparent_transient_unattributed",
            "transient_creeping_steps": _summary_stats(creep_h_values),
            "primary_loading_steps": _summary_stats(primary_h_values),
            "primary_vs_companion_ratio": _summary_stats(cycle_ratio_h),
        },
        "loading_time_constant_s": {
            "estimate": tau_load_hat,
            "attribution": "apparent_transient_unattributed",
            "distribution": _summary_stats(tau_load_values),
        },
        "force_dependent_stiffness": {
            "status": nonlin_status,
            "ea_low_n": ea_low_med,
            "ea_high_n": ea_high_med,
            "force_low_mid_n": f_low_med,
            "force_high_mid_n": f_high_med,
            "ea_high_to_low_ratio": ratio_med,
            "d_ea_per_n": dea_df_med,
            "companion_ea_high_to_low_ratio": comp_ratio_med,
            "primary_ratio_distribution": _summary_stats(primary_ea_ratios),
        },
        "friction_and_stick_slip": {
            "reversal_friction_n": reversal_friction_n,
            "companion_reversal_friction_n": (
                float(np.median(companion_rev_friction_n)) if companion_rev_friction_n else None
            ),
            "friction_reversal_filtered": bool(elastic_est.get("friction_reversal_filtered")) if elastic_est else False,
            "unloading_to_elastic_stiffness_ratio": unload_to_elastic_ratio,
            "breakaway_delay_s": _summary_stats(breakaway_delays),
            "stick_slip_step_count": int(stick_slip_steps),
            "loading_steps_analyzed": int(loading_trace_steps),
        },
        "slow_recovery": {
            "tau_rec_s": None,
            "apparent_lower_bound_s": tau_rec_apparent_lb,
            "apparent_upper_bound_s": tau_rec_apparent_ub,
            "bounds_consistent": bool(bounds_consistent),
            "companion_retention_ratio": _summary_stats(companion_retention_ratios),
            "unload_drift_deg_per_s": _summary_stats(unload_drifts),
            "note": (
                "Recovery time constant is unidentified from ordinary sweep probes because "
                "inter-probe loading history and pulley/motor friction are uncontrolled."
            ),
        },
        "cogging": {
            "antiphase_pairs": int(elastic_est["num_antiphase_pairs"]) if elastic_est else 0,
            "elastic_antiphase_pairs": int(elastic_est["num_elastic_antiphase_pairs"]) if elastic_est else 0,
            "between_half_elastic_spread": _summary_stats(between_half_el_spread),
        },
        "identifiability": {
            "apparent_elastic_stiffness": "observed" if elastic_est is not None else "unidentified",
            "apparent_transient_compliance": "observed" if creep_h_values else "not_observed",
            "cable_hysteresis": "unidentified",
            "hysteretic_fraction": "unidentified",
            "loading_time_constant": "unidentified" if tau_load_hat is not None else "not_applicable_no_transient",
            "force_dependent_stiffness": nonlin_status,
            "friction_and_stick_slip": "observed",
            "recovery_time_constant": rec_status,
        },
    }
