from __future__ import annotations

from autocal.slideprinter_2d.ellipse_solver import solve_anchor_proposal_lsq

from autocal._autocal_common import *  # noqa: F401,F403
from autocal.slideprinter_2d.alternating_refinement import run_alternating_refinement
from autocal.slideprinter_2d.initialize_pass import run_initialize_pass
from autocal.slideprinter_2d.scale_polish import apply_final_scale_polish, run_uniform_scale_polish


def _opt_float(value: object) -> Optional[float]:
    return float(value) if isinstance(value, (int, float)) and np.isfinite(float(value)) else None


def _parse_pos_sigma(raw: object) -> Optional[float]:
    if raw is None:
        return None
    try:
        v = float(raw)
    except (TypeError, ValueError):
        return None
    return v if np.isfinite(v) and v > 0.0 else None


def _ellipse_prefit_score(transformed_dataset: dict) -> Tuple[float, int, int]:
    sweeps = transformed_dataset.get("sweeps")
    if not isinstance(sweeps, list) or not sweeps:
        return float("inf"), 0, 0
    rms_values: List[float] = []
    invalid_sweeps = 0
    for sweep in sweeps:
        if not isinstance(sweep, dict):
            continue
        points = sweep.get("data_points")
        if not isinstance(points, list) or len(points) < 5:
            invalid_sweeps += 1
            continue
        d_vals, s_vals = [], []
        for pt in points:
            if not isinstance(pt, dict):
                continue
            try:
                d = float(pt.get("l_drive", pt.get("l_drive_mu")))
                s = float(pt.get("l_sensor", pt.get("l_sensor_mu")))
            except (TypeError, ValueError):
                continue
            if np.isfinite(d) and np.isfinite(s):
                d_vals.append(d)
                s_vals.append(s)
        if len(d_vals) < 5:
            invalid_sweeps += 1
            continue
        fit = fit_ellipse_from_sweep(np.asarray(d_vals), np.asarray(s_vals), residual_threshold=float("inf"), min_points=5, square_inputs=False)
        if np.isfinite(fit.residual_rms):
            rms_values.append(float(fit.residual_rms))
        else:
            invalid_sweeps += 1
    if not rms_values:
        return float("inf"), 0, invalid_sweeps
    arr = np.asarray(rms_values, dtype=float)
    return float(np.sum(2.0 * (np.sqrt(1.0 + arr * arr) - 1.0)) + 4.0 * invalid_sweeps), len(rms_values), invalid_sweeps


def _rank_better(rank_try: float, total_try: float, rank_ref: float, total_ref: float) -> bool:
    rt_ok, rr_ok = bool(np.isfinite(rank_try)), bool(np.isfinite(rank_ref))
    if rt_ok and rr_ok:
        tol = max(1e-9, 1e-4 * max(1.0, abs(float(rank_ref))))
        if float(rank_try) + tol < float(rank_ref):
            return True
        if abs(float(rank_try) - float(rank_ref)) <= tol:
            return bool(np.isfinite(total_try) and (not np.isfinite(total_ref) or float(total_try) + 1e-12 < float(total_ref)))
        return False
    if rt_ok != rr_ok:
        return rt_ok
    return bool(np.isfinite(total_try) and (not np.isfinite(total_ref) or float(total_try) + 1e-12 < float(total_ref)))


def _build_locked_filter_dataset(
    source_dataset: dict,
    anchors_eval: np.ndarray,
    num_anchors: int,
    *,
    pointwise_enabled: bool,
    sweep_enabled: bool,
    cost_kwargs: Dict[str, Any],
) -> Tuple[Optional[dict], Dict[str, object]]:
    info: Dict[str, object] = {
        "attempted": True, "success": False, "message": "not_run",
        "pointwise_enabled": bool(pointwise_enabled), "sweep_wise_enabled": bool(sweep_enabled),
        "sweeps_in": 0, "sweeps_out": 0, "points_in": 0, "points_out": 0,
        "sweeps_dropped_by_sweep_mask": 0, "sweeps_dropped_empty_after_point_mask": 0, "point_mask_mismatch_sweeps": 0,
    }
    if not (pointwise_enabled or sweep_enabled):
        info["message"] = "mask lock skipped (no filtering enabled)"
        return None, info
    sweeps_in = source_dataset.get("sweeps")
    if not isinstance(sweeps_in, list):
        info["message"] = "mask lock skipped (dataset has no sweeps list)"
        return None, info
    info["sweeps_in"] = len(sweeps_in)
    anchors_arr = np.asarray(anchors_eval, dtype=float)
    if anchors_arr.ndim != 2 or anchors_arr.shape[0] != num_anchors or not np.all(np.isfinite(anchors_arr)):
        info["message"] = "mask lock skipped (invalid anchors)"
        return None, info
    try:
        cost_fn = _build_ellipse_cost_function(
            source_dataset, **cost_kwargs,
            pointwise_filtering=bool(pointwise_enabled), sweep_wise_filtering=bool(sweep_enabled),
        )
        if not hasattr(cost_fn, "_pointwise_entries"):
            info["message"] = "mask lock skipped (cost function has no pointwise entries API)"
            return None, info
        entries_obj = cost_fn._pointwise_entries(anchors_arr)
        if not isinstance(entries_obj, tuple) or not entries_obj:
            info["message"] = "mask lock skipped (pointwise entries unavailable)"
            return None, info
        entries = list(entries_obj[0]) if isinstance(entries_obj[0], (list, tuple)) else []
        keep_mask_arr = None
        if sweep_enabled:
            if not hasattr(cost_fn, "_sweep_wise_keep_mask"):
                info["message"] = "mask lock skipped (cost function has no sweep mask API)"
                return None, info
            metrics = [float(e.get("sweep_metric", float("inf"))) if isinstance(e, dict) else float("inf") for e in entries]
            km_obj = cost_fn._sweep_wise_keep_mask(metrics)
            km = km_obj[0] if isinstance(km_obj, tuple) and km_obj else None
            if km is not None:
                keep_mask_arr = np.asarray(km, dtype=bool).reshape(-1)

        sweeps_out, drop_sw, drop_empty, mismatch, pts_in, pts_out = [], 0, 0, 0, 0, 0
        for idx, sweep in enumerate(sweeps_in):
            if not isinstance(sweep, dict):
                continue
            if keep_mask_arr is not None and idx < keep_mask_arr.size and not bool(keep_mask_arr[idx]):
                drop_sw += 1
                continue
            s_out = dict(sweep)
            pts_raw = sweep.get("data_points")
            if not isinstance(pts_raw, list):
                sweeps_out.append(s_out)
                continue
            pts_in += len(pts_raw)
            pts_keep = list(pts_raw)
            if pointwise_enabled and idx < len(entries) and isinstance(entries[idx], dict):
                mask = entries[idx].get("_inlier_mask")
                if isinstance(mask, np.ndarray):
                    m_arr = np.asarray(mask, dtype=bool).reshape(-1)
                    if m_arr.size == len(pts_raw):
                        pts_keep = [pt for pt, k in zip(pts_raw, m_arr.tolist()) if k]
                    else:
                        mismatch += 1
            if pts_raw and not pts_keep:
                drop_empty += 1
                continue
            pts_out += len(pts_keep)
            s_out["data_points"] = pts_keep
            sweeps_out.append(s_out)

        info.update(
            points_in=pts_in, points_out=pts_out, sweeps_dropped_by_sweep_mask=drop_sw,
            sweeps_dropped_empty_after_point_mask=drop_empty, point_mask_mismatch_sweeps=mismatch,
        )
        if not sweeps_out:
            info["message"] = "mask lock skipped (all sweeps dropped)"
            return None, info
        info.update(success=True, message="mask lock dataset created", sweeps_out=len(sweeps_out))
        return {**source_dataset, "sweeps": sweeps_out}, info
    except Exception as exc:
        info["message"] = f"mask lock failed: {exc}"
        return None, info


def estimate_effective_radii_with_spool_model(
    dataset: dict,
    anchors: np.ndarray,
    *,
    find_radii_mode: str,
    find_buildup_mode: str,
    base_radii_mm: np.ndarray,
    modeled_buildup_factor: np.ndarray,
    spool_to_motor_gearing_factor: np.ndarray,
    mechanical_advantage: np.ndarray,
    lines_per_spool: np.ndarray,
    r0_bounds: Optional[Tuple[float, float]],
    b_bounds: Optional[Tuple[float, float]],
    r0_prior_sigma_mm: Optional[float],
    b_prior_sigma: Optional[float],
    spool_outer_iters: int,
    theta0_mode: str,
    solve_restarts: int,
    solve_iterations: int,
    solve_optimizer: str,
    pointwise_residual_mode: str,
    pointwise_filtering: bool,
    pointwise_global_mad: bool,
    sweep_wise_filtering: bool,
    sweep_metric: str,
    use_noise_mean: bool,
    sigma_source: str,
    robust_debug: bool,
    prefer_zero_tension_angles: bool = False,
    filter_schedule: Optional[Sequence[Any]] = None,
    initial_radii_mm: Optional[np.ndarray] = None,
    initial_buildup_factor: Optional[np.ndarray] = None,
    enable_prefit: bool = True,
    enable_bootstrap_anchor_refresh: bool = True,
) -> Tuple[np.ndarray, np.ndarray, SpoolModelParams, dict, Dict[str, object]]:
    base = np.asarray(base_radii_mm, dtype=float).reshape(-1)
    num_anchors = int(base.size)
    if num_anchors <= 0 or not np.all(np.isfinite(base)) or np.any(base <= 0.0):
        raise ValueError("Cannot estimate radii without finite positive base radii.")
    mode_r, mode_b = _normalize_spool_find_mode(find_radii_mode), _normalize_spool_find_mode(find_buildup_mode)
    theta0_mode_norm = _normalize_theta0_mode(theta0_mode)
    search_r, search_b = _spool_mode_enabled(mode_r), _spool_mode_enabled(mode_b)
    if not (search_r or search_b):
        raise ValueError("spool estimation requires find_radii and/or find_buildup_factor")

    modeled_b = np.asarray(modeled_buildup_factor, dtype=float).reshape(-1)
    spool_to_motor = np.asarray(spool_to_motor_gearing_factor, dtype=float).reshape(-1)
    mech_adv = np.asarray(mechanical_advantage, dtype=float).reshape(-1)
    lines = np.asarray(lines_per_spool, dtype=float).reshape(-1)
    if any(arr.size != num_anchors for arr in (modeled_b, spool_to_motor, mech_adv, lines)):
        raise ValueError("spool parameter length mismatch for radii estimation")

    lo_r, hi_r = _resolve_r0_bounds(base, find_radii_mode=mode_r, r0_bounds=r0_bounds) if search_r else (np.zeros(0), np.zeros(0))
    lo_b, hi_b = _resolve_b_bounds(modeled_b, find_buildup_mode=mode_b, b_bounds=b_bounds) if search_b else (np.zeros(0), np.zeros(0))
    lo = np.concatenate([a for a in (lo_r, lo_b) if a.size]).astype(float) if (lo_r.size or lo_b.size) else np.zeros(0)
    hi = np.concatenate([a for a in (hi_r, hi_b) if a.size]).astype(float) if (hi_r.size or hi_b.size) else np.zeros(0)

    sigma_r = _parse_pos_sigma(r0_prior_sigma_mm)
    sigma_b = _parse_pos_sigma(b_prior_sigma) if b_prior_sigma is not None else (float(_DEFAULT_B_PRIOR_SIGMA) if search_b else None)
    sigma_rpair = (max(sigma_r, 1e-6) if sigma_r is not None else float(_DEFAULT_RADIUS_PAIR_SIGMA_MM)) if (search_r and mode_r == "per-anchor" and num_anchors > 1) else None

    anchors_current = np.asarray(anchors, dtype=float)
    if anchors_current.ndim != 2 or anchors_current.shape[0] != num_anchors:
        raise ValueError("anchor estimate shape mismatch")
    if not np.all(np.isfinite(anchors_current)):
        raise ValueError("anchor estimate contains non-finite values")

    cost_common = {
        "pointwise_residual_mode": str(pointwise_residual_mode),
        "pointwise_global_mad": bool(pointwise_global_mad),
        "sweep_metric": str(sweep_metric),
        "use_noise_mean": bool(use_noise_mean),
        "noise_normalized": True,
        "sigma_source": str(sigma_source),
    }

    requested_schedule = _parse_filter_schedule(filter_schedule if filter_schedule is not None else ("warmup",), label="filter_schedule")
    if len(requested_schedule) > 1:
        anchors_seed = anchors_current
        radii_seed = None if initial_radii_mm is None else np.asarray(initial_radii_mm, dtype=float).reshape(-1)
        buildup_seed = None if initial_buildup_factor is None else np.asarray(initial_buildup_factor, dtype=float).reshape(-1)
        schedule_history, final_tuple, final_cal = [], None, None
        const_ds: Optional[dict] = None
        const_info: Dict[str, object] = {"attempted": False, "success": False, "message": "not_attempted"}

        for s_idx, pass_raw in enumerate(requested_schedule):
            kind = _normalize_filter_schedule_pass(pass_raw, label="filter_schedule")
            p_prefit = bool(enable_prefit) if s_idx == 0 else False
            p_boot = bool(enable_bootstrap_anchor_refresh) if s_idx == 0 else False
            p_ds = dataset
            if kind == "warmup":
                const_ds = None
                const_info = {"attempted": False, "success": False, "message": "mask cleared by warmup pass"}
                p_pw, p_sw = False, False
            elif kind == "dynamic":
                p_pw, p_sw = bool(pointwise_filtering), bool(sweep_wise_filtering)
            else:
                if not isinstance(const_ds, dict):
                    raise ValueError("filter_schedule constant pass requires a locked mask from a prior dynamic pass")
                p_ds, p_pw, p_sw = const_ds, False, False

            eff_r_p, fit_a_p, sp_p, tr_p, info_p = estimate_effective_radii_with_spool_model(
                p_ds, anchors_seed,
                find_radii_mode=find_radii_mode, find_buildup_mode=find_buildup_mode, base_radii_mm=base_radii_mm,
                modeled_buildup_factor=modeled_buildup_factor, spool_to_motor_gearing_factor=spool_to_motor_gearing_factor,
                mechanical_advantage=mechanical_advantage, lines_per_spool=lines_per_spool, r0_bounds=r0_bounds,
                b_bounds=b_bounds, r0_prior_sigma_mm=r0_prior_sigma_mm, b_prior_sigma=b_prior_sigma,
                spool_outer_iters=spool_outer_iters, theta0_mode=theta0_mode, solve_restarts=solve_restarts,
                solve_iterations=solve_iterations, solve_optimizer=solve_optimizer, pointwise_residual_mode=pointwise_residual_mode,
                pointwise_filtering=p_pw, pointwise_global_mad=pointwise_global_mad, sweep_wise_filtering=p_sw,
                sweep_metric=sweep_metric, use_noise_mean=use_noise_mean, sigma_source=sigma_source,
                robust_debug=robust_debug, prefer_zero_tension_angles=prefer_zero_tension_angles, filter_schedule=None,
                initial_radii_mm=radii_seed, initial_buildup_factor=buildup_seed,
                enable_prefit=p_prefit, enable_bootstrap_anchor_refresh=p_boot,
            )
            cal_p = calibrate_elliptical(
                tr_p, output_path=None, num_restarts=int(solve_restarts), max_iterations=int(solve_iterations),
                method=str(solve_optimizer), verbose=False, use_parallel=False, pointwise_residual_mode=str(pointwise_residual_mode),
                robust_debug=bool(robust_debug), pointwise_filtering=p_pw, pointwise_global_mad=bool(pointwise_global_mad),
                sweep_wise_filtering=p_sw, sweep_metric=str(sweep_metric), use_noise_mean=bool(use_noise_mean),
                sigma_source=str(sigma_source), generate_report=False, residuals_csv=None, initial_guess=np.asarray(fit_a_p, dtype=float),
            )
            if kind == "dynamic":
                const_info["attempted"] = True
                m_ds, m_info = _build_locked_filter_dataset(
                    p_ds, np.asarray(cal_p.get("anchors"), dtype=float), num_anchors,
                    pointwise_enabled=bool(pointwise_filtering), sweep_enabled=bool(sweep_wise_filtering), cost_kwargs=cost_common,
                )
                const_info.update(m_info)
                const_ds = m_ds if isinstance(m_ds, dict) else None

            schedule_history.append({
                "filter_pass_index": s_idx + 1, "filter_pass": kind, "prefit_enabled": p_prefit, "bootstrap_enabled": p_boot,
                "pointwise_filtering": p_pw, "sweep_wise_filtering": p_sw,
                "constant_mask_available": isinstance(const_ds, dict),
                "constant_mask_applied": kind == "constant" and isinstance(const_ds, dict),
                "final_scale_polish_attempted": bool(((info_p.get("final_scale_polish") or {}).get("attempted", False)) if isinstance(info_p, dict) else False),
                "cost_noise_normalized": _opt_float(cal_p.get("cost")),
                "anchors": np.asarray(cal_p.get("anchors"), dtype=float).tolist(),
                "effective_radii_mm": np.asarray(eff_r_p, dtype=float).tolist(),
            })
            anchors_seed = np.asarray(cal_p.get("anchors"), dtype=float)
            radii_seed = np.asarray(eff_r_p, dtype=float)
            buildup_seed = np.asarray(info_p.get("best_modeled_buildup_factor", modeled_b.tolist()), dtype=float).reshape(-1)
            final_tuple, final_cal = (radii_seed, np.asarray(fit_a_p, dtype=float), sp_p, tr_p, info_p), cal_p

        if final_tuple is None:
            raise RuntimeError("filter-schedule loop failed to produce a spool-fit result")
        eff_r_f, fit_a_f, sp_f, tr_f, info_f = final_tuple
        out_info = {**info_f, "filter_schedule_requested": [str(v) for v in requested_schedule], "filter_schedule_history": schedule_history, "filter_schedule_constant_mask": dict(const_info)}
        if isinstance(final_cal, dict):
            out_info["filter_schedule_final_calibration"] = final_cal
        return eff_r_f, fit_a_f, sp_f, tr_f, out_info

    kinds = _spool_opt_kinds(num_anchors=num_anchors, find_radii_mode=mode_r, find_buildup_mode=mode_b)
    outer_iters, inner_iters = max(1, int(spool_outer_iters)), 30
    dataset_params_cache: Dict[Tuple[Tuple[float, ...], Tuple[float, ...]], Tuple[SpoolModelParams, dict]] = {}
    cost_fn_cache: List[Tuple[dict, EllipseCostFunction]] = []
    eval_bundle_cache: List[Tuple[dict, Tuple[float, ...], Dict[str, object]]] = []

    def _build_dataset_and_params(radii_mm: np.ndarray, buildup_factor: np.ndarray) -> Tuple[SpoolModelParams, dict]:
        key = (tuple(np.asarray(radii_mm, dtype=float).reshape(-1)), tuple(np.asarray(buildup_factor, dtype=float).reshape(-1)))
        if key in dataset_params_cache:
            return dataset_params_cache[key]
        sp = build_spool_model_params(
            dataset, base_radii_mm=base, modeled_radii_mm=radii_mm, modeled_buildup_factor=buildup_factor,
            spool_to_motor_gearing_factor=spool_to_motor, mechanical_advantage=mech_adv, lines_per_spool=lines,
            base_buildup_factor=np.zeros(num_anchors, dtype=float), theta0_mode=theta0_mode_norm,
            prefer_zero_tension_angles=bool(prefer_zero_tension_angles),
        )
        res = (sp, dataset_with_modeled_lengths(dataset, sp, prefer_zero_tension_angles=bool(prefer_zero_tension_angles), copy_metadata=False))
        dataset_params_cache[key] = res
        if len(dataset_params_cache) > 16:
            del dataset_params_cache[next(iter(dataset_params_cache))]
        return res

    def _prior_cost(radii_mm: np.ndarray, buildup_factor: np.ndarray) -> float:
        prior = 0.0
        r_arr = np.asarray(radii_mm, dtype=float).reshape(-1)
        if search_r and sigma_r is not None:
            prior += float(((np.median(r_arr) - np.median(base)) / sigma_r) ** 2) if mode_r == "global" else float(np.sum(((r_arr - base) / sigma_r) ** 2))
        if search_b and sigma_b is not None:
            b_arr = np.asarray(buildup_factor, dtype=float).reshape(-1)
            prior += float(((np.median(b_arr) - np.median(modeled_b)) / sigma_b) ** 2) if mode_b == "global" else float(np.sum(((b_arr - modeled_b) / sigma_b) ** 2))
        if sigma_rpair is not None:
            prior += float(np.sum(((r_arr - float(np.mean(r_arr))) / sigma_rpair) ** 2))
        return prior

    def _spool_anchor_step_gate(start_total: float, fitted_total: float) -> Tuple[bool, float, float]:
        if not (np.isfinite(start_total) and np.isfinite(fitted_total)):
            return False, float("nan"), float("nan")
        impr = float(start_total) - float(fitted_total)
        thresh = max(1e-9, float(_SPOOL_ANCHOR_STEP_IMPROVE_REL) * max(1.0, abs(float(start_total))))
        return bool(impr > thresh), impr, thresh

    def _cached_cost_fn(ds: dict) -> Optional[EllipseCostFunction]:
        for ds_ref, cf in reversed(cost_fn_cache):
            if ds_ref is ds:
                return cf
        try:
            cf = _build_ellipse_cost_function(ds, **cost_common, pointwise_filtering=bool(pointwise_filtering), sweep_wise_filtering=bool(sweep_wise_filtering))
        except Exception:
            return None
        cost_fn_cache.append((ds, cf))
        if len(cost_fn_cache) > 16:
            del cost_fn_cache[:-16]
        return cf

    def _get_eval_state(ds: dict, anchors_eval: np.ndarray) -> Dict[str, object]:
        vec = np.asarray(anchors_eval, dtype=float).ravel()
        key = tuple(float(v) for v in vec.tolist())
        for ds_ref, k_ref, st_ref in reversed(eval_bundle_cache):
            if ds_ref is ds and k_ref == key:
                return st_ref
        cf = _cached_cost_fn(ds)
        st: Dict[str, object] = {
            "anchor_vec": vec, "legacy_cost": float("inf"), "legacy_ready": False, "cost_fn": cf,
            "detailed_total_cost": None, "base_noise_metrics": {}, "base_risk_metric": None,
            "rows": None, "rescored_noise_metrics": None, "rescored_risk_metric": None,
        }
        if cf is not None:
            try:
                det = cf.evaluate_detailed(vec)
                bn = dict(det.noise_metrics) if isinstance(det.noise_metrics, dict) else {}
                st.update(detailed_total_cost=float(det.total_cost), base_noise_metrics=bn, base_risk_metric=_trimmed_risk_metric_from_components(bn))
            except Exception:
                pass
        eval_bundle_cache.append((ds, key, st))
        if len(eval_bundle_cache) > 64:
            del eval_bundle_cache[:-64]
        return st

    def _ensure_legacy_cost(st: Dict[str, object], ds: dict, anchors_eval: np.ndarray) -> float:
        if st["legacy_ready"]:
            return float(st["legacy_cost"])
        legacy = float("inf")
        default_eval = globals().get("_DEFAULT_EVALUATE_COST_AT_ANCHORS")
        overridden = callable(default_eval) and _evaluate_cost_at_anchors is not default_eval
        cf = st["cost_fn"]
        if not overridden and cf is not None and callable(getattr(cf, "evaluate", None)):
            try:
                legacy = float(cf.evaluate(st["anchor_vec"]))
            except Exception:
                legacy = float("inf")
        if overridden or not np.isfinite(legacy):
            legacy = float(_evaluate_cost_at_anchors(ds, anchors_eval, **cost_common, pointwise_filtering=bool(pointwise_filtering), sweep_wise_filtering=bool(sweep_wise_filtering)))
        st["legacy_cost"], st["legacy_ready"] = legacy, True
        return legacy

    def _ensure_rescored(st: Dict[str, object]) -> Tuple[Optional[List[dict]], dict, Optional[float]]:
        if isinstance(st["rescored_noise_metrics"], dict):
            return st["rows"], dict(st["rescored_noise_metrics"]), _opt_float(st["rescored_risk_metric"])
        rows, nm = None, dict(st["base_noise_metrics"]) if isinstance(st["base_noise_metrics"], dict) else {}
        cf = st["cost_fn"]
        if cf is not None and callable(getattr(cf, "pointwise_residual_rows", None)):
            try:
                rows = cf.pointwise_residual_rows(st["anchor_vec"])
                sig_m = nm.get("sigma_model_mm") if _float_or_none(nm.get("sigma_model_mm")) is not None else nm.get("sigma_used_mm")
                nm = {**nm, **_compute_tau_mad_rescore_from_rows(
                    rows,
                    cost_noise_normalized_old=st["detailed_total_cost"] if st["detailed_total_cost"] is not None else nm.get("cost_noise_normalized_old"),
                    chi2_red_old=nm.get("chi2_red"), sigma_model_mm=sig_m, params_count=nm.get("params"),
                )}
            except Exception:
                pass
        risk = _trimmed_risk_metric_from_components(nm)
        st["rows"], st["rescored_noise_metrics"], st["rescored_risk_metric"] = rows, dict(nm), risk
        return rows, nm, risk

    def _eval_bundle(ds: dict, anchors_eval: np.ndarray, *, noise_metrics_hint: Optional[dict] = None, rows_policy: str = "if_missing", need_legacy_cost: bool = False):
        if isinstance(noise_metrics_hint, dict):
            nm = dict(noise_metrics_hint)
            risk = _trimmed_risk_metric_from_components(nm)
            leg = _ensure_legacy_cost(_get_eval_state(ds, anchors_eval), ds, anchors_eval) if need_legacy_cost else float("inf")
            return leg, nm, None, risk
        st = _get_eval_state(ds, anchors_eval)
        nm = dict(st["base_noise_metrics"]) if isinstance(st["base_noise_metrics"], dict) else {}
        risk = _opt_float(st["base_risk_metric"]) or _trimmed_risk_metric_from_components(nm)
        rows = None
        if rows_policy == "always" or (rows_policy == "if_missing" and _float_or_none(nm.get("chi2_red_tau_d_trimmed_direct")) is None):
            rows, nm, risk = _ensure_rescored(st)
        leg = _ensure_legacy_cost(st, ds, anchors_eval) if need_legacy_cost else float("inf")
        return leg, nm, rows, risk

    def _data_cost(ds: dict, anchors_eval: np.ndarray, blend_weight: float = _SCORE_UI_LAYERED_RISK_BLEND_WEIGHT) -> float:
        leg, _, _, risk = _eval_bundle(ds, anchors_eval, rows_policy="if_missing", need_legacy_cost=True)
        return float(leg + blend_weight * max(float(risk), 0.0)) if np.isfinite(leg) and risk is not None and np.isfinite(risk) else float(leg)

    def _spool_rank_score(ds: dict, anchors_eval: np.ndarray, *, noise_metrics_hint: Optional[dict] = None) -> Tuple[float, Optional[float]]:
        try:
            _, nm, _, risk = _eval_bundle(ds, anchors_eval, noise_metrics_hint=noise_metrics_hint, rows_policy="always")
            m_int = _blend_internal_metric_with_risk(_layered_internal_metric_from_noise_metrics(nm), risk)
            return float(_layered_rank_score_from_internal_metric(m_int)), (None if m_int is None else float(m_int))
        except Exception:
            return float("inf"), None

    def _solve_anchor_proposal(ds: dict, guess: np.ndarray, *, num_restarts: int, max_iterations: int, robust_debug_enabled: bool) -> Dict[str, object]:
        if str(solve_optimizer).strip().lower() == "lm":
            res = solve_anchor_proposal_lsq(
                ds, np.asarray(guess, dtype=float), method="lm", max_iterations=int(max_iterations),
                invalid_sweep_penalty=1e6, robust_loss=False, huber_delta=1.0, pointwise_filter_stage=0,
                pointwise_filtering=bool(pointwise_filtering), sweep_wise_filtering=bool(sweep_wise_filtering), **cost_common,
            )
            out = dict(res) if isinstance(res, dict) else {}
            out["solver"] = str(out.get("solver") or "least_squares_lm")
            return out
        res = calibrate_elliptical(
            ds, output_path=None, num_restarts=int(num_restarts), max_iterations=int(max_iterations),
            method=str(solve_optimizer), verbose=False, use_parallel=False, robust_debug=bool(robust_debug_enabled),
            pointwise_filtering=bool(pointwise_filtering), sweep_wise_filtering=bool(sweep_wise_filtering),
            generate_report=False, residuals_csv=None, initial_guess=np.asarray(guess, dtype=float),
            **{k: v for k, v in cost_common.items() if k != "noise_normalized"},
        )
        out = dict(res) if isinstance(res, dict) else {}
        out["solver"] = str(out.get("solver") or "ellipse_solver")
        return out

    def _extract_noise_metrics(cal_result: object) -> Optional[dict]:
        details = cal_result.get("details") if isinstance(cal_result, dict) else None
        nm = details.get("noise_metrics") if isinstance(details, dict) else None
        return nm if isinstance(nm, dict) else None

    def _uniform_radius_scale(new_r: np.ndarray, old_r: np.ndarray) -> Optional[float]:
        if not search_r or new_r.size == 0 or old_r.size == 0:
            return None
        num, den = float(np.median(new_r)), float(np.median(old_r))
        return float(num / den) if np.isfinite(num) and np.isfinite(den) and num > 0.0 and den > 0.0 else None

    def _radii_respect_bounds(radii_mm: np.ndarray) -> bool:
        if not search_r:
            return True
        try:
            packed = _pack_radii_opt_vector(np.asarray(radii_mm, dtype=float), find_radii_mode=mode_r)
        except Exception:
            return False
        if packed.size != lo_r.size:
            return False
        tol = 1e-9 * max(1.0, float(np.max(np.abs(packed))) if packed.size else 1.0)
        return bool(np.all(packed >= lo_r - tol) and np.all(packed <= hi_r + tol))

    shared_stage_kwargs = dict(
        base=base, modeled_b=modeled_b, num_anchors=num_anchors, mode_r=mode_r, mode_b=mode_b, lo=lo, hi=hi, kinds=kinds,
        inner_iters=inner_iters, solve_restarts=solve_restarts, solve_iterations=solve_iterations, solve_optimizer=solve_optimizer,
        pointwise_residual_mode=pointwise_residual_mode, pointwise_filtering=pointwise_filtering, pointwise_global_mad=pointwise_global_mad,
        sweep_wise_filtering=sweep_wise_filtering, sweep_metric=sweep_metric, use_noise_mean=use_noise_mean, sigma_source=sigma_source,
        pack_spool_opt_vector=_pack_spool_opt_vector, unpack_spool_opt_vector=_unpack_spool_opt_vector,
        build_dataset_and_params=_build_dataset_and_params, prior_cost=_prior_cost, data_cost=_data_cost,
        coordinate_descent_spool=_coordinate_descent_spool, solve_anchor_proposal=_solve_anchor_proposal,
    )

    init_res = run_initialize_pass(
        initial_radii_mm=initial_radii_mm, initial_buildup_factor=initial_buildup_factor, anchors_current=anchors_current,
        enable_prefit=enable_prefit, enable_bootstrap_anchor_refresh=enable_bootstrap_anchor_refresh,
        ellipse_prefit_score=_ellipse_prefit_score, spool_prefit_seed_candidates=_spool_prefit_seed_candidates,
        **shared_stage_kwargs,
    )
    ref_res = run_alternating_refinement(
        radii_current=np.asarray(init_res["radii_current"], dtype=float),
        buildup_current=np.asarray(init_res["buildup_current"], dtype=float),
        anchors_current=np.asarray(init_res["anchors_current"], dtype=float),
        x_current=np.asarray(init_res["x_current"], dtype=float),
        outer_iters=outer_iters, core_objective=_data_cost, spool_rank_score=_spool_rank_score, rank_better=_rank_better,
        spool_seed_candidates=_spool_seed_candidates, extract_noise_metrics=_extract_noise_metrics,
        spool_anchor_step_gate=_spool_anchor_step_gate, **shared_stage_kwargs,
    )
    best = ref_res["best"]
    x_current = np.asarray(ref_res["x_current"], dtype=float)
    anchors_current = np.asarray(ref_res["anchors_current"], dtype=float)

    if best["dataset"] is None or best["spool_params"] is None:
        r_fb, b_fb = _unpack_spool_opt_vector(
            np.clip(x_current, lo, hi) if x_current.size > 0 else x_current,
            num_anchors=num_anchors, find_radii_mode=mode_r, find_buildup_mode=mode_b,
            fixed_radii_mm=base, fixed_buildup_factor=modeled_b,
        )
        sp_fb, ds_fb = _build_dataset_and_params(r_fb, b_fb)
        c_fb, p_fb = _data_cost(ds_fb, anchors_current), _prior_cost(r_fb, b_fb)
        rk_fb, rki_fb = _spool_rank_score(ds_fb, anchors_current)
        best = {
            "cost": c_fb if np.isfinite(c_fb) else float("nan"),
            "total_cost": float(c_fb + p_fb) if np.isfinite(c_fb) and np.isfinite(p_fb) else float("inf"),
            "rank_score": rk_fb if np.isfinite(rk_fb) else float("inf"),
            "rank_internal": None if rki_fb is None else float(rki_fb),
            "radii_mm": np.asarray(r_fb, dtype=float), "buildup_factor": np.asarray(b_fb, dtype=float),
            "anchors": anchors_current, "spool_params": sp_fb, "dataset": ds_fb,
        }

    best, polish_info = apply_final_scale_polish(
        best=best, prior_cost=_prior_cost, spool_rank_score=_spool_rank_score, rank_better=_rank_better,
        run_uniform_scale_polish_fn=lambda **kw: run_uniform_scale_polish(
            search_r=search_r, num_anchors=num_anchors, prior_cost=_prior_cost, data_cost=_data_cost,
            build_dataset_and_params=_build_dataset_and_params, radii_respect_bounds=_radii_respect_bounds,
            uniform_radius_scale=_uniform_radius_scale, **kw,
        ),
    )
    best_obj_cost = float(_data_cost(best["dataset"], np.asarray(best["anchors"], dtype=float)))
    r0_b_info = [float(np.min(lo_r)), float(np.max(hi_r))] if lo_r.size else None
    b_b_info = [float(np.min(lo_b)), float(np.max(hi_b))] if lo_b.size else None
    fit_info: Dict[str, object] = {
        "mode": f"radii={mode_r},buildup={mode_b}", "radii_mode": mode_r, "buildup_mode": mode_b,
        "theta0_mode": theta0_mode_norm, "bounds_mm": r0_b_info, "r0_bounds_mm": r0_b_info, "b_bounds": b_b_info,
        "r0_prior_sigma_mm": sigma_r, "b_prior_sigma": sigma_b, "radii_pair_sigma_mm": sigma_rpair,
        "outer_iters": outer_iters, "inner_iters": inner_iters, "noise_normalized_data_term": True,
        "optimization_objective": "legacy_data_cost + w*risk_trimmed_direct",
        "anchor_step_improvement_rel_threshold": float(_SPOOL_ANCHOR_STEP_IMPROVE_REL),
        "filter_schedule_requested": [str(v) for v in requested_schedule],
        "prefit_enabled": bool(enable_prefit), "bootstrap_anchor_refresh_enabled": bool(enable_bootstrap_anchor_refresh),
        "prefit": dict(init_res["prefit"]), "bootstrap_anchor_refresh": dict(init_res["bootstrap_anchor_refresh"]),
        "final_scale_polish": dict(polish_info), "history": list(ref_res["history"]),
        "best_cost": _opt_float(best.get("cost")), "best_objective_cost": _opt_float(best_obj_cost),
        "best_total_cost": _opt_float(best.get("total_cost")), "best_rank_score": _opt_float(best.get("rank_score")),
        "best_rank_internal": _opt_float(best.get("rank_internal")),
        "best_radii_mm": [float(v) for v in np.asarray(best["radii_mm"], dtype=float).tolist()],
        "best_modeled_buildup_factor": [float(v) for v in np.asarray(best["buildup_factor"], dtype=float).tolist()],
    }
    return np.asarray(best["radii_mm"], dtype=float), np.asarray(best["anchors"], dtype=float), best["spool_params"], best["dataset"], fit_info
