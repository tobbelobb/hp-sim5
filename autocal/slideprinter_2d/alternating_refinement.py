from __future__ import annotations

from typing import Any, Callable, Dict, Optional, Sequence, Tuple

import numpy as np


def _opt_float(val: object) -> Optional[float]:
    return float(val) if isinstance(val, (int, float)) and np.isfinite(float(val)) else None


def _sum_finite(a: float, b: float) -> float:
    return float(a + b) if np.isfinite(a) and np.isfinite(b) else float("inf")


def run_alternating_refinement(
    *,
    radii_current: np.ndarray,
    buildup_current: np.ndarray,
    anchors_current: np.ndarray,
    x_current: np.ndarray,
    base: np.ndarray,
    modeled_b: np.ndarray,
    num_anchors: int,
    mode_r: str,
    mode_b: str,
    lo: np.ndarray,
    hi: np.ndarray,
    kinds: Sequence[str],
    outer_iters: int,
    inner_iters: int,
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
    pack_spool_opt_vector: Callable[..., np.ndarray],
    unpack_spool_opt_vector: Callable[..., Tuple[np.ndarray, np.ndarray]],
    build_dataset_and_params: Callable[[np.ndarray, np.ndarray], Tuple[Any, dict]],
    core_objective: Callable[[dict, np.ndarray], float],
    data_cost: Callable[[dict, np.ndarray], float],
    prior_cost: Callable[[np.ndarray, np.ndarray], float],
    spool_rank_score: Callable[..., Tuple[float, Optional[float]]],
    rank_better: Callable[[float, float, float, float], bool],
    spool_seed_candidates: Callable[[np.ndarray, np.ndarray, np.ndarray], Sequence[np.ndarray]],
    coordinate_descent_spool: Callable[..., Tuple[np.ndarray, Dict[str, object]]],
    extract_noise_metrics: Callable[[object], Optional[dict]],
    spool_anchor_step_gate: Callable[[float, float], Tuple[bool, float, float]],
    solve_anchor_proposal: Callable[..., Dict[str, object]],
) -> Dict[str, object]:
    _ = (solve_optimizer, pointwise_residual_mode, pointwise_filtering, pointwise_global_mad, sweep_wise_filtering, sweep_metric, use_noise_mean, sigma_source)

    def _unpack(vec: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        return unpack_spool_opt_vector(
            vec, num_anchors=num_anchors, find_radii_mode=mode_r, find_buildup_mode=mode_b,
            fixed_radii_mm=base, fixed_buildup_factor=modeled_b,
        )

    def _pack(r: np.ndarray, b: np.ndarray) -> np.ndarray:
        v = pack_spool_opt_vector(radii_mm=r, buildup_factor=b, find_radii_mode=mode_r, find_buildup_mode=mode_b)
        return np.clip(v, lo, hi) if v.size > 0 and lo.size > 0 else v

    history: list[dict[str, object]] = []
    best: Dict[str, object] = {
        "cost": float("inf"), "total_cost": float("inf"), "rank_score": float("inf"), "rank_internal": None,
        "radii_mm": np.asarray(radii_current, dtype=float), "buildup_factor": np.asarray(buildup_current, dtype=float),
        "anchors": np.asarray(anchors_current, dtype=float), "spool_params": None, "dataset": None,
    }

    for outer_idx in range(outer_iters):
        sp_cur, ds_cur = build_dataset_and_params(radii_current, buildup_current)
        cur_obj = float(core_objective(ds_cur, anchors_current))
        cur_cost = float(data_cost(ds_cur, anchors_current))
        cur_prior = float(prior_cost(radii_current, buildup_current))
        cur_obj_total = _sum_finite(cur_obj, cur_prior)
        cur_total = _sum_finite(cur_cost, cur_prior)
        cur_rank, cur_rank_int = spool_rank_score(ds_cur, anchors_current)

        eval_count = 0
        obj_cache: Dict[Tuple[float, ...], float] = {}
        parts_cache: Dict[Tuple[float, ...], Tuple[float, float]] = {}
        ds_cache: Dict[Tuple[float, ...], dict] = {}

        def _clip_key(vec: np.ndarray) -> Tuple[np.ndarray, Tuple[float, ...]]:
            arr = np.asarray(vec, dtype=float).reshape(-1)
            cv = np.clip(arr, lo, hi) if lo.size > 0 else arr
            return cv, tuple(float(v) for v in np.round(cv, decimals=9).tolist())

        def _objective(vec: np.ndarray) -> float:
            nonlocal eval_count
            try:
                cv, key = _clip_key(vec)
                if key in obj_cache and np.isfinite(obj_cache[key]):
                    return obj_cache[key]
                eval_count += 1
                r_try, b_try = _unpack(cv)
                _, ds_try = build_dataset_and_params(r_try, b_try)
                o_cost = core_objective(ds_try, anchors_current)
                if not np.isfinite(o_cost):
                    parts_cache[key] = (float("nan"), float("nan"))
                    return 1e12
                prior = prior_cost(r_try, b_try)
                score = float(o_cost + prior)
                if not np.isfinite(score):
                    obj_cache[key] = 1e12
                    parts_cache[key] = (float("nan"), float("nan"))
                    return 1e12
                obj_cache[key] = score
                parts_cache[key] = (float(o_cost), float(prior))
                ds_cache[key] = ds_try
                return score
            except Exception:
                return 1e12

        def _parts(vec: np.ndarray) -> Tuple[float, float, float]:
            cv, key = _clip_key(vec)
            tot = _objective(cv)
            p = parts_cache.get(key)
            return (p[0], p[1], tot) if p is not None else (float("nan"), float("nan"), tot)

        def _seed_rank(vec: np.ndarray) -> float:
            try:
                arr, key = _clip_key(vec)
                ds = ds_cache.get(key)
                if ds is None:
                    r_t, b_t = _unpack(arr)
                    _, ds = build_dataset_and_params(r_t, b_t)
                return float(spool_rank_score(ds, anchors_current)[0])
            except Exception:
                return float("inf")

        x_seed = _pack(radii_current, buildup_current)
        if x_seed.size > 0:
            seed_choice, seed_cost, seed_rank = "current", _objective(x_seed), _seed_rank(x_seed)
            for idx, cand in enumerate(spool_seed_candidates(x_seed, lo, hi)[1:], start=1):
                c_try, r_try = _objective(cand), _seed_rank(cand)
                if rank_better(r_try, c_try, seed_rank, seed_cost):
                    x_seed = np.asarray(cand, dtype=float).reshape(-1)
                    seed_cost, seed_rank, seed_choice = c_try, r_try, f"seed_{idx}"
            x_opt, opt_info = coordinate_descent_spool(x_seed, lo=lo, hi=hi, kinds=kinds, max_iters=int(inner_iters), objective=_objective)
            opt_info.update(seed_choice=seed_choice, seed_cost=_opt_float(seed_cost), seed_rank_score=_opt_float(seed_rank))
            if lo.size > 0:
                x_opt = np.clip(np.asarray(x_opt, dtype=float).reshape(-1), lo, hi)
        else:
            x_opt = x_seed
            fc = _objective(x_opt)
            opt_info = {
                "success": True, "message": "no spool parameters selected for fitting", "nfev": eval_count,
                "nit": 0, "start_cost": fc, "fitted_cost": fc, "step_final": [],
                "seed_choice": "none", "seed_cost": _opt_float(fc), "seed_rank_score": None,
            }

        start_obj_c, start_prior_c, start_tot_c = _parts(x_seed)
        fit_obj_c, fit_prior_c, fit_tot_c = _parts(x_opt)
        opt_info["start_cost"], opt_info["fitted_cost"] = start_tot_c, fit_tot_c
        run_anchor_step, trig_impr, trig_thresh = spool_anchor_step_gate(cur_obj_total, fit_tot_c)

        radii_opt, buildup_opt = _unpack(x_opt)
        sp_opt, ds_opt = build_dataset_and_params(radii_opt, buildup_opt)
        spool_obj_fixed = float(core_objective(ds_opt, anchors_current))
        spool_cost_fixed = float(data_cost(ds_opt, anchors_current))
        spool_prior = float(prior_cost(radii_opt, buildup_opt))

        anchor_seed = np.asarray(anchors_current, dtype=float)
        anchors_cand, anchor_cost, anchor_ok, cal_noise, anchor_solver = anchor_seed, float("nan"), False, None, None
        if run_anchor_step:
            try:
                cal = solve_anchor_proposal(
                    ds_opt, anchor_seed,
                    num_restarts=max(1, min(2, int(solve_restarts))),
                    max_iterations=max(40, min(160, int(solve_iterations))),
                    robust_debug_enabled=False,
                )
                if isinstance(cal, dict):
                    anchor_solver = cal.get("solver")
                cand_a = np.asarray(cal.get("anchors"), dtype=float)
                if cand_a.ndim == 2 and cand_a.shape == anchors_current.shape and np.all(np.isfinite(cand_a)):
                    anchors_cand, anchor_ok = cand_a, True
                    anchor_cost = float(data_cost(ds_opt, anchors_cand))
                    cal_noise = extract_noise_metrics(cal)
            except Exception:
                anchor_ok = False

        acc_anchors, acc_cost = anchor_seed, spool_cost_fixed
        acc_total = _sum_finite(acc_cost, spool_prior)
        acc_rank, acc_rank_int = spool_rank_score(ds_opt, acc_anchors)
        acc_alpha = 0.0
        if anchor_ok:
            for alpha in (1.0, 0.5, 0.25):
                a_try = anchors_cand if alpha >= 1.0 - 1e-12 else anchor_seed + (anchors_cand - anchor_seed) * alpha
                c_try = float(data_cost(ds_opt, a_try))
                tot_try = _sum_finite(c_try, spool_prior)
                if not np.isfinite(tot_try):
                    continue
                r_try, ri_try = spool_rank_score(ds_opt, a_try, noise_metrics_hint=cal_noise if alpha >= 1.0 - 1e-12 else None)
                if rank_better(r_try, tot_try, acc_rank, acc_total):
                    acc_cost, acc_total, acc_rank = c_try, tot_try, float(r_try)
                    acc_rank_int = None if ri_try is None else float(ri_try)
                    acc_anchors, acc_alpha = np.asarray(a_try, dtype=float), alpha

        cand_rank, cand_rank_int = spool_rank_score(ds_opt, acc_anchors, noise_metrics_hint=cal_noise if acc_alpha >= 1.0 - 1e-12 else None)
        if not rank_better(cand_rank, acc_total, cur_rank, cur_total):
            r_next, b_next, a_next, sp_next, ds_next = radii_current, buildup_current, anchors_current, sp_cur, ds_cur
            m_cost, m_prior, m_rank, m_rank_int = cur_cost, cur_prior, float(cur_rank), cur_rank_int
            accepted_update, acc_alpha = "rollback", 0.0
        else:
            r_next, b_next, a_next, sp_next, ds_next = radii_opt, buildup_opt, acc_anchors, sp_opt, ds_opt
            m_cost, m_prior, m_rank, m_rank_int = acc_cost, spool_prior, float(cand_rank), cand_rank_int
            accepted_update = "anchor_full" if acc_alpha >= 1.0 - 1e-12 else ("anchor_damped" if acc_alpha > 0.0 else "spool_only")

        m_total = _sum_finite(m_cost, m_prior)
        if rank_better(m_rank, m_total, float(best["rank_score"]), float(best["total_cost"])):
            best = {
                "cost": m_cost, "total_cost": m_total, "rank_score": m_rank,
                "rank_internal": None if m_rank_int is None else float(m_rank_int),
                "radii_mm": np.asarray(r_next, dtype=float), "buildup_factor": np.asarray(b_next, dtype=float),
                "anchors": np.asarray(a_next, dtype=float), "spool_params": sp_next, "dataset": ds_next,
            }

        s_cost, f_cost = float(opt_info.get("start_cost", float("nan"))), float(opt_info.get("fitted_cost", float("nan")))
        hist_tot = float(m_cost + m_prior) if np.isfinite(m_cost) and np.isfinite(m_prior) else float("nan")
        history.append({
            "outer_iter": outer_idx + 1, "success": bool(opt_info.get("success", False)),
            "message": str(opt_info.get("message", "")), "nfev": int(opt_info.get("nfev", eval_count)),
            "nit": int(opt_info.get("nit", 0)), "start_cost": s_cost, "fitted_cost": f_cost,
            "start_data_cost": _opt_float(start_obj_c), "start_prior_cost": _opt_float(start_prior_c), "start_total_cost": _opt_float(s_cost),
            "fitted_data_cost": _opt_float(fit_obj_c), "fitted_prior_cost": _opt_float(fit_prior_c), "fitted_total_cost": _opt_float(f_cost),
            "start_objective_cost": _opt_float(start_obj_c), "fitted_objective_cost": _opt_float(fit_obj_c),
            "current_objective_cost": _opt_float(cur_obj), "current_objective_total_cost": _opt_float(cur_obj_total),
            "current_data_cost": _opt_float(cur_cost), "current_prior_cost": _opt_float(cur_prior),
            "current_cost": _opt_float(cur_cost), "current_total_cost": _opt_float(cur_total),
            "current_rank_score": _opt_float(cur_rank), "current_rank_internal": _opt_float(cur_rank_int),
            "spool_data_cost_fixed_anchors": _opt_float(spool_cost_fixed), "spool_objective_cost_fixed_anchors": _opt_float(spool_obj_fixed),
            "spool_prior_cost": _opt_float(spool_prior), "spool_cost_fixed_anchors": _opt_float(spool_cost_fixed),
            "spool_objective_total_cost_fixed_anchors": _opt_float(_sum_finite(spool_obj_fixed, spool_prior)),
            "spool_total_cost_fixed_anchors": _opt_float(_sum_finite(spool_cost_fixed, spool_prior)),
            "spool_data_cost_scale_seed": _opt_float(spool_cost_fixed),
            "anchor_step_triggered": bool(run_anchor_step),
            "anchor_step_trigger_reason": "spool_objective_improved" if run_anchor_step else "spool_objective_not_improved",
            "anchor_step_trigger_improvement": _opt_float(trig_impr), "anchor_step_trigger_threshold": _opt_float(trig_thresh),
            "anchor_step_solver": None if anchor_solver is None else str(anchor_solver),
            "anchor_step_success": bool(anchor_ok), "anchor_cost": _opt_float(anchor_cost),
            "cal_step_success": bool(anchor_ok), "cal_cost": _opt_float(m_cost), "cal_data_cost": _opt_float(m_cost),
            "cal_prior_cost": _opt_float(m_prior), "cal_total_cost": _opt_float(hist_tot),
            "cal_rank_score": _opt_float(m_rank), "cal_rank_internal": _opt_float(m_rank_int),
            "accepted_rank_score": _opt_float(acc_rank), "accepted_rank_internal": _opt_float(acc_rank_int),
            "accepted_update": accepted_update, "anchor_blend_alpha": float(acc_alpha),
            "step_final": opt_info.get("step_final"), "seed_choice": str(opt_info.get("seed_choice", "")),
            "seed_cost": opt_info.get("seed_cost"), "seed_rank_score": opt_info.get("seed_rank_score"),
            "radii_mm": [float(v) for v in np.asarray(r_next, dtype=float).tolist()],
            "buildup_factor": [float(v) for v in np.asarray(b_next, dtype=float).tolist()],
        })

        radii_current, buildup_current, anchors_current = np.asarray(r_next, dtype=float), np.asarray(b_next, dtype=float), np.asarray(a_next, dtype=float)
        x_current = _pack(radii_current, buildup_current)

    return {
        "best": best, "history": history, "radii_current": radii_current,
        "buildup_current": buildup_current, "anchors_current": anchors_current, "x_current": x_current,
    }
