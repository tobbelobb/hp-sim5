from __future__ import annotations

from typing import Any, Callable, Dict, Optional, Sequence, Tuple

import numpy as np


def _opt_float(val: float) -> Optional[float]:
    return float(val) if np.isfinite(val) else None


def _is_monotonic_boundary(seed_scores: Sequence[Tuple[float, float]], lo: np.ndarray, hi: np.ndarray, kinds: Sequence[str]) -> bool:
    if len(kinds) != 1 or str(kinds[0]) != "r" or lo.size != 1 or hi.size != 1:
        return False
    by_r: Dict[float, Tuple[float, float]] = {}
    for radius, score in seed_scores:
        if not (np.isfinite(radius) and np.isfinite(score)):
            continue
        k = float(np.round(float(radius), decimals=9))
        if k not in by_r or float(score) < by_r[k][1]:
            by_r[k] = (float(radius), float(score))
    if len(by_r) < 3:
        return False
    rows = [by_r[k] for k in sorted(by_r)]
    radii = np.asarray([r[0] for r in rows], dtype=float)
    costs = np.asarray([r[1] for r in rows], dtype=float)
    diffs = np.diff(costs)
    tol = max(1e-9, 1e-8 * max(1.0, float(np.max(np.abs(costs)))))
    if not (np.all(diffs >= -tol) or np.all(diffs <= tol)):
        return False
    best_r = float(radii[int(np.argmin(costs))])
    lo_r, hi_r = float(lo[0]), float(hi[0])
    btol = 1e-9 * max(1.0, abs(lo_r), abs(hi_r), abs(hi_r - lo_r))
    return abs(best_r - lo_r) <= btol or abs(best_r - hi_r) <= btol


def run_initialize_pass(
    *,
    base: np.ndarray,
    modeled_b: np.ndarray,
    initial_radii_mm: Optional[np.ndarray],
    initial_buildup_factor: Optional[np.ndarray],
    anchors_current: np.ndarray,
    num_anchors: int,
    mode_r: str,
    mode_b: str,
    lo: np.ndarray,
    hi: np.ndarray,
    kinds: Sequence[str],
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
    enable_prefit: bool,
    enable_bootstrap_anchor_refresh: bool,
    pack_spool_opt_vector: Callable[..., np.ndarray],
    unpack_spool_opt_vector: Callable[..., Tuple[np.ndarray, np.ndarray]],
    build_dataset_and_params: Callable[[np.ndarray, np.ndarray], Tuple[Any, dict]],
    prior_cost: Callable[[np.ndarray, np.ndarray], float],
    data_cost: Callable[[dict, np.ndarray], float],
    ellipse_prefit_score: Callable[[dict], Tuple[float, int, int]],
    coordinate_descent_spool: Callable[..., Tuple[np.ndarray, Dict[str, object]]],
    spool_prefit_seed_candidates: Callable[..., Sequence[np.ndarray]],
    solve_anchor_proposal: Callable[..., Dict[str, object]],
) -> Dict[str, object]:
    _ = (solve_optimizer, pointwise_residual_mode, pointwise_filtering, pointwise_global_mad, sweep_wise_filtering, sweep_metric, use_noise_mean, sigma_source)

    def _unpack(vec: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        return unpack_spool_opt_vector(
            vec, num_anchors=num_anchors, find_radii_mode=mode_r, find_buildup_mode=mode_b,
            fixed_radii_mm=base, fixed_buildup_factor=modeled_b,
        )

    radii_current = np.asarray(base, dtype=float).copy()
    if initial_radii_mm is not None:
        r_try = np.asarray(initial_radii_mm, dtype=float).reshape(-1)
        if r_try.size == num_anchors and np.all(np.isfinite(r_try)) and np.all(r_try > 0.0):
            radii_current = r_try
    buildup_current = np.asarray(modeled_b, dtype=float).copy()
    if initial_buildup_factor is not None:
        b_try = np.asarray(initial_buildup_factor, dtype=float).reshape(-1)
        if b_try.size == num_anchors and np.all(np.isfinite(b_try)):
            buildup_current = b_try

    x_current = pack_spool_opt_vector(radii_mm=radii_current, buildup_factor=buildup_current, find_radii_mode=mode_r, find_buildup_mode=mode_b)
    if bool(enable_prefit) and x_current.size > 0:
        x_current = np.clip(x_current, lo, hi)
        radii_current, buildup_current = _unpack(x_current)

    prefit_info: Dict[str, object] = {
        "enabled": False, "success": False, "message": "prefit_not_run", "nfev": 0, "nit": 0,
        "start_cost": None, "fitted_cost": None, "seed_choice": "none", "seed_cost": None,
        "valid_sweeps": 0, "invalid_sweeps": 0, "guarded": False,
    }

    if x_current.size > 0:
        eval_count = 0
        cache: Dict[Tuple[float, ...], Tuple[float, float, float, int]] = {}

        def _clip_key(vec: np.ndarray) -> Tuple[np.ndarray, Tuple[float, ...]]:
            cv = np.clip(np.asarray(vec, dtype=float).reshape(-1), lo, hi)
            return cv, tuple(float(v) for v in np.round(cv, decimals=9).tolist())

        def _prefit_obj(vec: np.ndarray) -> float:
            nonlocal eval_count
            try:
                cv, key = _clip_key(vec)
                if key in cache and np.isfinite(cache[key][0]):
                    return cache[key][0]
                eval_count += 1
                r_try, b_try = _unpack(cv)
                _, ds_try = build_dataset_and_params(r_try, b_try)
                e_cost, valid_sw, _ = ellipse_prefit_score(ds_try)
                if valid_sw <= 0 or not np.isfinite(e_cost):
                    cache[key] = (1e12, float("nan"), float("nan"), int(valid_sw))
                    return 1e12
                prior = float(prior_cost(r_try, b_try))
                score = float(e_cost + prior)
                if not np.isfinite(score):
                    cache[key] = (1e12, float("nan"), float("nan"), int(valid_sw))
                    return 1e12
                cache[key] = (score, float(e_cost), prior, int(valid_sw))
                return score
            except Exception:
                return 1e12

        def _parts(vec: np.ndarray) -> Tuple[float, float, float]:
            cv, key = _clip_key(vec)
            tot = _prefit_obj(cv)
            entry = cache.get(key)
            return (entry[1], entry[2], tot) if entry is not None else (float("nan"), float("nan"), tot)

        x_start = np.clip(np.asarray(x_current, dtype=float).reshape(-1), lo, hi)
        x_seed = x_start.copy()
        start_data, start_prior, start_total = _parts(x_start)
        seed_scores = [(float(x_seed[0]), float(start_total))]

        if np.isfinite(start_total) and start_total < 1e11:
            prefit_info["enabled"] = True
            seed_choice, seed_cost = "current", float(start_total)
            for idx, cand in enumerate(spool_prefit_seed_candidates(x_seed, lo, hi, kinds=kinds)[1:], start=1):
                s_try = _prefit_obj(cand)
                arr = np.asarray(cand, dtype=float).reshape(-1)
                if arr.size > 0:
                    seed_scores.append((float(arr[0]), float(s_try)))
                if np.isfinite(s_try) and (not np.isfinite(seed_cost) or s_try + 1e-12 < seed_cost):
                    x_seed, seed_cost, seed_choice = arr, float(s_try), f"seed_{idx}"

            guarded = _is_monotonic_boundary(seed_scores, lo, hi, kinds)
            if guarded:
                opt, use_prefit, x_current = {"success": False, "message": "ellipse prefit uninformative (monotonic boundary seed landscape); skipped", "nfev": eval_count, "nit": 0}, False, x_start
            else:
                x_opt, opt = coordinate_descent_spool(x_seed, lo=lo, hi=hi, kinds=kinds, max_iters=max(2, min(12, int(inner_iters))), objective=_prefit_obj)
                x_opt = np.clip(np.asarray(x_opt, dtype=float).reshape(-1), lo, hi)
                fit_cost = _prefit_obj(x_opt)
                use_prefit = np.isfinite(fit_cost) and fit_cost + 1e-12 < start_total
                x_current = x_opt if use_prefit else x_seed

            fit_data, fit_prior, fit_total = _parts(x_current)
            radii_current, buildup_current = _unpack(x_current)
            _, ds_pf = build_dataset_and_params(radii_current, buildup_current)
            pf_score, v_sw, inv_sw = ellipse_prefit_score(ds_pf)
            prefit_info.update({
                "success": bool(use_prefit),
                "message": "ellipse prefit improved spool seed" if use_prefit else str(opt.get("message", "ellipse prefit did not improve")),
                "nfev": int(opt.get("nfev", eval_count)), "nit": int(opt.get("nit", 0)),
                "start_cost": float(start_total), "fitted_cost": float(fit_total) if np.isfinite(fit_total) else float(start_total),
                "start_data_cost": _opt_float(start_data), "start_prior_cost": _opt_float(start_prior), "start_total_cost": _opt_float(start_total),
                "fitted_data_cost": _opt_float(fit_data), "fitted_prior_cost": _opt_float(fit_prior), "fitted_total_cost": _opt_float(fit_total),
                "seed_choice": seed_choice, "seed_cost": _opt_float(seed_cost),
                "valid_sweeps": int(v_sw), "invalid_sweeps": int(inv_sw),
                "guarded": bool(guarded), "ellipse_cost": _opt_float(pf_score),
            })
        else:
            prefit_info.update({
                "enabled": False, "message": "ellipse prefit skipped (no valid sweep residual objective)",
                "start_cost": _opt_float(start_total), "start_data_cost": _opt_float(start_data),
                "start_prior_cost": _opt_float(start_prior), "start_total_cost": _opt_float(start_total),
            })

    bootstrap: Dict[str, object] = {
        "attempted": False, "success": False, "accepted": False, "start_cost": None,
        "candidate_cost": None, "accepted_cost": None, "accepted_alpha": 0.0, "solver": None,
    }
    if bool(enable_bootstrap_anchor_refresh):
        try:
            _, ds_boot = build_dataset_and_params(radii_current, buildup_current)
            start_c = float(data_cost(ds_boot, anchors_current))
            bootstrap["attempted"] = True
            if np.isfinite(start_c):
                bootstrap["start_cost"] = start_c
                cal = solve_anchor_proposal(
                    ds_boot, np.asarray(anchors_current, dtype=float),
                    num_restarts=max(1, min(2, int(solve_restarts))),
                    max_iterations=max(40, min(160, int(solve_iterations))),
                    robust_debug_enabled=False,
                )
                if isinstance(cal, dict):
                    bootstrap["solver"] = cal.get("solver")
                cand = np.asarray(cal.get("anchors"), dtype=float)
                if cand.ndim == 2 and cand.shape == anchors_current.shape and np.all(np.isfinite(cand)):
                    bootstrap["success"] = True
                    acc_a, acc_c, acc_alpha, cand_c = anchors_current, start_c, 0.0, float("nan")
                    tol = max(1e-9, 1e-4 * max(1.0, abs(start_c)))
                    for alpha in (1.0, 0.5, 0.25):
                        a_try = cand if alpha >= 1.0 - 1e-12 else anchors_current + (cand - anchors_current) * alpha
                        c_try = float(data_cost(ds_boot, a_try))
                        if not np.isfinite(c_try):
                            continue
                        if alpha >= 1.0 - 1e-12:
                            cand_c = c_try
                        if c_try + tol < acc_c:
                            acc_a, acc_c, acc_alpha = np.asarray(a_try, dtype=float), c_try, alpha
                    if np.isfinite(cand_c):
                        bootstrap["candidate_cost"] = cand_c
                    if acc_alpha > 0.0:
                        anchors_current = acc_a
                        bootstrap.update(accepted=True, accepted_cost=acc_c, accepted_alpha=acc_alpha)
        except Exception:
            pass

    return {
        "x_current": np.asarray(x_current, dtype=float),
        "radii_current": np.asarray(radii_current, dtype=float),
        "buildup_current": np.asarray(buildup_current, dtype=float),
        "anchors_current": np.asarray(anchors_current, dtype=float),
        "prefit": dict(prefit_info),
        "bootstrap_anchor_refresh": dict(bootstrap),
    }
