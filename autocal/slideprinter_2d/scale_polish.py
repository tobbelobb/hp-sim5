from __future__ import annotations

from typing import Any, Callable, Dict, Optional, Tuple

import numpy as np
from scipy.optimize import minimize_scalar


def _opt_float(val: object) -> Optional[float]:
    return float(val) if isinstance(val, (int, float)) and np.isfinite(float(val)) else None


def _sum_finite(a: float, b: float) -> float:
    return float(a + b) if np.isfinite(a) and np.isfinite(b) else float("inf")


def run_uniform_scale_polish(
    *,
    search_r: bool,
    num_anchors: int,
    radii_mm: np.ndarray,
    buildup_factor: np.ndarray,
    anchors_eval: np.ndarray,
    prior_cost: Callable[[np.ndarray, np.ndarray], float],
    data_cost: Callable[[dict, np.ndarray], float],
    build_dataset_and_params: Callable[[np.ndarray, np.ndarray], Tuple[Any, dict]],
    radii_respect_bounds: Callable[[np.ndarray], bool],
    uniform_radius_scale: Callable[[np.ndarray, np.ndarray], Optional[float]],
    s_lo: float = 0.8,
    s_hi: float = 1.2,
    coarse_points: int = 21,
) -> Tuple[np.ndarray, np.ndarray, Any, dict, float, Dict[str, object]]:
    radii_arr = np.asarray(radii_mm, dtype=float).reshape(-1)
    buildup_arr = np.asarray(buildup_factor, dtype=float).reshape(-1)
    anchors_arr = np.asarray(anchors_eval, dtype=float)
    spool_start, transformed_start = build_dataset_and_params(radii_arr, buildup_arr)
    start_data = float(data_cost(transformed_start, anchors_arr))
    start_prior = float(prior_cost(radii_arr, buildup_arr))
    start_total = _sum_finite(start_data, start_prior)
    data_tol = max(1e-9, 1e-4 * max(1.0, abs(start_data))) if np.isfinite(start_data) else 1e-9

    info: Dict[str, object] = {
        "attempted": True, "success": False, "accepted": False,
        "accepted_data_cost": False, "accepted_total_objective": False,
        "start_scale": 1.0, "start_data_cost": _opt_float(start_data),
        "start_prior_cost": _opt_float(start_prior), "start_total_cost": _opt_float(start_total),
        "best_scale": 1.0, "best_data_cost": _opt_float(start_data),
        "best_prior_cost": _opt_float(start_prior), "best_total_cost": _opt_float(start_total),
        "coarse_points": max(3, int(coarse_points)), "refined": False, "message": "scale_polish_not_run",
    }
    skip_reason = (
        "find_radii=off" if not search_r else
        "invalid bounds" if (not np.isfinite(s_lo) or not np.isfinite(s_hi) or s_hi <= s_lo) else
        "invalid radii" if (not np.all(np.isfinite(radii_arr)) or np.any(radii_arr <= 0.0)) else
        "invalid anchors" if (anchors_arr.ndim != 2 or anchors_arr.shape[0] != num_anchors or not np.all(np.isfinite(anchors_arr))) else
        None
    )
    if skip_reason:
        info["message"] = f"scale polish skipped ({skip_reason})"
        return radii_arr, anchors_arr, spool_start, transformed_start, start_data, info

    inf_row = (float("inf"), float("inf"), float("inf"), radii_arr, anchors_arr, spool_start, transformed_start)
    eval_cache: Dict[float, Tuple[float, float, float, np.ndarray, np.ndarray, Any, dict]] = {}

    def _eval_scale(scale: float):
        key = float(np.round(float(scale), decimals=9))
        if key in eval_cache:
            return eval_cache[key]
        if not np.isfinite(scale) or scale <= 0.0:
            eval_cache[key] = inf_row
            return inf_row
        r_try = np.asarray(radii_arr * float(scale), dtype=float)
        if not radii_respect_bounds(r_try):
            eval_cache[key] = inf_row
            return inf_row
        a_try = np.asarray(anchors_arr * float(scale), dtype=float)
        sp_try, ds_try = build_dataset_and_params(r_try, buildup_arr)
        d_try, p_try = float(data_cost(ds_try, a_try)), float(prior_cost(r_try, buildup_arr))
        row = (_sum_finite(d_try, p_try), d_try, p_try, r_try, a_try, sp_try, ds_try)
        eval_cache[key] = row
        return row

    grid_count = max(3, int(coarse_points))
    grid = np.linspace(float(s_lo), float(s_hi), grid_count)
    best_idx = -1
    best_eval = (start_total, start_data, start_prior, radii_arr, anchors_arr, spool_start, transformed_start)
    for idx, s in enumerate(grid):
        row = _eval_scale(float(s))
        if np.isfinite(row[0]) and (not np.isfinite(best_eval[0]) or row[0] + 1e-12 < best_eval[0]):
            best_eval, best_idx = row, idx

    if best_idx >= 0:
        lo_ref, hi_ref = float(grid[max(0, best_idx - 1)]), float(grid[min(grid_count - 1, best_idx + 1)])
        if np.isfinite(lo_ref) and np.isfinite(hi_ref) and hi_ref - lo_ref > 1e-6:
            try:
                ref = minimize_scalar(lambda s: float(_eval_scale(float(s))[0]), bounds=(lo_ref, hi_ref), method="bounded", options={"xatol": 1e-4, "maxiter": 40})
                if bool(getattr(ref, "success", False)):
                    info["refined"] = True
                    eval_ref = _eval_scale(float(ref.x))
                    if np.isfinite(eval_ref[0]) and eval_ref[0] + 1e-12 < best_eval[0]:
                        best_eval = eval_ref
            except Exception:
                pass

    best_total, best_data, best_prior = float(best_eval[0]), float(best_eval[1]), float(best_eval[2])
    improve_tol = max(1e-9, 1e-4 * max(1.0, abs(start_total))) if np.isfinite(start_total) else 1e-9
    if np.isfinite(best_total):
        sc = uniform_radius_scale(best_eval[3], radii_arr)
        if sc is not None and np.isfinite(sc):
            info["best_scale"] = float(sc)
        info["best_total_cost"] = best_total
    if np.isfinite(best_data):
        info["best_data_cost"] = best_data
    if np.isfinite(best_prior):
        info["best_prior_cost"] = best_prior
    info["accepted_data_cost"] = bool(np.isfinite(best_data) and np.isfinite(start_data) and best_data + data_tol < start_data)

    if np.isfinite(best_total) and np.isfinite(start_total) and best_total + improve_tol < start_total:
        info.update(success=True, accepted=True, accepted_total_objective=True, message="scale polish improved total objective")
        return np.asarray(best_eval[3], dtype=float), np.asarray(best_eval[4], dtype=float), best_eval[5], best_eval[6], best_data, info

    info.update(
        success=bool(np.isfinite(best_total)), accepted=False, accepted_total_objective=False,
        message="scale polish rejected (total objective did not improve)" if info["accepted_data_cost"] else "scale polish did not improve total objective",
    )
    return radii_arr, anchors_arr, spool_start, transformed_start, start_data, info


def apply_final_scale_polish(
    *,
    best: Dict[str, object],
    prior_cost: Callable[[np.ndarray, np.ndarray], float],
    spool_rank_score: Callable[..., Tuple[float, Optional[float]]],
    rank_better: Callable[[float, float, float, float], bool],
    run_uniform_scale_polish_fn: Callable[..., Tuple[np.ndarray, np.ndarray, Any, dict, float, Dict[str, object]]],
) -> Tuple[Dict[str, object], Dict[str, object]]:
    if best["dataset"] is None or best["spool_params"] is None:
        return best, {"attempted": False, "success": False, "accepted": False, "message": "scale polish skipped (no fitted dataset)"}

    b_arr = np.asarray(best["buildup_factor"], dtype=float)
    prior_before = float(prior_cost(np.asarray(best["radii_mm"], dtype=float), b_arr))
    radii_p, anchors_p, sp_p, ds_p, cost_p, polish_info = run_uniform_scale_polish_fn(
        radii_mm=np.asarray(best["radii_mm"], dtype=float), buildup_factor=b_arr, anchors_eval=np.asarray(best["anchors"], dtype=float),
    )
    info = dict(polish_info)
    prior_after = float(prior_cost(np.asarray(radii_p, dtype=float), b_arr))
    if np.isfinite(prior_before):
        info["start_prior_cost"] = prior_before
        if (sd := _opt_float(info.get("start_data_cost"))) is not None:
            info["start_total_cost"] = float(sd + prior_before)
    if np.isfinite(prior_after):
        info["best_prior_cost"] = prior_after
        if (bd := _opt_float(info.get("best_data_cost"))) is not None:
            info["best_total_cost"] = float(bd + prior_after)

    if bool(polish_info.get("accepted", False)) and np.isfinite(cost_p):
        best_rank_ref = float(best.get("rank_score", float("inf")))
        total_p = _sum_finite(float(cost_p), prior_after)
        rank_p, rank_int_p = spool_rank_score(ds_p, anchors_p)
        rank_p_f = float(rank_p) if np.isfinite(rank_p) else float("inf")
        rank_accept = bool(rank_better(rank_p_f, total_p, best_rank_ref, float(best.get("total_cost", float("inf")))))
        info.update(
            accepted_total_objective=True, candidate_rank_score=_opt_float(rank_p_f),
            candidate_rank_internal=None if rank_int_p is None else float(rank_int_p),
            start_rank_score=_opt_float(best_rank_ref), rank_better=rank_accept,
        )
        if rank_accept:
            best = {
                "cost": float(cost_p), "total_cost": total_p, "rank_score": rank_p_f,
                "rank_internal": None if rank_int_p is None else float(rank_int_p),
                "radii_mm": np.asarray(radii_p, dtype=float), "buildup_factor": b_arr,
                "anchors": np.asarray(anchors_p, dtype=float), "spool_params": sp_p, "dataset": ds_p,
            }
        else:
            info["accepted"] = False
            info["message"] = "scale polish rejected by rank objective"
    return best, info
