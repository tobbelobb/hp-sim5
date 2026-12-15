"""Recovery of constrained fits from the current dataset, without collection."""
from __future__ import annotations

import copy
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from autocal._autocal_common import _write_json
from autocal.observations import load_observations
from autocal.theoretical_ellipse import get_anchor_bounds


def sparse_recovery_dataset(dataset: Dict[str, object], fraction: float = 0.5) -> Dict[str, object]:
    """Return a small, endpoint-preserving training subset for recovery seeding."""
    result = copy.deepcopy(dataset)
    for sweep in result.get("sweeps", []):
        if not isinstance(sweep, dict) or not isinstance(sweep.get("data_points"), list):
            continue
        points = sweep["data_points"]
        groups: Dict[object, List[int]] = {}
        for i, pt in enumerate(points):
            if isinstance(pt, dict):
                groups.setdefault(pt.get("source_drive_anchor", sweep.get("drive_anchor")), []).append(i)
        keep = set()
        for indices in groups.values():
            if not indices:
                continue
            target = min(len(indices), max(5, int(np.ceil(float(fraction) * len(indices)))))
            pos = {i: float(points[i].get("drive_setpoint_mm", points[i].get("l_drive", i))) for i in indices}
            selected = {min(indices, key=pos.get), max(indices, key=pos.get)}
            while len(selected) < target:
                selected.add(max((i for i in indices if i not in selected), key=lambda i: (min(abs(pos[i] - pos[j]) for j in selected), -i)))
            keep.update(selected)
        sweep["data_points"] = [pt for i, pt in enumerate(points) if i in keep]
    return result


def recovery_geometry_valid(plan: Dict[str, object]) -> bool:
    """Reject non-finite, out-of-bounds, or degenerate anchor layouts."""
    try:
        anchors = np.asarray(plan.get("anchors"), dtype=float)
        if anchors.ndim != 2 or not anchors.size or not np.all(np.isfinite(anchors)):
            return False
        lo, hi = get_anchor_bounds(str(plan.get("machine_type", "")))
        lo, hi = np.asarray(lo, dtype=float).reshape(anchors.shape), np.asarray(hi, dtype=float).reshape(anchors.shape)
        margin = np.maximum(1e-5, 1e-5 * np.maximum(np.abs(lo), np.abs(hi)))
        if np.any(anchors <= lo + margin) or np.any(anchors >= hi - margin):
            return False
        if np.linalg.matrix_rank(anchors - np.mean(anchors, axis=0, keepdims=True)) < min(anchors.shape[1], anchors.shape[0] - 1):
            return False
        dists = np.linalg.norm(anchors[:, None, :] - anchors[None, :, :], axis=-1)
        return bool(np.all(dists[np.triu_indices(anchors.shape[0], k=1)] > 1e-3))
    except (TypeError, ValueError, np.linalg.LinAlgError):
        return False


def warm_start_seeds_from_plan(plan: Dict[str, object]) -> Dict[str, np.ndarray]:
    def _coerce_vec(val: object, size: Optional[int], positive: bool = False) -> Optional[np.ndarray]:
        try:
            arr = np.asarray(val, dtype=float).reshape(-1)
        except (TypeError, ValueError):
            return None
        if not arr.size or not np.all(np.isfinite(arr)):
            return None
        if arr.size == 1 and size is not None and size > 1:
            arr = np.full(size, float(arr[0]), dtype=float)
        if (size is not None and arr.size != size) or (positive and np.any(arr <= 0.0)):
            return None
        return arr

    seeds: Dict[str, np.ndarray] = {}
    try:
        anchors = np.asarray(plan.get("anchors"), dtype=float)
        if anchors.ndim == 2 and anchors.size and np.all(np.isfinite(anchors)):
            seeds["initial_guess"] = anchors
    except (TypeError, ValueError):
        pass
    n = int(seeds["initial_guess"].shape[0]) if "initial_guess" in seeds else None
    lm = plan.get("length_model")
    if not isinstance(lm, dict):
        return seeds
    if (r := _coerce_vec(lm.get("effective_radii_mm", lm.get("modeled_radii_mm")), n, positive=True)) is not None:
        seeds["initial_radii_mm"] = r
    b = _coerce_vec(lm.get("modeled_buildup_factor"), n)
    if b is None and lm.get("buildup_factor_k") is not None:
        b = _coerce_vec(lm.get("buildup_factor_k"), n)
    if b is not None:
        seeds["initial_buildup_factor"] = b
    return seeds


def build_recovery_attempts(settings: Dict[str, object]) -> List[Tuple[str, Dict[str, object]]]:
    attempts: List[Tuple[str, Dict[str, object]]] = []
    cur = dict(settings)
    if cur.get("sweep_wise_filtering"):
        cur = {**cur, "sweep_wise_filtering": False}
        attempts.append(("restore_sweeps", cur))
    if cur.get("pointwise_filtering"):
        cur = {**cur, "pointwise_filtering": False, "pointwise_global_mad": False}
        attempts.append(("restore_points", cur))
    return [
        (lbl, {**cfg, "filter_schedule": ["warmup"]} if not (cfg.get("pointwise_filtering") or cfg.get("sweep_wise_filtering")) else dict(cfg))
        for lbl, cfg in attempts
    ]


def attempt_underconstrained_recovery(
    selected: Dict[str, object],
    *,
    collector_output: Path,
    work_path: Path,
    sparse_recovery: bool,
    execute_plan_run: Callable[..., Dict[str, object]],
    log_console: Callable[[str], None],
    log_line: Callable[[str], None],
) -> Tuple[Optional[Dict[str, object]], Optional[Dict[str, object]]]:
    attempts = build_recovery_attempts(dict(selected.get("settings") or {}))
    if not attempts:
        return None, None
    run_id, run_flags, overrides = str(selected.get("id", "run")), str(selected.get("flags", "")), dict(selected.get("overrides") or {})
    log_console("; selected run underconstrained; trying to restore sweeps/points from current data.")

    warm_start = warm_start_seeds_from_plan(selected["plan"])
    started = time.perf_counter()
    valid_results: List[Dict[str, object]] = []
    labels = [lbl for lbl, _ in attempts] + (["sparse_seed", "sparse_refine"] if sparse_recovery else [])
    info: Dict[str, object] = {"attempts_total": len(labels), "attempt_labels": labels, "sparse_enabled": bool(sparse_recovery), "success": False}

    def _is_valid(res: Dict[str, object]) -> bool:
        return bool(res["metrics"].get("valid")) and not bool(res["metrics"].get("underconstrained_penalty", False)) and recovery_geometry_valid(res["plan"])

    def _run(label: str, settings_try: Dict[str, object], seeds: Dict[str, np.ndarray], dataset_override: Optional[Path] = None) -> Dict[str, object]:
        kw = dict(
            run_id=run_id, run_flags=run_flags, overrides=overrides, settings=settings_try,
            collector_output=collector_output, log_prefix=f"; full-auto recovery {run_id} [{label}]", path_tag=f"{run_id}.{label}",
            initial_guess=seeds.get("initial_guess"), initial_radii_mm=seeds.get("initial_radii_mm"), initial_buildup_factor=seeds.get("initial_buildup_factor"),
        )
        if dataset_override is not None:
            kw["dataset_path_override"] = dataset_override
        return execute_plan_run(**kw)

    for idx, (label, settings_try) in enumerate(attempts, start=1):
        log_line(f"; underconstrained_recovery: run={run_id} attempt={idx}/{len(attempts)} mode={label}")
        result = _run(label, settings_try, warm_start)
        info.update(attempt=label, attempt_index=idx)
        result["recovery"] = dict(info)
        if _is_valid(result):
            valid_results.append(result)
            if not sparse_recovery:
                info["success"] = True
                result["recovery"] = dict(info)
                log_console("; underconstrained recovery succeeded; continuing with the repaired constrained estimate.")
                return result, dict(info)
        if recovery_geometry_valid(result["plan"]):
            warm_start = warm_start_seeds_from_plan(result["plan"])

    if sparse_recovery:
        sparse_settings = dict(attempts[-1][1])
        sparse_path = work_path.with_name(f".{work_path.stem}.{run_id}.sparse_recovery.json")
        sparse_ds = sparse_recovery_dataset(load_observations(work_path))
        _write_json(sparse_path, sparse_ds)
        try:
            log_line(f"; underconstrained_recovery: run={run_id} sparse seed points={sum(len(s.get('data_points', [])) for s in sparse_ds.get('sweeps', []))}")
            sparse_res = _run("sparse_seed", sparse_settings, warm_start, sparse_path)
            info["sparse_seed_valid"] = recovery_geometry_valid(sparse_res["plan"])
            if info["sparse_seed_valid"]:
                refined = _run("sparse_refine", sparse_settings, warm_start_seeds_from_plan(sparse_res["plan"]))
                info["sparse_refine_valid"] = _is_valid(refined)
                if info["sparse_refine_valid"]:
                    valid_results.append(refined)
        finally:
            sparse_path.unlink(missing_ok=True)

    info["elapsed_seconds"] = float(time.perf_counter() - started)
    if valid_results:
        best = min(valid_results, key=lambda item: float(item["metrics"].get("primary_cost", float("inf"))))
        info.update(success=True, valid_candidates=len(valid_results))
        best["recovery"] = dict(info)
        log_console("; underconstrained recovery succeeded; continuing with the best valid repaired estimate.")
        return best, dict(info)
    log_console("; underconstrained recovery exhausted current data without re-establishing constraints.")
    return None, dict(info)
