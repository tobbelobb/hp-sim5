"""Select loading and unloading steps, extract transients and group verified antiphase pairs."""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from autocal.compliance_sysid import fit_step_transient, is_antiphase_delta
from autocal.flex import FlexModel
from autocal.probes.material import ProbeCoordinates, ProbeMaterial
from autocal.probes.mechanics import _position_at_lengths, _step_terms

_MIN_FORCE_STEP_N = 0.05


def _default_level_pairs(forces: np.ndarray) -> List[Tuple[int, int]]:
    """Step pairs from level 0 to every higher force level (skipping return-to-base repeats)."""
    pairs: List[Tuple[int, int]] = []
    f0 = float(forces[0])
    for j in range(1, len(forces)):
        if abs(float(forces[j]) - f0) >= _MIN_FORCE_STEP_N:
            pairs.append((0, j))
    return pairs


def _branch_level_pairs(forces: np.ndarray, branch: str) -> List[Tuple[int, int]]:
    if branch == "unloading":
        return [(i, i + 1) for i in range(len(forces) - 1) if forces[i] - forces[i + 1] >= _MIN_FORCE_STEP_N]
    pairs = []
    for i, j in _default_level_pairs(forces):
        if forces[j] - forces[j - 1] < _MIN_FORCE_STEP_N:
            break
        pairs.append((i, j))
    return pairs


def _resolved_shortening(levels, lengths, sensor, mm_per_degree):
    """Compare successive sensor motions with the quadrature endpoint spread."""
    spread = []
    for level in levels:
        sigma = level.get("sigma_deg")
        if sigma is None:
            spread.append(0.)  # Older probes recorded only the settled mean.
        else:
            values = np.asarray(sigma, dtype=float)
            value = values[sensor] if values.shape == (lengths.shape[1],) else np.nan
            spread.append(value if value >= 0 else np.nan)
    noise = np.asarray(spread) * abs(mm_per_degree[sensor])
    return -np.diff(lengths[:, sensor]) > np.hypot(noise[:-1], noise[1:])


def _extract_adjacent_transients(
    levels: Sequence[dict],
    forces: np.ndarray,
    lengths: np.ndarray,
    mm_per_deg: np.ndarray,
    sensor: int,
    held: Sequence[int],
    anchors_arr: np.ndarray,
    offsets: np.ndarray,
    stiffness: float,
    strands: np.ndarray,
    advantage: np.ndarray,
    extra: np.ndarray,
    *,
    coordinates: ProbeCoordinates,
    swivel: Optional[dict] = None,
    structural_compliance: Optional[np.ndarray] = None,
) -> Dict[int, Dict[str, object]]:
    """Run SLS transient identification on each adjacent level transition with a trace.

    Every trace sample takes its rest material from `coordinates.transients` (the same replay as the
    transition's endpoints), so reversals and crossings into storage of another winding density
    during settling are replayed rather than scaled by one effective density.
    """
    results: Dict[int, Dict[str, object]] = {}
    for m in range(1, len(levels)):
        if m not in coordinates.transients:
            continue
        trace = levels[m].get("trace")
        t_ms = trace.get("t_ms") if isinstance(trace, dict) else None
        angles_deg = trace.get("angles_deg") if isinstance(trace, dict) else None
        if not isinstance(t_ms, list) or not isinstance(angles_deg, list) or len(t_ms) != len(angles_deg) or len(t_ms) < 2:
            continue
        d_force = float(forces[m] - forces[m - 1])
        if abs(d_force) < _MIN_FORCE_STEP_N:
            continue
        try:
            t_s = np.asarray(t_ms, dtype=float) / 1000.0
            ang = np.asarray(angles_deg, dtype=float)
        except (TypeError, ValueError):
            continue
        if ang.ndim != 2 or ang.shape[1] != len(mm_per_deg):
            continue
        start, samples, end = coordinates.transients[m]
        position = _position_at_lengths(anchors_arr, lengths[m - 1], offsets, swivel=swivel)
        terms = _step_terms(
            anchors_arr, position, sensor, held, d_force, end - start,
            stiffness, strands, advantage, extra,
            swivel=swivel, structural_compliance=structural_compliance,
        )
        if terms is None:
            continue
        a_m, b_m = terms
        dm_set_m = float(end[sensor] - start[sensor])
        k_set_m = float((dm_set_m - a_m) / b_m)
        deg_delta = ang[:, sensor] - float(ang[0, sensor])
        dm_trace_mm = samples[:, sensor] - float(samples[0, sensor])
        k_trace = (dm_trace_mm - a_m) / b_m
        fit = fit_step_transient(
            t_s,
            k_trace,
            d_force=d_force,
            k_settled=k_set_m,
            sensor_delta_deg=deg_delta,
        )
        elastic_frac = float(fit["elastic_fraction"])
        creep_frac = 1.0 - elastic_frac
        creep_mm = float(creep_frac * (dm_set_m - a_m))
        creep_deg = float(creep_frac * (float(levels[m]["mu_deg"][sensor]) - float(levels[m - 1]["mu_deg"][sensor])))
        results[m] = {
            "fit": fit,
            "a": a_m,
            "b": b_m,
            "d_force": d_force,
            "creep_mm": creep_mm,
            "creep_deg": creep_deg,
            "elastic_fraction": elastic_frac,
        }
    return results


def _continuation_loading_pairs(forces: np.ndarray) -> List[Tuple[int, int]]:
    """Same-direction loading steps after the first loading step (free of baseline reversal)."""
    pairs: List[Tuple[int, int]] = []
    for m in range(1, len(forces)):
        if forces[m] - forces[m - 1] < _MIN_FORCE_STEP_N:
            break
        if m >= 2:
            pairs.append((m - 1, m))
    return pairs


def _parse_estimator(
    estimator: str,
    *,
    use_transient_elastic: Optional[bool] = None,
    branch: Optional[str] = None,
) -> Tuple[str, bool]:
    est_mode = str(estimator or "settled").strip().lower()
    if est_mode not in ("settled", "transient", "continued"):
        raise ValueError(f"Unsupported compliance estimator {estimator!r}; expected 'settled', 'transient' or 'continued'")
    if use_transient_elastic is None:
        use_transient = est_mode == "transient"
    else:
        use_transient = bool(use_transient_elastic)
        est_mode = "transient" if use_transient else "settled"
    if est_mode == "continued" and branch == "unloading":
        raise ValueError("The continued compliance estimator requires the loading branch")
    return est_mode, use_transient


def _extract_row_transients(
    rows,
    anchors_arr: np.ndarray,
    offsets: np.ndarray,
    stiffness: float,
    strands: np.ndarray,
    advantage: np.ndarray,
    extra: np.ndarray,
    probe_material: "ProbeMaterial",
    material_model: FlexModel,
    *,
    swivel: Optional[dict],
    structural_compliance: np.ndarray,
    use_transient: bool,
    branch: Optional[str] = None,
) -> Tuple[List[Dict[int, Dict[str, object]]], bool]:
    row_transients: List[Dict[int, Dict[str, object]]] = []
    companion_rev_ratios: List[float] = []
    run_transient = bool(use_transient and branch != "unloading")
    for row in rows:
        (_, _, _, _, phase_role, _, _, sensor, held, forces, lengths, levels, mm_per_deg, _) = row
        transients = (
            _extract_adjacent_transients(
                levels, forces, lengths, mm_per_deg, sensor, held, anchors_arr, offsets,
                stiffness, strands, advantage, extra,
                coordinates=probe_material.coordinates(material_model, row),
                swivel=swivel, structural_compliance=structural_compliance,
            )
            if run_transient
            else {}
        )
        row_transients.append(transients)
        if phase_role == "antiphase" and 1 in transients and 2 in transients:
            tr1, tr2 = transients[1], transients[2]
            if tr1["d_force"] > 0.0 and tr2["d_force"] > 0.0 and tr1["fit"]["has_trace"] and tr2["fit"]["has_trace"]:
                k1, k2 = float(tr1["fit"]["k_el"]), float(tr2["fit"]["k_el"])
                if np.isfinite(k1) and np.isfinite(k2) and k1 > 0.0 and k2 > 0.0:
                    companion_rev_ratios.append(k1 / k2)
    reversal_filtered = bool(run_transient and len(companion_rev_ratios) >= 2 and float(np.median(companion_rev_ratios)) < 0.85)
    return row_transients, reversal_filtered


def _select_level_pairs(
    forces: np.ndarray,
    lengths: np.ndarray,
    levels: Sequence[dict],
    sensor: int,
    mm_per_deg: np.ndarray,
    *,
    pairs: Optional[Sequence[Tuple[int, int]]],
    est_mode: str,
    branch: Optional[str],
    friction_reversal_filtered: bool,
) -> Sequence[Tuple[int, int]]:
    if pairs is not None:
        return pairs
    if est_mode == "continued":
        # The first pull may take up a static bearing difference. Require
        # two consecutive shortening motions at increasing commanded force.
        shortening = _resolved_shortening(levels, lengths, sensor, mm_per_deg)
        return [(i, j) for i, j in _continuation_loading_pairs(forces) if shortening[i - 1] and shortening[j - 1]]
    if friction_reversal_filtered:
        cont = _continuation_loading_pairs(forces)
        if cont:
            return cont
    return _branch_level_pairs(forces, branch) if branch is not None else _default_level_pairs(forces)


def _transient_creep_for_step(
    transients: Dict[int, Dict[str, object]],
    i: int,
    j: int,
    d_force: float,
    *,
    use_transient: bool,
    branch: Optional[str] = None,
) -> Tuple[float, float, bool]:
    if (
        use_transient
        and branch != "unloading"
        and d_force > 0.0
        and j > i
        and all(m in transients and transients[m]["d_force"] > 0.0 for m in range(i + 1, j + 1))
    ):
        creep_mm = sum(float(transients[m]["creep_mm"]) for m in range(i + 1, j + 1))
        creep_deg = sum(float(transients[m]["creep_deg"]) for m in range(i + 1, j + 1))
        used = any(bool(transients[m]["fit"]["has_trace"]) for m in range(i + 1, j + 1))
        return creep_mm, creep_deg, used
    return 0.0, 0.0, False


def _group_antiphase_buckets(
    pair_buckets: Dict[tuple, dict],
    *,
    use_transient: bool,
) -> Tuple[List[Tuple[int, int, Tuple[dict, ...]]], int, int]:
    """Match primary/antiphase probe steps into cogging-cancelled groups."""
    groups: List[Tuple[int, int, Tuple[dict, ...]]] = []
    num_antiphase_pairs = 0
    num_elastic_antiphase_pairs = 0
    for bucket_key, bucket in pair_buckets.items():
        b_sweep_idx, b_sensor = int(bucket_key[0]), int(bucket_key[3])
        roles = bucket["roles"]
        period_deg = float(bucket["period_deg"])
        if "phase_levels" in bucket:
            if not roles.get("primary"):
                groups.extend((b_sweep_idx, b_sensor, (s,)) for s in roles.get("antiphase", []))
                continue
            verified = {row["primary_level"]: row["companion_level"]
                        for row in bucket["phase_levels"] if row.get("verified") is True}
            second_by_levels = {(s["i"], s["j"]): s for s in roles.get("antiphase", [])}
            for s1 in roles.get("primary", []):
                s2 = second_by_levels.get((verified.get(s1["i"]), verified.get(s1["j"])))
                elastic_matched = False
                if s2 is None and use_transient:
                    cand = second_by_levels.get((s1["i"], s1["j"]))
                    if cand is not None:
                        tol = max(0.1, 0.05 * max(abs(s1["d_force"]), abs(cand["d_force"])))
                        if (
                            (s1["used_transient"] or cand["used_transient"])
                            and abs(s1["d_force"] - cand["d_force"]) <= tol
                            and is_antiphase_delta(cand["start_deg"] - s1["start_deg"], period_deg)
                            and is_antiphase_delta(cand["el_end_deg"] - s1["el_end_deg"], period_deg)
                        ):
                            s2 = cand
                            elastic_matched = True
                if s2 is None:
                    groups.append((b_sweep_idx, b_sensor, (s1,)))
                else:
                    groups.append((b_sweep_idx, b_sensor, (s1, s2)))
                    num_antiphase_pairs += 1
                    if elastic_matched:
                        num_elastic_antiphase_pairs += 1
            continue
        if "primary" in roles and "antiphase" in roles:
            first_steps, second_steps = roles["primary"], roles["antiphase"]
        elif len(roles) == 2:
            first_steps, second_steps = list(roles.values())
        else:
            for steps in roles.values():
                groups.extend((b_sweep_idx, b_sensor, (s,)) for s in steps)
            continue
        used_second = set()
        matched_any = False
        for s1 in first_steps:
            best_idx, best_diff = None, float("inf")
            for idx2, s2 in enumerate(second_steps):
                if idx2 in used_second:
                    continue
                diff = abs(s1["d_force"] - s2["d_force"])
                tol = max(0.1, 0.05 * max(abs(s1["d_force"]), abs(s2["d_force"])))
                if diff <= tol and diff < best_diff:
                    best_diff, best_idx = diff, idx2
            if best_idx is not None:
                used_second.add(best_idx)
                groups.append((b_sweep_idx, b_sensor, (s1, second_steps[best_idx])))
                num_antiphase_pairs += 1
                matched_any = True
        if not matched_any:
            groups.extend((b_sweep_idx, b_sensor, (s,)) for s in first_steps)
    return groups, num_antiphase_pairs, num_elastic_antiphase_pairs


def _record_probe_steps(
    row,
    held_idx: Sequence[int],
    probe_steps: List[dict],
    pair_buckets: Dict[tuple, dict],
    ungrouped: List[Tuple[int, int, Tuple[dict, ...]]],
) -> None:
    if not probe_steps:
        return
    sweep_idx, probe_idx, direction, pair_id, phase_role, antiphase_verified, phase_levels, sensor, *_, period_deg = row
    if pair_id is not None and (antiphase_verified or phase_levels is not None):
        bucket_key = (sweep_idx, direction, str(pair_id), sensor, tuple(held_idx))
        role = str(phase_role) if phase_role in ("primary", "antiphase") else f"probe_{probe_idx}"
        bucket = pair_buckets.setdefault(bucket_key, {"roles": {}, "period_deg": period_deg})
        bucket["roles"].setdefault(role, []).extend(probe_steps)
        if phase_levels is not None:
            bucket["phase_levels"] = phase_levels
    else:
        ungrouped.extend((sweep_idx, sensor, (s,)) for s in probe_steps)
