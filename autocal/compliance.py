"""Compliance estimation, adaptive collection and firmware export decisions.

The fitters in autocal.probes evaluate a single material model. This module
owns iteration to a consistent rope stiffness, convergence checks, and how
an accepted result may be used. The observation boundary and data format
are shared with the rest of Autocal.
"""
from __future__ import annotations

from typing import Dict, List, Literal, Optional, Sequence, Tuple

import numpy as np

from autocal.dataset_roles import has_compliance_probes
from autocal.flex import FlexModel
from autocal.probes.joint import _rope_and_structural_compliance_at
from autocal.probes.material import ProbeCoordinates as ProbeCoordinates
from autocal.probes.material import (
    ProbeMaterial,
    _default_forbidden_anchors,
)
from autocal.probes.material import _probe_material_lengths as _probe_material_lengths
from autocal.probes.material import _probe_rows as _probe_rows
from autocal.probes.mechanics import _line_description as _line_description
from autocal.probes.mechanics import _structural_compliance_array
from autocal.probes.scale import (
    _MAX_PLAUSIBLE_K,
    _MIN_PLAUSIBLE_K,
    _estimate_compliance_scale_at,
)

ADAPTIVE_MIN_STEPS = 8
ADAPTIVE_MIN_EFFECTIVE_STEPS = 6.0
ADAPTIVE_MIN_PROBED_SWEEPS = 2
ADAPTIVE_TARGET_SENSORS = 3
ADAPTIVE_MAX_RELATIVE_K_STD = 0.05
ADAPTIVE_MAX_MEDIAN_GAP = 0.10
_MATERIAL_EA_RTOL = 1e-9
_MATERIAL_EA_MAX_ITERATIONS = 20
MATERIAL_EA_NOT_CONVERGED = "material_ea_not_converged"


def material_ea_converged(result: Optional[Dict[str, object]]) -> bool:
    """Whether a probe estimate's material was replayed at the EA it returns (part of acceptance).

    A result whose fixed point did not converge is internally inconsistent: it is kept for
    diagnostics but must not drive parameter updates, firmware export or adaptive-probing stops.
    """
    return isinstance(result, dict) and result.get("material_ea_converged", True) is True


def _material_ea_unconverged(result: Dict[str, object], iterations: int) -> Dict[str, object]:
    """Keep a non-converged estimate for debugging, but reject it for export."""
    out = {**result, "material_ea_iterations": iterations, "material_ea_converged": False}
    if "export_acceptable" in result:
        out.update(export_acceptable=False, identifiable=False, rejection_reason=MATERIAL_EA_NOT_CONVERGED,
                   fit_rejection_reason=result.get("rejection_reason"))
    return out


def _iterate_material_ea(
    first_result: Optional[Dict[str, object]],
    eval_at_ea,
    *,
    ea_key: str,
    iterate: bool,
) -> Optional[Dict[str, object]]:
    if first_result is None or not iterate:
        return None if first_result is None else {**first_result, "material_ea_iterations": 0, "material_ea_converged": True}
    result = first_result
    for iteration in range(1, _MATERIAL_EA_MAX_ITERATIONS + 1):
        material_ea = float(result[ea_key])
        if not np.isfinite(material_ea) or material_ea <= 0.0:
            return _material_ea_unconverged(result, iteration - 1)
        candidate = eval_at_ea(material_ea)
        if candidate is None:
            return _material_ea_unconverged(result, iteration)
        result = candidate
        if abs(float(result[ea_key]) - material_ea) <= _MATERIAL_EA_RTOL * material_ea:
            return {**result, "material_ea_iterations": iteration, "material_ea_converged": True}
    return _material_ea_unconverged(result, _MATERIAL_EA_MAX_ITERATIONS)


def estimate_compliance_scale(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    swivel: Optional[dict] = None,
    pairs: Optional[Sequence[Tuple[int, int]]] = None,
    branch: Optional[str] = None,
    estimator: str = "settled",
    use_transient_elastic: Optional[bool] = None,
) -> Optional[Dict[str, object]]:
    """Estimate compliance scale `k = EA_cfg / EA_true` from recorded compliance probes.

    Defaults to `estimator="settled"` (settled-endpoint slope). Pass `estimator="transient"`
    (or `use_transient_elastic=True`) to opt in to the experimental step-transient
    decomposition when `level["trace"]` time-series are present.

    Use the winding anchors frozen by the geometry fit for traced material.
    `anchors` and `home_offsets_mm` describe the probe's load geometry.

    Drum storage density depends on the rope EA being estimated (`rho = 1 / (1 + T / EA)`), so with
    drum storage the probe material is replayed at a candidate EA and the estimate is repeated at
    the EA it returns until the two agree to `_MATERIAL_EA_RTOL` (a fixed point). `material_ea_n` is
    the EA the returned material was replayed at; `material_ea_converged` says whether it agrees.
    A non-converged estimate is returned for diagnostics only (`material_ea_converged()`): it must
    not set the anchor fit's stiffness or end adaptive probing.

    Returns a diagnostics dict with `k_hat`, `stiffness_n` (`EA_cfg / k_hat`), `k_std`,
    cluster-robust between-cycle / between-sensor uncertainty, `num_steps`, and
    `source = "compliance_probe"`, or None if insufficient/implausible.
    """
    num_anchors = np.asarray(anchors).shape[0]
    m666_cfg = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    flex_model = FlexModel.from_m666(m666_cfg, num_axes=num_anchors)
    probe_material = ProbeMaterial(dataset, anchors=winding_anchors)
    kwargs = dict(swivel=swivel, pairs=pairs, branch=branch, estimator=estimator,
                  use_transient_elastic=use_transient_elastic)
    first = _estimate_compliance_scale_at(dataset, anchors, home_offsets_mm, flex_model, probe_material, **kwargs)
    return _iterate_material_ea(
        first,
        lambda ea: _estimate_compliance_scale_at(
            dataset, anchors, home_offsets_mm, flex_model.with_rope_stiffness(ea), probe_material, **kwargs,
        ),
        ea_key="stiffness_n",
        iterate=bool(flex_model is not None and flex_model.has_spool_physics),
    )


def assess_compliance_probe_sufficiency(
    dataset: dict,
    anchors: Optional[np.ndarray],
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    swivel: Optional[dict] = None,
    estimator: str = "settled",
    min_steps: int = ADAPTIVE_MIN_STEPS,
    min_effective_steps: float = ADAPTIVE_MIN_EFFECTIVE_STEPS,
    min_probed_sweeps: int = ADAPTIVE_MIN_PROBED_SWEEPS,
    target_sensors: int = ADAPTIVE_TARGET_SENSORS,
    max_relative_k_std: float = ADAPTIVE_MAX_RELATIVE_K_STD,
    max_median_gap: float = ADAPTIVE_MAX_MEDIAN_GAP,
) -> Dict[str, object]:
    """Decide whether collected compliance probes already yield a tight stiffness estimate."""
    if anchors is None:
        return {"sufficient": False, "should_probe": True, "reason": "no_anchors", "estimate": None}
    anchors_arr = np.asarray(anchors, dtype=float)
    if anchors_arr.ndim != 2 or anchors_arr.shape[0] == 0 or not np.all(np.isfinite(anchors_arr)):
        return {"sufficient": False, "should_probe": True, "reason": "invalid_anchors", "estimate": None}

    est = estimate_compliance_scale(
        dataset, anchors_arr, home_offsets_mm, winding_anchors=winding_anchors, swivel=swivel, estimator=estimator,
    )
    if est is None:
        return {"sufficient": False, "should_probe": True, "reason": "no_valid_estimate", "estimate": None}

    num_anchors = int(dataset.get("num_anchors", anchors_arr.shape[0]))
    machine_type = str(dataset.get("machine_type", ""))
    forbidden = _default_forbidden_anchors(machine_type, num_anchors)
    num_probeable = max(1, num_anchors - len(forbidden))
    required_sensors = min(int(target_sensors), num_probeable)

    num_steps = int(est["num_steps"])
    effective_steps = float(est["effective_steps"])
    num_sensors = len(est["sensor_anchors"])
    num_probed_sweeps = int(est["num_probed_sweeps"])
    k_hat = float(est["k_hat"])
    k_std = float(est["k_std"])
    step_rel_k_std = (k_std / k_hat) if (np.isfinite(k_std) and k_hat > 0.0) else float("inf")
    between_cycle_rel_se = est.get("between_cycle_rel_se")
    between_sensor_rel_se = est.get("between_sensor_rel_se")
    rel_candidates = [step_rel_k_std]
    if isinstance(between_cycle_rel_se, (int, float)) and np.isfinite(between_cycle_rel_se):
        rel_candidates.append(float(between_cycle_rel_se))
    if isinstance(between_sensor_rel_se, (int, float)) and np.isfinite(between_sensor_rel_se):
        rel_candidates.append(float(between_sensor_rel_se))
    rel_k_std = max(rel_candidates)
    step_k_median = float(est["step_k_median"])
    median_gap = (
        abs(k_hat - step_k_median) / k_hat
        if (np.isfinite(step_k_median) and k_hat > 0.0)
        else float("inf")
    )

    unmet: List[str] = []
    if not material_ea_converged(est):
        unmet.append(MATERIAL_EA_NOT_CONVERGED)
    if num_probed_sweeps < min_probed_sweeps:
        unmet.append(f"probed_sweeps={num_probed_sweeps}<{min_probed_sweeps}")
    if num_steps < min_steps:
        unmet.append(f"steps={num_steps}<{min_steps}")
    if effective_steps < min_effective_steps:
        unmet.append(f"effective_steps={effective_steps:.1f}<{min_effective_steps:g}")
    if num_sensors < required_sensors:
        unmet.append(f"sensors={num_sensors}<{required_sensors}")
    if rel_k_std > max_relative_k_std:
        unmet.append(f"rel_k_std={rel_k_std:.4f}>{max_relative_k_std:g}")
    if median_gap > max_median_gap:
        unmet.append(f"median_gap={median_gap:.4f}>{max_median_gap:g}")

    sufficient = not unmet
    return {
        "sufficient": sufficient,
        "should_probe": not sufficient,
        "reason": "sufficient" if sufficient else ",".join(unmet),
        "required_sensors": required_sensors,
        "rel_k_std": rel_k_std if np.isfinite(rel_k_std) else None,
        "step_rel_k_std": step_rel_k_std if np.isfinite(step_rel_k_std) else None,
        "between_cycle_rel_se": between_cycle_rel_se,
        "between_sensor_rel_se": between_sensor_rel_se,
        "median_gap": median_gap if np.isfinite(median_gap) else None,
        "estimate": est,
    }


ConfiguredStiffnessProvenance = Literal["intrinsic_known", "legacy_effective", "unverified"]
ResolvedStiffnessProvenance = Literal["intrinsic_known", "joint_identified", "effective_unseparated"]
VALID_STIFFNESS_PROVENANCES: Tuple[ConfiguredStiffnessProvenance, ...] = (
    "intrinsic_known",
    "legacy_effective",
    "unverified",
)
EXPORTABLE_M666_S_PROVENANCES = frozenset({"intrinsic_known", "joint_identified"})


def with_known_rope_storage(dataset: dict, provenance: Optional[str]) -> dict:
    """Model the rope's winding strain without changing the recorded firmware configuration."""
    if provenance != "intrinsic_known" or not dataset.get("spool_trace"):
        return dataset
    config = dataset.get("config") or {}
    m666 = config.get("m666_before_data_collection") or {}
    model = FlexModel.from_m666(m666, num_axes=int(dataset["num_anchors"]), use_intrinsic_storage=True)
    if model is None or not model.strained_spool_storage or m666.get("V") != 0:
        return dataset
    return {**dataset, "config": {**config, "m666_before_data_collection": {**m666, "V": 1}}}


def configured_stiffness_provenance(dataset: dict) -> ConfiguredStiffnessProvenance:
    """Return the declared provenance of the machine's configured `M666 S` value.

    - `"intrinsic_known"`: independently measured/supplied intrinsic rope `EA` (e.g. bench tensile test).
    - `"legacy_effective"`: explicitly marked as a legacy effective span stiffness from an older run.
    - `"unverified"`: default when provenance is absent; MUST NOT be treated as a known material property.
    """
    config = dataset.get("config") if isinstance(dataset, dict) else None
    if not isinstance(config, dict):
        return "unverified"
    m666 = config.get("m666_before_data_collection")
    raw = config.get("stiffness_provenance")
    if raw is None and isinstance(m666, dict):
        raw = m666.get("stiffness_provenance")
    if isinstance(raw, str):
        norm = raw.strip().lower()
        if norm in VALID_STIFFNESS_PROVENANCES:
            return norm
    return "unverified"


def physical_model_params_from_resolved_stiffness(
    resolved: Optional[Dict[str, object]],
) -> Tuple[float, Optional[Tuple[float, ...]], Optional[float], bool]:
    """Map a `resolve_measured_stiffness()` result to coherent `(k_mult, c_struct, rope_ea, estimated)`.

    Guarantees that anchor fitting, covariance, jackknife, sweep planning, and exported
    `M666` / `M666.1` parameters all share the exact same physical model:
      - Joint L1/L3 export (`export_m666_s=True`): sets `rope_ea` to the identified intrinsic
        rope stiffness, `c_struct` to the identified structural compliance (including explicit
        zeros when clearing a stale value), and `k_mult = 1.0`.
      - Known rope EA + identified L3 (`export_m666_1_c=True`, `export_m666_s=False`):
        preserves configured intrinsic rope EA (`rope_ea=None`, `k_mult=1.0`) and applies the
        identified `c_struct` directly without absorbing L3 into a rope-stiffness multiplier.
      - Unseparated effective span probe (`source == "compliance_probe"`): uses its effective
        `spring_k_multiplier` internally for anchor fitting while exporting neither `M666 S`
        nor `M666.1 C`.
    """
    if not isinstance(resolved, dict):
        return 1.0, None, None, False
    if bool(resolved.get("export_m666_s")):
        ea = resolved.get("intrinsic_rope_stiffness_n")
        raw_c = resolved.get("structural_compliance_mm_per_n")
        c_tuple = tuple(float(v) for v in raw_c) if raw_c is not None else None
        ea_val = float(ea) if isinstance(ea, (int, float)) and np.isfinite(ea) and float(ea) > 0.0 else None
        return 1.0, c_tuple, ea_val, True
    if bool(resolved.get("export_m666_1_c")):
        raw_c = resolved.get("structural_compliance_mm_per_n")
        c_tuple = tuple(float(v) for v in raw_c) if raw_c is not None else None
        return 1.0, c_tuple, None, True
    if resolved.get("source") == "compliance_probe":
        mult = resolved.get("spring_k_multiplier")
        if isinstance(mult, (int, float)) and np.isfinite(mult) and float(mult) > 0.0:
            return float(mult), None, None, True
    return 1.0, None, None, False


def resolve_measured_stiffness(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    varpro: Optional[dict] = None,
    swivel: Optional[dict] = None,
    estimator: str = "settled",
    stiffness_provenance: Optional[str] = None,
) -> Optional[Dict[str, object]]:
    """Resolve effective span compliance vs intrinsic rope `EA` / L3 `C_struct` export decisions.

    Separates effective span calibration results from intrinsic rope identification results:
      - When `stiffness_provenance == "intrinsic_known"` (an independently supplied rope `EA`),
        `M666 S` is NEVER overwritten (`export_m666_s = False`). If compliance probes are present,
        L3 structural compliance `C_struct` is identified holding intrinsic `EA` fixed and
        marked for export to `M666.1 C` only when optimizer convergence, residual quality,
        parameter uncertainty, and bound checks all pass (`export_acceptable = True`).
      - Otherwise (`"unverified"` or `"legacy_effective"`), `M666 S` is exported ONLY when joint
        L1/L3 identification confirms span-length/reeving separation and passes all acceptance
        checks (`export_acceptable = True`). When valid identification finds `C_struct == 0`
        while firmware currently has nonzero structural compliance configured, `M666.1 C0:...`
        is exported explicitly to clear the stale value.
      - Unseparated compliance probes and VarPro gravity fits are returned as effective span
        compliance (`interpretation = "effective_span_stiffness"`, `export_m666_s = False`)
        so they never overwrite `M666 S` or corrupt S4 strained spool storage.
      - A probe estimate whose material EA did not converge (`material_ea_converged`) sets no
        model parameter: it is attached as `unconverged_probe` (alone, a `diagnostic_only` result).
        The joint fit rejects its own non-convergence through `export_acceptable`.
    """
    provenance = (
        str(stiffness_provenance).strip().lower()
        if isinstance(stiffness_provenance, str) and stiffness_provenance.strip().lower() in VALID_STIFFNESS_PROVENANCES
        else configured_stiffness_provenance(dataset)
    )
    anchors_arr = np.asarray(anchors, dtype=float)
    num_anchors = int(anchors_arr.shape[0]) if anchors_arr.ndim == 2 else int(dataset.get("num_anchors", 0))
    probe = estimate_compliance_scale(
        dataset, anchors_arr, home_offsets_mm, winding_anchors=winding_anchors, swivel=swivel, estimator=estimator,
    )
    # A probe whose material EA did not converge is diagnostics only (`material_ea_converged`).
    unconverged_probe = None
    if probe is not None and not material_ea_converged(probe):
        unconverged_probe, probe = probe, None
    out = _resolve_measured_stiffness(dataset, anchors_arr, home_offsets_mm, varpro, probe, provenance,
                                      num_anchors=num_anchors, swivel=swivel, estimator=estimator,
                                      winding_anchors=winding_anchors)
    if unconverged_probe is None:
        return out
    if out is None:
        return {
            "source": "compliance_probe_unconverged",
            "estimator": str(estimator or "settled"),
            "interpretation": "diagnostic_only",
            "configured_stiffness_provenance": provenance,
            "export_m666_s": False,
            "export_m666_1_c": False,
            "export_blocked_reason": MATERIAL_EA_NOT_CONVERGED,
            "stiffness_n": None,
            "unconverged_probe": unconverged_probe,
        }
    return {**out, "unconverged_probe": unconverged_probe}


def _resolve_measured_stiffness(dataset, anchors_arr, home_offsets_mm, varpro, probe, provenance, *,
                                num_anchors, swivel, estimator, winding_anchors):
    """`resolve_measured_stiffness` given the (converged) probe estimate, or None."""
    configured_c_struct = _structural_compliance_array(dataset, num_anchors) if num_anchors > 0 else np.zeros(0, dtype=float)
    has_configured_l3 = bool(np.any(configured_c_struct > 1e-6))

    if provenance == "intrinsic_known":
        l3_est = (
            estimate_rope_and_structural_compliance(
                dataset, anchors_arr, home_offsets_mm, swivel=swivel,
                fixed_rope_ea=True, estimator=estimator, winding_anchors=winding_anchors,
            )
            if has_compliance_probes(dataset)
            else None
        )
        if l3_est is not None and bool(l3_est.get("export_acceptable")):
            c_hat = max(float(l3_est["structural_compliance_mm_per_n"]), 0.0)
            if c_hat <= 1e-5:
                c_hat = 0.0
            c_vec = [c_hat] * num_anchors if num_anchors > 0 else [c_hat]
            export_c = bool(c_hat > 1e-5 or has_configured_l3)
            out: Dict[str, object] = {
                "source": "compliance_probe_l3_fixed_ea",
                "estimator": str(estimator or "settled"),
                "interpretation": "structural_compliance_given_known_rope_ea",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "intrinsic_known",
                "export_m666_s": False,
                "export_m666_1_c": export_c,
                "export_blocked_reason": "intrinsic_rope_ea_preserved",
                "configured_rope_stiffness_n": float(l3_est["rope_stiffness_n"]),
                "intrinsic_rope_stiffness_n": float(l3_est["rope_stiffness_n"]),
                "structural_compliance_mm_per_n": c_vec,
                "structural_compliance_scalar_mm_per_n": c_hat,
                "structural_compliance_std_mm_per_n": float(l3_est["structural_compliance_std_mm_per_n"]),
                "l3_identification": l3_est,
                "num_steps": int(l3_est["num_steps"]),
                "k_hat": float(probe["k_hat"]) if probe is not None else 1.0,
                "stiffness_cfg_n": float(l3_est["rope_stiffness_n"]),
                "stiffness_n": float(probe["stiffness_n"]) if probe is not None else float(l3_est["rope_stiffness_n"]),
                "effective_span_stiffness_n": float(probe["stiffness_n"]) if probe is not None else None,
            }
            if probe is not None:
                out["effective_probe"] = probe
            return out
        reject_reason = (
            f"l3_rejected:{l3_est.get('rejection_reason')}"
            if isinstance(l3_est, dict) and l3_est.get("rejection_reason")
            else "intrinsic_rope_ea_preserved"
        )
        if probe is not None:
            out_diag: Dict[str, object] = {
                **probe,
                "interpretation": "effective_span_stiffness",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "intrinsic_known",
                "export_m666_s": False,
                "export_m666_1_c": False,
                "export_blocked_reason": reject_reason,
                "effective_span_stiffness_n": float(probe["stiffness_n"]),
                "intrinsic_rope_stiffness_n": float(probe["stiffness_cfg_n"]),
            }
            if l3_est is not None:
                out_diag["l3_identification"] = l3_est
            return out_diag
        if l3_est is not None:
            return {
                "source": "compliance_probe_l3_fixed_ea",
                "estimator": str(estimator or "settled"),
                "interpretation": "diagnostic_only",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "intrinsic_known",
                "export_m666_s": False,
                "export_m666_1_c": False,
                "export_blocked_reason": reject_reason,
                "configured_rope_stiffness_n": float(l3_est["rope_stiffness_n"]),
                "intrinsic_rope_stiffness_n": float(l3_est["rope_stiffness_n"]),
                "stiffness_cfg_n": float(l3_est["rope_stiffness_n"]),
                "stiffness_n": None,
                "effective_span_stiffness_n": None,
                "l3_identification": l3_est,
                "num_steps": int(l3_est["num_steps"]),
            }
    elif has_compliance_probes(dataset):
        joint_est = estimate_rope_and_structural_compliance(
            dataset, anchors_arr, home_offsets_mm, swivel=swivel,
            fixed_rope_ea=False, estimator=estimator, winding_anchors=winding_anchors,
        )
        joint_ea = (
            float(joint_est["rope_stiffness_n"])
            if (joint_est is not None and isinstance(joint_est.get("rope_stiffness_n"), (int, float)))
            else float("nan")
        )
        joint_k = (
            float(joint_est["k_rope_hat"])
            if (joint_est is not None and isinstance(joint_est.get("k_rope_hat"), (int, float)))
            else float("nan")
        )
        joint_k_std = (
            float(joint_est["k_rope_std"])
            if (joint_est is not None and isinstance(joint_est.get("k_rope_std"), (int, float)))
            else float("nan")
        )
        if (
            joint_est is not None
            and bool(joint_est.get("export_acceptable"))
            and np.isfinite(joint_ea)
            and joint_ea > 0.0
            and np.isfinite(joint_k)
            and joint_k > 0.0
        ):
            c_hat = max(float(joint_est["structural_compliance_mm_per_n"]), 0.0)
            if c_hat <= 1e-5:
                c_hat = 0.0
            c_vec = [c_hat] * num_anchors if num_anchors > 0 else [c_hat]
            out_joint: Dict[str, object] = {
                **(probe if probe is not None else {}),
                "source": "compliance_probe_joint_l1_l3",
                "estimator": str(estimator or "settled"),
                "interpretation": "intrinsic_rope_ea",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "joint_identified",
                "export_m666_s": True,
                # Explicitly export zero when valid joint identification replaces a stale nonzero L3 value.
                "export_m666_1_c": bool(c_hat > 1e-5 or has_configured_l3),
                "k_hat": joint_k,
                "k_std": joint_k_std,
                "stiffness_cfg_n": float(probe["stiffness_cfg_n"]) if probe is not None else float(joint_ea * joint_k),
                "stiffness_n": joint_ea,
                "intrinsic_rope_stiffness_n": joint_ea,
                "effective_span_stiffness_n": float(probe["stiffness_n"]) if probe is not None else None,
                "spring_k_multiplier": float(1.0 / joint_k),
                "structural_compliance_mm_per_n": c_vec,
                "structural_compliance_scalar_mm_per_n": c_hat,
                "num_steps": int(joint_est["num_steps"]),
                "joint_l1_l3": joint_est,
            }
            if probe is not None:
                out_joint["effective_probe"] = probe
            return out_joint
        if probe is not None:
            block_reason = (
                str(joint_est["rejection_reason"])
                if isinstance(joint_est, dict) and joint_est.get("rejection_reason")
                else "l1_l3_not_separated"
            )
            return {
                **probe,
                "interpretation": "effective_span_stiffness",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "effective_unseparated",
                "export_m666_s": False,
                "export_m666_1_c": False,
                "export_blocked_reason": block_reason,
                "effective_span_stiffness_n": float(probe["stiffness_n"]),
                "intrinsic_rope_stiffness_n": None,
                "joint_l1_l3": joint_est,
            }

    if isinstance(varpro, dict) and varpro.get("k_grav_identifiable"):
        ea_est = varpro.get("ea_estimated_n")
        k_grav = varpro.get("k_grav_hat")
        if (
            isinstance(ea_est, (int, float))
            and np.isfinite(ea_est)
            and float(ea_est) > 0.0
            and isinstance(k_grav, (int, float))
            and np.isfinite(k_grav)
            and _MIN_PLAUSIBLE_K <= float(k_grav) <= _MAX_PLAUSIBLE_K
        ):
            ea_cfg = float(varpro.get("ea_cfg_n", float(ea_est) * float(k_grav)))
            return {
                "source": "varpro",
                "interpretation": "effective_span_stiffness",
                "configured_stiffness_provenance": provenance,
                "stiffness_provenance": "intrinsic_known" if provenance == "intrinsic_known" else "effective_unseparated",
                "export_m666_s": False,
                "export_m666_1_c": False,
                "export_blocked_reason": (
                    "intrinsic_rope_ea_preserved"
                    if provenance == "intrinsic_known"
                    else "varpro_does_not_separate_l1_l3"
                ),
                "k_hat": float(k_grav),
                "k_std": float(varpro.get("ea_grav_std", float("nan"))),
                "stiffness_cfg_n": ea_cfg,
                "stiffness_n": float(ea_est),
                "effective_span_stiffness_n": float(ea_est),
                "intrinsic_rope_stiffness_n": ea_cfg if provenance == "intrinsic_known" else None,
                "spring_k_multiplier": float(1.0 / float(k_grav)),
                "num_steps": 0,
            }
    return None


def estimate_rope_and_structural_compliance(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Optional[Sequence[float]] = None,
    *,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
    swivel: Optional[dict] = None,
    fixed_rope_ea: bool = False,
    estimator: str = "settled",
) -> Optional[Dict[str, object]]:
    """Diagnose L1 intrinsic rope compliance (1/EA) and L3 constant series structural compliance (mm/N).

    The residual replays probe material at each candidate EA. With `estimator="transient"`, the
    creep each transient subtracts is also material, so the transients are replayed at the fitted
    EA and the fit repeated until the two agree to `_MATERIAL_EA_RTOL` (`material_ea_converged`).
    Convergence is part of acceptance: a non-converged fit is returned for diagnostics with
    `export_acceptable = False` and `rejection_reason = "material_ea_not_converged"` (the fit's own
    reason, if any, in `fit_rejection_reason`). See `_rope_and_structural_compliance_at`.
    """
    num_anchors = np.asarray(anchors).shape[0]
    m666_cfg = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    flex_model = FlexModel.from_m666(m666_cfg, num_axes=num_anchors,
                                    use_intrinsic_storage=bool(dataset.get("spool_trace")))
    probe_material = ProbeMaterial(dataset, anchors=winding_anchors)
    kwargs = dict(swivel=swivel, fixed_rope_ea=fixed_rope_ea, estimator=estimator, probe_material=probe_material)
    first = _rope_and_structural_compliance_at(dataset, anchors, home_offsets_mm, **kwargs)
    iterate = (
        str(estimator or "").strip().lower() == "transient"
        and flex_model is not None
        and flex_model.has_spool_physics
        and not fixed_rope_ea
    )
    return _iterate_material_ea(
        first,
        lambda ea: _rope_and_structural_compliance_at(
            dataset, anchors, home_offsets_mm, transient_model=flex_model.with_rope_stiffness(ea), **kwargs,
        ),
        ea_key="rope_stiffness_n",
        iterate=iterate,
    )
