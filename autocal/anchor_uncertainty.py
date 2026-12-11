"""Anchor uncertainty in mm, from refits that each leave out one whole sweep.

Fit cost cannot rank calibrations by accuracy. More poses expose more model
mismatch, so cost grows while anchors improve. In 69 distinct recorded headless
runs (HP3, HP4, HP5), the final fit cost did not track the true anchor error
(Spearman +0.05), while this spread did (+0.64), and every run off by more
than 10 mm reported more than 5 mm. Those runs fitted one shared low-anchor z.

With every low z free, leaving out one of HP5's five sweeps can remove the
only constraint on one anchor coordinate (a low anchor's height or radius, or
the top anchor's height). That single fold then moves the coordinate by
several mm for structural reasons, and the spread called sub-mm calibrations
"poor". Which folds lose a coordinate is known from the poses alone: the
information the kept points carry. A fold whose information-implied standard
deviation for a coordinate exceeds SINGLE_UNIT_RATIO times the full data's,
while every other fold keeps that coordinate, is left out of that coordinate's
spread, and the coordinate is reported as resting on a single unit: that unit is
not cross-checked, because no statistic over these folds can tell its corruption
from its structural loss. Everything else keeps the classical spread. A median of
the folds was tried and rejected: it also discards the one clean fold when a
single sweep is corrupted, and called two injected 5-6 mm failures "usable". In the research session (2026-11-20
uneven low-anchor heights, E12) this rule removed 3 of 4 false "poor" labels
on 9 sub-mm HP5/HP5r runs, kept "poor" on every one of 56 single-sweep
corruptions the classical spread called poor, and changed no patience stop
or applied fit in an 84-run corpus replay.

Bias that every sweep shares does not move a jackknife estimate. Examples are
unmodelled line stretch with uniform tension and wrong reeving geometry. HP4,
for example, keeps D.z about 4.6 mm low while its jackknife reports 1-2 mm.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import numpy as np

from autocal.compliance import (
    estimate_compliance_scale,
    has_compliance_probes,
    physical_model_params_from_resolved_stiffness,
    material_ea_converged,
    resolve_measured_stiffness,
)
from autocal.dataset_roles import measurement_groups
from autocal.pose_fit import (
    HOME_OFFSET_PRIOR_SIGMA_MM,
    PosePhysicalModel,
    dataset_line_lengths,
    fit_point_positions,
    fit_pose_least_squares,
)
from autocal.swivel_pulley import swivel_geometry_from_m669

MIN_SWEEPS = 3
# Leaving out an average one of n units raises a coordinate's information-implied std
# by about sqrt(n / (n - 1)); on recorded HP5/HP5r runs ordinary folds mostly stay below
# 3.7, and a fold that alone loses a coordinate's only constraint reaches 4.3-14.
SINGLE_UNIT_RATIO = 3.0
# A newest fit more uncertain than both of these has diverged. A ratio of 10 changed
# no choice in the recorded corpus; 2-5 picked worse early fits. The floor keeps a
# near-zero early value from rejecting every later fit that is still usable.
DIVERGED_UNCERTAINTY_RATIO = 10.0
DIVERGED_UNCERTAINTY_FLOOR_MM = 3.0


def sweep_jackknife_mm(dataset: dict, anchors, *, fit_home_offsets: bool = True,
                       use_noise_mean: bool = True) -> Optional[float]:
    """Largest anchor-coordinate jackknife standard deviation, in mm (see sweep_jackknife)."""
    return sweep_jackknife(dataset, anchors, fit_home_offsets=fit_home_offsets, use_noise_mean=use_noise_mean)[0]


def sweep_jackknife_details(
    dataset: dict,
    anchors,
    *,
    fit_home_offsets: bool = True,
    use_noise_mean: bool = True,
    fit_stretch_varpro: bool = False,
    varpro_fixed_ripple_period: Optional[int] = None,
    physical_model: Optional[PosePhysicalModel] = None,
    home_offsets_mm: Optional[np.ndarray] = None,
    reestimate_stiffness: bool | str = False,
) -> Dict[str, object]:
    """Leave-one-unit-out anchor jackknife with explicit conditioning and missing-fold semantics.

    Each refit leaves out one collection unit: a sweep, or a whole sphere mesh.
    When `physical_model` is provided, every fold uses the actual selected physical model
    (home offsets, VarPro and stiffness). Folds keep the full-dataset sheave friction.

    Stiffness handling modes (`reestimate_stiffness`) when `physical_model.stiffness_estimated` is True:
      - `False`: holds full-dataset `spring_k_multiplier` fixed across folds ->
        `"conditional_on_full_stiffness"`.
      - `True` / `"given_full_geometry"`: re-estimates compliance stiffness per fold from the
        reduced subset's compliance probes using full-dataset anchors and home offsets ->
        `"fold_stiffness_given_full_geometry"` (`stiffness_conditioned_on_full_geometry=True`).
      - `"independent"`: runs a preliminary reduced-dataset geometry fit (`k=1.0`) per fold
        before estimating fold compliance stiffness -> `"full_independent_fold_stiffness"`
        (`stiffness_conditioned_on_full_geometry=False`).

    When a fold lacks usable compliance probes (`estimate_compliance_scale` returns `None`)
    under re-estimation, the fold falls back to unestimated configured stiffness (`k=1.0`) —
    matching what `fit_ellipse_dataset` would produce on that reduced subset rather than
    leaking full-dataset stiffness into the fold — and reports
    `"fold_stiffness_with_missing_probe_folds"` with `folds_missing_stiffness > 0`.
    """
    sweeps = dataset.get("sweeps") or []
    groups = measurement_groups(dataset)
    if len(groups) < MIN_SWEEPS:
        return {
            "uncertainty_mm": None,
            "single_unit_coordinates": [],
            "uncertainty_scope": "insufficient_sweeps",
            "stiffness_conditioned_on_full_geometry": False,
            "fold_stiffness_reestimated": 0,
            "folds_missing_stiffness": 0,
            "num_folds": len(groups),
        }
    anchors_arr = np.asarray(anchors, dtype=float)
    num_anchors = anchors_arr.shape[0]
    swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), num_anchors)
    if physical_model is not None:
        fit_home_offsets = bool(physical_model.fit_home_offsets)
        use_noise_mean = bool(physical_model.use_noise_mean)
        fit_stretch_varpro = bool(physical_model.fit_stretch_varpro)
        varpro_fixed_ripple_period = physical_model.varpro_fixed_ripple_period
        spring_k_multiplier = float(physical_model.spring_k_multiplier)
        sheave_friction_n = float(physical_model.sheave_friction_n)
        home_prior = float(physical_model.home_offset_prior_sigma_mm)
        stiffness_estimated = bool(physical_model.stiffness_estimated)
        compliance_estimator = str(physical_model.compliance_estimator)
        structural_compliance_mm_per_n = physical_model.structural_compliance_mm_per_n
        rope_stiffness_n = physical_model.rope_stiffness_n
        stiffness_provenance = physical_model.stiffness_provenance
    else:
        spring_k_multiplier = 1.0
        sheave_friction_n = 0.0
        home_prior = HOME_OFFSET_PRIOR_SIGMA_MM
        stiffness_estimated = False
        compliance_estimator = "settled"
        structural_compliance_mm_per_n = None
        rope_stiffness_n = None
        stiffness_provenance = None

    independent_geom = isinstance(reestimate_stiffness, str) and reestimate_stiffness.strip().lower() == "independent"
    want_reestimate = bool(reestimate_stiffness) and (
        reestimate_stiffness is True
        or (isinstance(reestimate_stiffness, str) and reestimate_stiffness.strip().lower() in ("given_full_geometry", "independent", "true"))
    )
    offsets_seed = (
        np.asarray(home_offsets_mm, dtype=float)
        if home_offsets_mm is not None and len(home_offsets_mm) == num_anchors
        else np.zeros(num_anchors, dtype=float)
    )
    can_reestimate = bool(want_reestimate and stiffness_estimated and has_compliance_probes(dataset))
    fold_stiffness_reestimated = 0
    folds_missing_stiffness = 0
    estimates = []
    for left_out in groups:
        subset = dict(dataset, sweeps=[s for i, s in enumerate(sweeps) if i not in left_out])
        fold_k = spring_k_multiplier
        fold_c_struct = structural_compliance_mm_per_n
        fold_rope_ea = rope_stiffness_n
        fold_winding_model = None
        if can_reestimate:
            fold_winding_model = PosePhysicalModel() if independent_geom else physical_model
            est_anchors = anchors_arr
            est_offsets = offsets_seed if fit_home_offsets else None
            if independent_geom:
                try:
                    prelim = fit_pose_least_squares(
                        subset, anchors_arr, fit_home_offsets=fit_home_offsets,
                        home_offset_prior_sigma_mm=home_prior,
                        use_noise_mean=use_noise_mean,
                        spring_k_multiplier=1.0,
                    )
                    if prelim["success"] and np.all(np.isfinite(prelim["anchors"])):
                        est_anchors = np.asarray(prelim["anchors"], dtype=float)
                        est_offsets = prelim["home_offsets_mm"] if fit_home_offsets else None
                        fold_winding_model = prelim["physical_model"]
                except (ValueError, np.linalg.LinAlgError):
                    pass
            if (
                structural_compliance_mm_per_n is not None
                or rope_stiffness_n is not None
                or stiffness_provenance == "intrinsic_known"
            ):
                fold_resolved = resolve_measured_stiffness(
                    subset,
                    est_anchors,
                    est_offsets,
                    swivel=swivel,
                    estimator=compliance_estimator,
                    winding_anchors=getattr(fold_winding_model, "winding_anchors", None),
                    stiffness_provenance=stiffness_provenance,
                )
                fk, fc, fea, fest = physical_model_params_from_resolved_stiffness(fold_resolved)
                if fest:
                    fold_k, fold_c_struct, fold_rope_ea = fk, fc, fea
                    fold_stiffness_reestimated += 1
                else:
                    fold_k, fold_c_struct, fold_rope_ea = 1.0, None, None
                    folds_missing_stiffness += 1
            else:
                fold_est = estimate_compliance_scale(
                    subset,
                    est_anchors,
                    est_offsets,
                    swivel=swivel,
                    estimator=compliance_estimator,
                    winding_anchors=getattr(fold_winding_model, "winding_anchors", None),
                )
                if (material_ea_converged(fold_est)
                        and np.isfinite(fold_est.get("spring_k_multiplier", float("nan")))):
                    fold_k, fold_c_struct, fold_rope_ea = float(fold_est["spring_k_multiplier"]), None, None
                    fold_stiffness_reestimated += 1
                else:
                    # Never leak full-dataset stiffness into a fold with no usable compliance probes:
                    # fall back to the unestimated configured model, matching fit_stage.py.
                    fold_k, fold_c_struct, fold_rope_ea = 1.0, None, None
                    folds_missing_stiffness += 1
        try:
            fit = fit_pose_least_squares(
                subset, anchors_arr, fit_home_offsets=fit_home_offsets,
                home_offset_prior_sigma_mm=home_prior,
                use_noise_mean=use_noise_mean,
                fit_stretch_varpro=fit_stretch_varpro,
                varpro_allow_ripple=False,
                varpro_fixed_ripple_period=varpro_fixed_ripple_period,
                spring_k_multiplier=fold_k,
                sheave_friction_n=sheave_friction_n,
                structural_compliance_mm_per_n=fold_c_struct,
                rope_stiffness_n=fold_rope_ea,
                winding_model=fold_winding_model,
            )
        except (ValueError, np.linalg.LinAlgError):
            return {
                "uncertainty_mm": float("inf"),
                "single_unit_coordinates": [],
                "uncertainty_scope": "failed_fold",
                "stiffness_conditioned_on_full_geometry": bool(can_reestimate and not independent_geom),
                "fold_stiffness_reestimated": fold_stiffness_reestimated,
                "folds_missing_stiffness": folds_missing_stiffness,
                "num_folds": len(groups),
            }
        if not fit["success"] or not np.all(np.isfinite(fit["anchors"])):
            return {
                "uncertainty_mm": float("inf"),
                "single_unit_coordinates": [],
                "uncertainty_scope": "failed_fold",
                "stiffness_conditioned_on_full_geometry": bool(can_reestimate and not independent_geom),
                "fold_stiffness_reestimated": fold_stiffness_reestimated,
                "folds_missing_stiffness": folds_missing_stiffness,
                "num_folds": len(groups),
            }
        estimates.append(fit["anchors"])

    ratios = fold_information_ratios(
        dataset,
        anchors_arr,
        groups,
        use_noise_mean=use_noise_mean,
        physical_model=physical_model,
        home_offsets_mm=offsets_seed if fit_home_offsets else None,
    )
    uncertainty_mm, single = jackknife_spread_mm(np.stack(estimates), ratios)
    if not stiffness_estimated:
        scope = "fixed_stiffness"
        conditioned_geom = False
    elif not can_reestimate:
        scope = "conditional_on_full_stiffness"
        conditioned_geom = True
    elif folds_missing_stiffness > 0:
        scope = "fold_stiffness_with_missing_probe_folds"
        conditioned_geom = not independent_geom
    elif independent_geom:
        scope = "full_independent_fold_stiffness"
        conditioned_geom = False
    else:
        scope = "fold_stiffness_given_full_geometry"
        conditioned_geom = True
    return {
        "uncertainty_mm": uncertainty_mm,
        "single_unit_coordinates": single,
        "uncertainty_scope": scope,
        "stiffness_conditioned_on_full_geometry": conditioned_geom,
        "fold_stiffness_reestimated": fold_stiffness_reestimated,
        "folds_missing_stiffness": folds_missing_stiffness,
        "num_folds": len(groups),
    }


def sweep_jackknife(
    dataset: dict,
    anchors,
    *,
    fit_home_offsets: bool = True,
    use_noise_mean: bool = True,
    fit_stretch_varpro: bool = False,
    varpro_fixed_ripple_period: Optional[int] = None,
    physical_model: Optional[PosePhysicalModel] = None,
    home_offsets_mm: Optional[np.ndarray] = None,
    reestimate_stiffness: bool | str = False,
) -> Tuple[Optional[float], List[Tuple[int, int]]]:
    """Largest anchor-coordinate jackknife standard deviation in mm, and single-unit coordinates."""
    details = sweep_jackknife_details(
        dataset,
        anchors,
        fit_home_offsets=fit_home_offsets,
        use_noise_mean=use_noise_mean,
        fit_stretch_varpro=fit_stretch_varpro,
        varpro_fixed_ripple_period=varpro_fixed_ripple_period,
        physical_model=physical_model,
        home_offsets_mm=home_offsets_mm,
        reestimate_stiffness=reestimate_stiffness,
    )
    return details["uncertainty_mm"], details["single_unit_coordinates"]


def jackknife_spread_mm(estimates: np.ndarray, ratios: np.ndarray) -> Tuple[float, List[Tuple[int, int]]]:
    """Classical jackknife std per coordinate, without the one fold that alone lost it.

    `ratios[i]` is fold i's information-implied std over the full data's, per coordinate.
    A coordinate that exactly one fold loses (ratio > SINGLE_UNIT_RATIO) is measured on the
    other folds when at least MIN_SWEEPS remain; it is returned as resting on one unit.
    """
    n = len(estimates)
    def classical(folds):
        return np.sqrt((len(folds) - 1) / len(folds) * np.sum((folds - folds.mean(axis=0)) ** 2, axis=0))
    spread = classical(estimates)
    single = []
    for index in np.ndindex(*estimates.shape[1:]):
        lost = ratios[(slice(None), *index)] > SINGLE_UNIT_RATIO
        if lost.sum() == 1 and n - 1 >= MIN_SWEEPS:
            spread[index] = classical(estimates[(slice(None), *index)][~lost])
            single.append(tuple(int(v) for v in index))
    return float(np.max(spread)), single


def fold_information_ratios(
    dataset: dict,
    anchors,
    groups,
    *,
    use_noise_mean: bool = True,
    physical_model: Optional[PosePhysicalModel] = None,
    home_offsets_mm: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Per fold and anchor coordinate: information-implied std without the unit over with it.

    Uses the fitted physical model (swivel geometry, stretch with stiffness multiplier,
    actual home-offset inclusion and priors) when provided;
    gauge-fixed coordinates get ratio 1.
    """
    from autocal.range_information import point_informations
    from autocal.theoretical_ellipse import anchor_opt_vec_to_matrix, anchors_matrix_to_opt_vec
    anchors = np.asarray(anchors, dtype=float)
    machine, (num_anchors, dimensions) = str(dataset["machine_type"]), anchors.shape
    lengths = dataset_line_lengths(dataset, use_noise_mean=use_noise_mean)
    swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), num_anchors)
    if physical_model is not None:
        include_home_offsets = bool(physical_model.fit_home_offsets)
        home_prior = max(float(physical_model.home_offset_prior_sigma_mm), 1e-6)
        stretch = physical_model.stretch_inputs(dataset)
    else:
        include_home_offsets = True
        home_prior = HOME_OFFSET_PRIOR_SIGMA_MM
        stretch = None
    offsets = (
        np.asarray(home_offsets_mm, dtype=float)
        if home_offsets_mm is not None and len(home_offsets_mm) == num_anchors
        else np.zeros(num_anchors, dtype=float)
    )
    positions, _ = fit_point_positions(anchors, lengths["lengths_mm"], offsets, stretch=stretch, swivel=swivel)
    infos = point_informations(
        anchors,
        lengths["lengths_mm"],
        positions,
        machine_type=machine,
        sigma_mm=1.0,
        swivel=swivel,
        include_home_offsets=include_home_offsets,
    )
    vector = anchors_matrix_to_opt_vec(anchors, machine)
    num_params = int(vector.size)
    num_offsets = (num_anchors - dimensions) if include_home_offsets else 0
    prior = np.zeros(infos.shape[1:])
    if num_offsets > 0:
        prior[num_params:num_params + num_offsets, num_params:num_params + num_offsets] = (
            np.eye(num_offsets) / (home_prior ** 2)
        )
    mapping = np.stack([(anchor_opt_vec_to_matrix(vector + step, machine, num_anchors, dimensions)
                         - anchor_opt_vec_to_matrix(vector - step, machine, num_anchors, dimensions)).ravel() / 2e-3
                        for step in np.eye(num_params) * 1e-3], axis=1)

    def coordinate_std(keep):
        covariance = np.linalg.pinv(infos[keep].sum(axis=0) + prior, rcond=1e-12)[:num_params, :num_params]
        return np.sqrt(np.clip(np.diag(mapping @ covariance @ mapping.T), 0.0, None)).reshape(anchors.shape)

    full = coordinate_std(np.ones(len(positions), dtype=bool))
    fixed = full <= 1e-9
    ratios = []
    for group in groups:
        ratio = coordinate_std(~np.isin(lengths["sweep_index"], list(group))) / np.where(fixed, 1.0, full)
        ratios.append(np.where(fixed, 1.0, ratio))
    return np.stack(ratios)


def plan_anchor_uncertainty_details(
    plan: dict,
    *,
    reestimate_stiffness: bool | str = True,
) -> Dict[str, object]:
    """Jackknife uncertainty and scope details of a fitted plan on its actual selected physical model."""
    model = plan.get("physical_model")
    if isinstance(model, PosePhysicalModel):
        fit_home_offsets = bool(model.fit_home_offsets)
        dataset = plan.get("dataset") if fit_home_offsets else plan.get("dataset_for_estimation")
        if not isinstance(dataset, dict) or plan.get("anchors") is None:
            return {
                "uncertainty_mm": None,
                "single_unit_coordinates": [],
                "uncertainty_scope": "unavailable",
                "stiffness_conditioned_on_full_geometry": False,
                "fold_stiffness_reestimated": 0,
                "folds_missing_stiffness": 0,
                "num_folds": 0,
            }
        return sweep_jackknife_details(
            dataset,
            plan["anchors"],
            physical_model=model,
            home_offsets_mm=plan.get("home_offsets_mm") if fit_home_offsets else None,
            reestimate_stiffness=reestimate_stiffness,
        )
    fit_home_offsets = bool(plan.get("home_offsets_fitted", False))
    dataset = plan.get("dataset") if fit_home_offsets else plan.get("dataset_for_estimation")
    if not isinstance(dataset, dict) or plan.get("anchors") is None:
        return {
            "uncertainty_mm": None,
            "single_unit_coordinates": [],
            "uncertainty_scope": "unavailable",
            "stiffness_conditioned_on_full_geometry": False,
            "fold_stiffness_reestimated": 0,
            "folds_missing_stiffness": 0,
            "num_folds": 0,
        }
    varpro = plan.get("stretch_varpro")
    return sweep_jackknife_details(
        dataset,
        plan["anchors"],
        fit_home_offsets=fit_home_offsets,
        use_noise_mean=bool(plan.get("use_noise_mean", True)),
        fit_stretch_varpro=isinstance(varpro, dict),
        varpro_fixed_ripple_period=(varpro.get("ripple_period") if isinstance(varpro, dict) else None),
        home_offsets_mm=plan.get("home_offsets_mm") if fit_home_offsets else None,
        reestimate_stiffness=False,
    )


def plan_anchor_uncertainty(
    plan: dict,
    *,
    reestimate_stiffness: bool | str = True,
) -> Tuple[Optional[float], List[Tuple[int, int]]]:
    """Jackknife uncertainty of a fitted plan, on the exact selected physical model and lengths."""
    details = plan_anchor_uncertainty_details(plan, reestimate_stiffness=reestimate_stiffness)
    return details["uncertainty_mm"], details["single_unit_coordinates"]


def coordinate_names(coordinates, num_anchors: int) -> List[str]:
    """Readable names such as 'A.z' or 'I.z' for (anchor, axis) pairs."""
    letters = "ABCDI" if num_anchors == 5 else "ABCDEFGH"[:num_anchors]
    return [f"{letters[anchor]}.{'xyz'[axis]}" for anchor, axis in coordinates]


def newest_trusted_index(uncertainties_mm) -> Optional[int]:
    """Index of the newest fit to apply, given each fit's uncertainty in fitting order.

    None (too few sweeps) is acceptable; a failed jackknife (non-finite) never is.
    Returns None when no fit qualifies.
    """
    trusted = trusted_history_mask(uncertainties_mm)
    return next((i for i in reversed(range(len(trusted))) if trusted[i]), None)


def trusted_history_mask(uncertainties_mm):
    """Apply the same divergence limit to every candidate before history selection."""
    finite = [v for v in uncertainties_mm if v is not None and np.isfinite(v)]
    limit = max(DIVERGED_UNCERTAINTY_FLOOR_MM, DIVERGED_UNCERTAINTY_RATIO * min(finite)) if finite else None
    return [v is None or (limit is not None and np.isfinite(v) and v <= limit) for v in uncertainties_mm]


def uncertainty_label(uncertainty_mm: Optional[float]) -> str:
    if uncertainty_mm is None or not np.isfinite(uncertainty_mm):
        return "unknown"
    if uncertainty_mm <= 1.0:
        return "good"
    if uncertainty_mm <= 3.0:
        return "usable"
    return "poor"
