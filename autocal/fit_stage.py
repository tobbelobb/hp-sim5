"""Fit and assess a dataset without selecting or collecting another sweep."""
from __future__ import annotations

from dataclasses import replace

from autocal._autocal_common import *  # noqa: F401,F403
from autocal.compliance import (
    configured_stiffness_provenance,
    has_compliance_probes,
    physical_model_params_from_resolved_stiffness,
    resolve_measured_stiffness,
)
from autocal.slideprinter_2d.filter_pass import estimate_effective_radii_with_spool_model
from autocal.equal_strain import is_equal_strain
from autocal.force_ripple import correct_hp3_force_ripple
from autocal.pose_fit import (
    HOME_OFFSET_PRIOR_SIGMA_MM,
    PosePhysicalModel,
    _at_far_bound,
    dataset_line_lengths,
    dataset_stretch,
    fit_pose_least_squares,
    fit_sheave_friction_from_pairs,
    shift_dataset_home_offsets,
)
from autocal.projection_mode import resolve_projection_mode
from autocal.ellipse_fit import fit_ellipses
from autocal.spool_fit import fit_spools
from autocal.pose_planning import pose_jacobian, sheave_friction_jacobian, with_fixed_estimate_uncertainty
from autocal.swivel_pulley import swivel_geometry_from_m669


def _uses_projected_angles(dataset: dict, collector_args: Sequence[str]) -> bool:
    requested = _arg_has_flag(
        collector_args, "--project-zero-tension", "--projectZeroTension"
    )
    return resolve_projection_mode(dataset, requested=requested) is True


def fit_ellipse_dataset(
    dataset_path: Path,
    *,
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
    residuals_csv: Optional[Path],
    generate_report: bool,
    find_radii: str,
    find_buildup_factor: str,
    base_radii: Optional[List[float]],
    buildup_factor: Optional[float],
    r0_bounds: Optional[Tuple[float, float]],
    b_bounds: Optional[Tuple[float, float]],
    r0_prior_sigma_mm: Optional[float],
    b_prior_sigma: Optional[float],
    spool_outer_iters: int,
    theta0_mode: str,
    line_width: float,
    sigma_floor_mm: Optional[float],
    fd_eps_mm: float,
    regularization: float,
    collector_args: Sequence[str],
    fit_home_offsets: bool = True,
    fit_force_ripple: bool = False,
    fit_stretch_varpro: bool = True,
    compliance_estimator: str = "settled",
    stiffness_provenance: Optional[str] = None,
    ellipse_reference_fit: bool = False,
    filter_schedule: Optional[Sequence[Any]] = None,
    objective_schedule: Optional[Sequence[Any]] = None,
    initial_guess: Optional[np.ndarray] = None,
    initial_radii_mm: Optional[np.ndarray] = None,
    initial_buildup_factor: Optional[np.ndarray] = None,
) -> Dict[str, object]:
    dataset = _load_json(dataset_path)
    remapped_points = _normalize_dataset_point_roles(dataset)
    machine_type = _require_machine_type(dataset, context=str(dataset_path))
    num_anchors = int(dataset.get("num_anchors", 4))
    dimensions = int(dataset.get("dimensions", 3))
    warnings: List[str] = []
    if remapped_points > 0:
        warnings.append(f"point_role_remap_applied:{int(remapped_points)}")
    prefer_zero_tension_angles = _uses_projected_angles(dataset, collector_args)
    if prefer_zero_tension_angles:
        use_noise_mean = False
        if fit_home_offsets:
            warnings.append("home_offsets_skipped_for_projected_data")
        fit_home_offsets = False
    find_radii_mode = _normalize_spool_find_mode(find_radii)
    find_buildup_mode = _normalize_spool_find_mode(find_buildup_factor)
    theta0_mode_norm = _normalize_theta0_mode(theta0_mode)
    search_radii = _spool_mode_enabled(find_radii_mode)
    search_buildup = _spool_mode_enabled(find_buildup_mode)
    profiles = [bool((sweep.get("metadata") or {}).get("sensor_force_profile")) for sweep in dataset["sweeps"]]
    if not prefer_zero_tension_angles and any(profiles) and not all(profiles):
        raise ValueError("Dataset mixes constant-force and profiled sweeps; fit each measurement model separately")
    if is_equal_strain(dataset) and (search_radii or search_buildup):
        raise ValueError("Spool fitting on profiled sweeps is not supported; use a constant-force dataset")
    if fit_home_offsets and (search_radii or search_buildup):
        raise ValueError("Home-offset and spool fitting are not jointly supported")
    if r0_bounds is not None and not _spool_mode_enabled(find_radii_mode):
        warnings.append("r0_bounds_ignored_without_find_radii")
    if r0_prior_sigma_mm is not None and not _spool_mode_enabled(find_radii_mode):
        warnings.append("r0_prior_sigma_mm_ignored_without_find_radii")
    if b_bounds is not None and not _spool_mode_enabled(find_buildup_mode):
        warnings.append("b_bounds_ignored_without_find_buildup_factor")
    if b_prior_sigma is not None and not _spool_mode_enabled(find_buildup_mode):
        warnings.append("b_prior_sigma_ignored_without_find_buildup_factor")

    # Hangprinter anchors come from the point fit: it uses every range, the force-aware
    # stretch model and per-point outlier rejection, and accepts any poses. The ellipse
    # reference fit (ellipse_fit.py) can replace it for fixed-line circle sweeps; both
    # share the point model's information and cost. Spool searches and retired
    # projected-angle datasets keep the legacy ellipse calibration.
    point_model = (
        machine_type.startswith("hangprinter_") or machine_type == "cubecorners"
    ) and not prefer_zero_tension_angles

    est_buildup = _resolve_buildup_factor_seed(
        dataset,
        buildup_factor_override=buildup_factor,
    )

    def _resolve_anchor_seed(base_radii_for_seed: Optional[List[float]]) -> np.ndarray:
        if initial_guess is not None:
            try:
                guess = np.asarray(initial_guess, dtype=float)
            except (TypeError, ValueError):
                guess = np.zeros((0, 0), dtype=float)
            if (
                guess.ndim == 2
                and guess.shape == (int(num_anchors), int(dimensions))
                and np.all(np.isfinite(guess))
            ):
                return guess
        return build_anchor_initial_guess(
            dataset,
            machine_type=str(machine_type),
            base_radii_mm=base_radii_for_seed,
        )

    def _resolve_spool_seed(
        values: Optional[np.ndarray],
        *,
        positive: bool = False,
    ) -> Optional[np.ndarray]:
        if values is None:
            return None
        try:
            arr = np.asarray(values, dtype=float).reshape(-1)
        except (TypeError, ValueError):
            return None
        if arr.size == 1 and int(num_anchors) > 1:
            arr = np.full(int(num_anchors), float(arr[0]), dtype=float)
        if arr.size != int(num_anchors) or not np.all(np.isfinite(arr)):
            return None
        if positive and np.any(arr <= 0.0):
            return None
        return arr

    length_model: Optional[Dict[str, object]] = None
    spool_params: Optional[SpoolModelParams] = None
    home_offsets_mm = np.zeros(int(num_anchors))
    force_ripple = None
    stretch_varpro = None
    measured_stiffness: Optional[Dict[str, object]] = None
    accepted_resolved_stiffness: Optional[Dict[str, object]] = None
    spring_k_multiplier = 1.0
    structural_compliance_override: Optional[Tuple[float, ...]] = None
    rope_stiffness_override: Optional[float] = None
    stiffness_estimated = False
    resolved_provenance = (
        str(stiffness_provenance).strip().lower()
        if isinstance(stiffness_provenance, str) and stiffness_provenance.strip()
        else configured_stiffness_provenance(dataset)
    )
    sheave_friction = None
    sheave_friction_n = 0.0
    offset_fit: Optional[Dict[str, object]] = None
    swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), int(num_anchors))
    dataset_for_estimation = dataset
    sweep_configs_for_info = dataset_sweep_configs(dataset)
    _annotate_dataset_noise_model(
        dataset,
        line_width_mm=float(line_width),
        sigma_floor_mm=sigma_floor_mm,
        find_radii_mode=find_radii_mode,
        find_buildup_mode=find_buildup_mode,
        project_zero_tension=bool(prefer_zero_tension_angles),
    )

    if search_radii or search_buildup or prefer_zero_tension_angles:
        validate_dataset_has_raw_angles(
            dataset,
            prefer_zero_tension_angles=bool(prefer_zero_tension_angles),
        )

    if search_radii or search_buildup:
        lm_params = _resolve_length_model_base_params(
            dataset,
            num_anchors=int(num_anchors),
            base_radii_override=base_radii,
        )
        base_radii_mm = np.asarray(lm_params["base_radii_mm"], dtype=float)
        spool_to_motor_gearing_factor = np.asarray(
            lm_params["spool_to_motor_gearing_factor"], dtype=float
        )
        mechanical_advantage = np.asarray(lm_params["mechanical_advantage"], dtype=float)
        lines_per_spool = np.asarray(lm_params["lines_per_spool"], dtype=float)
        modeled_buildup = _default_modeled_buildup_values(
            num_anchors=int(num_anchors),
            find_buildup_factor_mode=find_buildup_mode,
            buildup_factor=est_buildup,
        )
        anchor_initial_guess = _resolve_anchor_seed(base_radii_mm.tolist())
        initial_radii_seed = _resolve_spool_seed(initial_radii_mm, positive=True)
        initial_buildup_seed = _resolve_spool_seed(initial_buildup_factor)

        if machine_type.startswith("hangprinter_"):
            spool = fit_spools(
                dataset, anchor_initial_guess, fit_radii=find_radii_mode, fit_buildup=find_buildup_mode,
                base_radii_mm=base_radii_mm, buildup_factor=modeled_buildup,
                gearing=spool_to_motor_gearing_factor, mechanical_advantage=mechanical_advantage,
                lines_per_spool=lines_per_spool,
                radius_bounds=(_resolve_r0_bounds(base_radii_mm, find_radii_mode=find_radii_mode, r0_bounds=r0_bounds)
                               if search_radii else (np.zeros(0), np.zeros(0))),
                buildup_bounds=_resolve_b_bounds(modeled_buildup, find_buildup_mode=find_buildup_mode, b_bounds=b_bounds),
                radius_prior_sigma_mm=r0_prior_sigma_mm, buildup_prior_sigma=b_prior_sigma,
                initial_radii_mm=initial_radii_seed, initial_buildup_factor=initial_buildup_seed, use_noise_mean=bool(use_noise_mean),
            )
            if not spool["success"]:
                raise ValueError("Spool point fit did not converge: " + spool["message"])
            spool_params, dataset_for_estimation = spool["spool_params"], spool["dataset"]
            effective_radii_mm, fitted_buildup = spool["radii_mm"], spool["buildup_factor"]
            radii_fit = {"method": "point_fit", "rejected_points": int(len(spool["rejected_points"]))}
            k_summary = float(np.median(fitted_buildup))
            sweep_configs_for_info = sweep_configs_with_modeled_lengths(sweep_configs_for_info, spool_params)
            primary_pose_fit = primary_fit = spool
            cal = {"anchors": spool["anchors"], "cost": 0., "details": {}}
        else:
            # Legacy 2D slideprinter autocal: the ellipse spool pipeline.
            seed_restarts = max(1, min(2, int(solve_restarts)))
            seed_iterations = max(60, min(200, int(solve_iterations)))
            seed_cal = calibrate_elliptical(
                dataset,
                output_path=None,
                num_restarts=int(seed_restarts),
                max_iterations=int(seed_iterations),
                method=str(solve_optimizer),
                verbose=False,
                use_parallel=False,
                pointwise_residual_mode=str(pointwise_residual_mode),
                robust_debug=False,
                pointwise_filtering=bool(pointwise_filtering),
                pointwise_global_mad=bool(pointwise_global_mad),
                sweep_wise_filtering=bool(sweep_wise_filtering),
                sweep_metric=str(sweep_metric),
                use_noise_mean=bool(use_noise_mean),
                sigma_source=str(sigma_source),
                generate_report=False,
                residuals_csv=None,
                initial_guess=anchor_initial_guess,
            )
            seed_anchors = np.asarray(seed_cal["anchors"], dtype=float)
            effective_radii_mm, _fit_anchors, spool_params, dataset_for_estimation, radii_fit = (
                estimate_effective_radii_with_spool_model(
                    dataset,
                    seed_anchors,
                    find_radii_mode=find_radii_mode,
                    find_buildup_mode=find_buildup_mode,
                    base_radii_mm=base_radii_mm,
                    modeled_buildup_factor=modeled_buildup,
                    spool_to_motor_gearing_factor=spool_to_motor_gearing_factor,
                    mechanical_advantage=mechanical_advantage,
                    lines_per_spool=lines_per_spool,
                    r0_bounds=r0_bounds,
                    b_bounds=b_bounds,
                    r0_prior_sigma_mm=r0_prior_sigma_mm,
                    b_prior_sigma=b_prior_sigma,
                    spool_outer_iters=int(spool_outer_iters),
                    theta0_mode=theta0_mode_norm,
                    solve_restarts=int(solve_restarts),
                    solve_iterations=int(solve_iterations),
                    solve_optimizer=str(solve_optimizer),
                    pointwise_residual_mode=str(pointwise_residual_mode),
                    pointwise_filtering=bool(pointwise_filtering),
                    pointwise_global_mad=bool(pointwise_global_mad),
                    sweep_wise_filtering=bool(sweep_wise_filtering),
                    sweep_metric=str(sweep_metric),
                    use_noise_mean=bool(use_noise_mean),
                    sigma_source=str(sigma_source),
                    robust_debug=bool(robust_debug),
                    prefer_zero_tension_angles=bool(prefer_zero_tension_angles),
                    filter_schedule=_parse_filter_schedule(filter_schedule, label="filter_schedule"),
                    objective_schedule=_parse_objective_schedule(
                        objective_schedule,
                        label="objective_schedule",
                    ),
                    initial_radii_mm=initial_radii_seed,
                    initial_buildup_factor=initial_buildup_seed,
                )
            )
            _ = _fit_anchors
            fitted_buildup = np.asarray(
                radii_fit.get("best_modeled_buildup_factor", modeled_buildup.tolist()),
                dtype=float,
            ).reshape(-1)
            if fitted_buildup.size != int(num_anchors):
                fitted_buildup = np.asarray(modeled_buildup, dtype=float).reshape(-1)
            k_summary = float(np.median(fitted_buildup)) if fitted_buildup.size else float(est_buildup)
            sweep_configs_for_info = sweep_configs_with_modeled_lengths(
                sweep_configs_for_info,
                spool_params,
            )
            final_filter_schedule_cal = (
                radii_fit.get("filter_schedule_final_calibration")
                if isinstance(radii_fit, dict)
                else None
            )
            if isinstance(final_filter_schedule_cal, dict):
                cal = final_filter_schedule_cal
            else:
                cal = calibrate_elliptical(
                    dataset_for_estimation,
                    output_path=None,
                    num_restarts=int(solve_restarts),
                    max_iterations=int(solve_iterations),
                    method=str(solve_optimizer),
                    verbose=False,
                    use_parallel=False,
                    pointwise_residual_mode=str(pointwise_residual_mode),
                    robust_debug=bool(robust_debug),
                    pointwise_filtering=bool(pointwise_filtering),
                    pointwise_global_mad=bool(pointwise_global_mad),
                    sweep_wise_filtering=bool(sweep_wise_filtering),
                    sweep_metric=str(sweep_metric),
                    use_noise_mean=bool(use_noise_mean),
                    sigma_source=str(sigma_source),
                    generate_report=bool(generate_report),
                    residuals_csv=residuals_csv,
                    report_base_path=dataset_path,
                    initial_guess=seed_anchors,
                )

        length_model = {
            "coord_planning": "L_base_mm",
            "coord_estimation": "L_model_mm",
            "find_radii_mode": str(find_radii_mode),
            "find_buildup_factor_mode": str(find_buildup_mode),
            "find_radii": _spool_mode_enabled(find_radii_mode),
            "find_buildup_factor": _spool_mode_enabled(find_buildup_mode),
            "buildup_factor_k": float(k_summary),
            "base_radii_mm": [float(v) for v in base_radii_mm.tolist()],
            "effective_radii_mm": [float(v) for v in np.asarray(effective_radii_mm, dtype=float).tolist()],
            "modeled_radii_mm": [float(v) for v in np.asarray(effective_radii_mm, dtype=float).tolist()],
            "modeled_buildup_factor": [float(v) for v in np.asarray(fitted_buildup, dtype=float).tolist()],
            "spool_to_motor_gearing_factor": [
                float(v) for v in np.asarray(spool_to_motor_gearing_factor, dtype=float).tolist()
            ],
            "mechanical_advantage": [float(v) for v in np.asarray(mechanical_advantage, dtype=float).tolist()],
            "lines_per_spool": [float(v) for v in np.asarray(lines_per_spool, dtype=float).tolist()],
            "r0_bounds_mm": (
                [float(r0_bounds[0]), float(r0_bounds[1])]
                if isinstance(r0_bounds, tuple)
                else None
            ),
            "r0_prior_sigma_mm": (
                float(r0_prior_sigma_mm)
                if isinstance(r0_prior_sigma_mm, (int, float)) and np.isfinite(r0_prior_sigma_mm)
                else None
            ),
            "b_bounds": (
                [float(b_bounds[0]), float(b_bounds[1])]
                if isinstance(b_bounds, tuple)
                else None
            ),
            "b_prior_sigma": (
                float(b_prior_sigma)
                if isinstance(b_prior_sigma, (int, float)) and np.isfinite(b_prior_sigma)
                else None
            ),
            "spool_outer_iters": int(spool_outer_iters),
            "filter_schedule": [
                str(v) for v in _parse_filter_schedule(filter_schedule, label="filter_schedule")
            ],
            "objective_schedule": [
                int(v)
                for v in _parse_objective_schedule(
                    objective_schedule,
                    label="objective_schedule",
                )
            ],
            "theta0_mode": theta0_mode_norm,
            "radii_fit": radii_fit,
            "spool_fit": radii_fit,
        }
    else:
        anchor_initial_guess = _resolve_anchor_seed(None)
        if fit_home_offsets:
            has_probes = bool(point_model and has_compliance_probes(dataset))
            want_varpro = bool(fit_stretch_varpro and point_model and not ellipse_reference_fit)
            offset_fit = fit_pose_least_squares(
                dataset,
                anchor_initial_guess,
                fit_home_offsets=True,
                home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
                use_noise_mean=bool(use_noise_mean),
                fit_stretch_varpro=bool(want_varpro and not has_probes),
            )
            if not offset_fit["success"]:
                raise ValueError("Home-offset fit did not converge: " + str(offset_fit["message"]))
            if has_probes:
                probe_resolved = resolve_measured_stiffness(
                    dataset, offset_fit["anchors"], offset_fit["home_offsets_mm"],
                    swivel=swivel, estimator=compliance_estimator,
                    stiffness_provenance=resolved_provenance,
                )
                (
                    spring_k_multiplier,
                    structural_compliance_override,
                    rope_stiffness_override,
                    stiffness_estimated,
                ) = physical_model_params_from_resolved_stiffness(probe_resolved)
                accepted_resolved_stiffness = probe_resolved
            # Matched pairs (--matched-pairs) identify sheave friction; without them it stays 0.
            # Without home offsets, the point-fit branch below fits it instead.
            sheave_friction = fit_sheave_friction_from_pairs(
                dataset, offset_fit["anchors"], offset_fit["home_offsets_mm"],
                spring_k_multiplier=spring_k_multiplier,
                use_noise_mean=bool(use_noise_mean),
                structural_compliance_mm_per_n=structural_compliance_override,
                rope_stiffness_n=rope_stiffness_override,
            )
            if sheave_friction is not None:
                sheave_friction_n = sheave_friction["sheave_friction_n"]
            needs_offset_refit = bool(
                (has_probes and (
                    want_varpro
                    or abs(spring_k_multiplier - 1.0) > 1e-4
                    or structural_compliance_override is not None
                    or rope_stiffness_override is not None
                ))
                or sheave_friction_n
            )
            if needs_offset_refit:
                refit = fit_pose_least_squares(
                    dataset,
                    offset_fit["anchors"],
                    fit_home_offsets=True,
                    home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
                    use_noise_mean=bool(use_noise_mean),
                    fit_stretch_varpro=want_varpro,
                    spring_k_multiplier=spring_k_multiplier,
                    sheave_friction_n=sheave_friction_n,
                    structural_compliance_mm_per_n=structural_compliance_override,
                    rope_stiffness_n=rope_stiffness_override,
                )
                if not refit["success"]:
                    raise ValueError("Corrected home-offset refit did not converge: " + str(refit["message"]))
                offset_fit = refit
            home_offsets_mm = offset_fit["home_offsets_mm"]
            stretch_varpro = offset_fit.get("varpro")
            dataset_for_estimation = shift_dataset_home_offsets(dataset, home_offsets_mm)
        sweep_configs_for_info = dataset_sweep_configs(dataset_for_estimation)
        if point_model:
            if fit_home_offsets and stretch_varpro is not None:
                primary_pose_fit = offset_fit
            else:
                primary_pose_fit = fit_pose_least_squares(
                    dataset_for_estimation,
                    offset_fit["anchors"] if fit_home_offsets else anchor_initial_guess,
                    fit_home_offsets=False,
                    home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
                    use_noise_mean=bool(use_noise_mean),
                    fit_stretch_varpro=bool(fit_stretch_varpro and not ellipse_reference_fit),
                    spring_k_multiplier=spring_k_multiplier,
                    sheave_friction_n=sheave_friction_n,
                    structural_compliance_mm_per_n=structural_compliance_override,
                    rope_stiffness_n=rope_stiffness_override,
                )
                if not primary_pose_fit["success"]:
                    raise ValueError("Point fit did not converge: " + primary_pose_fit["message"])
                if not fit_home_offsets:
                    probe_resolved = (
                        resolve_measured_stiffness(
                            dataset, primary_pose_fit["anchors"], home_offsets_mm,
                            swivel=swivel, estimator=compliance_estimator,
                            stiffness_provenance=resolved_provenance,
                        )
                        if has_compliance_probes(dataset)
                        else None
                    )
                    (
                        spring_k_multiplier,
                        structural_compliance_override,
                        rope_stiffness_override,
                        stiffness_estimated,
                    ) = physical_model_params_from_resolved_stiffness(probe_resolved)
                    accepted_resolved_stiffness = probe_resolved
                    sheave_friction = fit_sheave_friction_from_pairs(
                        dataset_for_estimation, primary_pose_fit["anchors"], home_offsets_mm,
                        spring_k_multiplier=spring_k_multiplier,
                        use_noise_mean=bool(use_noise_mean),
                        structural_compliance_mm_per_n=structural_compliance_override,
                        rope_stiffness_n=rope_stiffness_override,
                    )
                    if sheave_friction is not None:
                        sheave_friction_n = sheave_friction["sheave_friction_n"]
                    needs_point_refit = bool(
                        abs(spring_k_multiplier - 1.0) > 1e-4
                        or structural_compliance_override is not None
                        or rope_stiffness_override is not None
                        or sheave_friction_n
                    )
                    if needs_point_refit:
                        refit = fit_pose_least_squares(
                            dataset_for_estimation,
                            primary_pose_fit["anchors"],
                            fit_home_offsets=False,
                            home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
                            use_noise_mean=bool(use_noise_mean),
                            fit_stretch_varpro=bool(fit_stretch_varpro and not ellipse_reference_fit),
                            spring_k_multiplier=spring_k_multiplier,
                            sheave_friction_n=sheave_friction_n,
                            structural_compliance_mm_per_n=structural_compliance_override,
                            rope_stiffness_n=rope_stiffness_override,
                        )
                        if not refit["success"]:
                            raise ValueError("Corrected point refit did not converge: " + str(refit["message"]))
                        primary_pose_fit = refit
                if primary_pose_fit.get("varpro") is not None:
                    stretch_varpro = primary_pose_fit["varpro"]
            if (fit_force_ripple and fit_home_offsets and not ellipse_reference_fit
                    and not offset_fit.get("home_offsets_skipped")):
                correction = _refit_force_ripple(dataset, primary_pose_fit, home_offsets_mm, bool(use_noise_mean))
                if correction is not None:
                    primary_pose_fit, dataset_for_estimation, home_offsets_mm, force_ripple = correction
                    sweep_configs_for_info = dataset_sweep_configs(dataset_for_estimation)
            primary_fit = primary_pose_fit
            if ellipse_reference_fit:
                primary_fit = fit_ellipses(dataset_for_estimation, primary_pose_fit["anchors"], use_noise_mean=bool(use_noise_mean))
            cal = {"anchors": primary_fit["anchors"], "cost": 0., "details": {}}
        else:
            cal = calibrate_elliptical(
                dataset_for_estimation,
                output_path=None,
                num_restarts=int(solve_restarts),
                max_iterations=int(solve_iterations),
                method=str(solve_optimizer),
                verbose=False,
                use_parallel=False,
                pointwise_residual_mode=str(pointwise_residual_mode),
                robust_debug=bool(robust_debug),
                pointwise_filtering=bool(pointwise_filtering),
                pointwise_global_mad=bool(pointwise_global_mad),
                sweep_wise_filtering=bool(sweep_wise_filtering),
                sweep_metric=str(sweep_metric),
                use_noise_mean=bool(use_noise_mean),
                sigma_source=str(sigma_source),
                generate_report=bool(generate_report),
                residuals_csv=residuals_csv,
                initial_guess=anchor_initial_guess,
            )

    anchors = np.asarray(cal["anchors"], dtype=float)
    cost = float(cal.get("cost", float("nan")))
    measured_stiffness = resolve_measured_stiffness(
        dataset, anchors, home_offsets_mm, varpro=stretch_varpro, swivel=swivel,
        estimator=compliance_estimator, stiffness_provenance=resolved_provenance,
    )

    def _model_params_differ(
        k1: float, c1: Optional[Tuple[float, ...]], ea1: Optional[float],
        k2: float, c2: Optional[Tuple[float, ...]], ea2: Optional[float],
    ) -> bool:
        if abs(float(k1) - float(k2)) > 1e-4:
            return True
        if (c1 is None) != (c2 is None):
            return True
        if c1 is not None and c2 is not None:
            if len(c1) != len(c2) or any(abs(a - b) > 1e-5 for a, b in zip(c1, c2)):
                return True
        if (ea1 is None) != (ea2 is None):
            return True
        if ea1 is not None and ea2 is not None:
            if abs(float(ea1) - float(ea2)) > max(1.0, 1e-3 * abs(float(ea2))):
                return True
        return False

    # Corrective refit whenever the final resolved L1/L3 model differs from the model used
    # during anchor fitting, ensuring fitted geometry, covariance, planning, and export agree.
    if point_model and not (search_radii or search_buildup):
        final_k, final_c, final_ea, final_est = physical_model_params_from_resolved_stiffness(measured_stiffness)
        if _model_params_differ(
            spring_k_multiplier, structural_compliance_override, rope_stiffness_override,
            final_k, final_c, final_ea,
        ):
            refit_dataset = dataset if fit_home_offsets else dataset_for_estimation
            cand_sheave_friction = fit_sheave_friction_from_pairs(
                refit_dataset, anchors, home_offsets_mm,
                spring_k_multiplier=final_k,
                use_noise_mean=bool(use_noise_mean),
                structural_compliance_mm_per_n=final_c,
                rope_stiffness_n=final_ea,
            )
            cand_sheave_friction_n = cand_sheave_friction["sheave_friction_n"] if cand_sheave_friction is not None else 0.0
            final_refit = fit_pose_least_squares(
                refit_dataset,
                anchors,
                fit_home_offsets=bool(fit_home_offsets),
                home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
                use_noise_mean=bool(use_noise_mean),
                fit_stretch_varpro=bool(fit_stretch_varpro and not ellipse_reference_fit),
                spring_k_multiplier=final_k,
                sheave_friction_n=cand_sheave_friction_n,
                structural_compliance_mm_per_n=final_c,
                rope_stiffness_n=final_ea,
            )
            if final_refit["success"]:
                spring_k_multiplier = final_k
                structural_compliance_override = final_c
                rope_stiffness_override = final_ea
                stiffness_estimated = final_est
                sheave_friction = cand_sheave_friction
                sheave_friction_n = cand_sheave_friction_n
                if fit_home_offsets:
                    offset_fit = final_refit
                    home_offsets_mm = final_refit["home_offsets_mm"]
                    dataset_for_estimation = shift_dataset_home_offsets(dataset, home_offsets_mm)
                    sweep_configs_for_info = dataset_sweep_configs(dataset_for_estimation)
                primary_pose_fit = final_refit
                stretch_varpro = final_refit.get("varpro")
                primary_fit = (
                    fit_ellipses(dataset_for_estimation, primary_pose_fit["anchors"], use_noise_mean=bool(use_noise_mean))
                    if ellipse_reference_fit
                    else primary_pose_fit
                )
                cal = {"anchors": primary_fit["anchors"], "cost": 0.0, "details": {}}
                anchors = np.asarray(cal["anchors"], dtype=float)
            else:
                # Atomically preserve the previously accepted geometry and physical model;
                # never export newly identified L1/L3 parameters that failed refitting.
                warnings.append("corrective_refit_failed")
                prev_k, prev_c, prev_ea, _ = physical_model_params_from_resolved_stiffness(accepted_resolved_stiffness)
                if (
                    isinstance(accepted_resolved_stiffness, dict)
                    and not _model_params_differ(
                        spring_k_multiplier, structural_compliance_override, rope_stiffness_override,
                        prev_k, prev_c, prev_ea,
                    )
                ):
                    measured_stiffness = {
                        **accepted_resolved_stiffness,
                        "corrective_refit_failed": True,
                        "rejected_candidate_stiffness": measured_stiffness,
                    }
                elif isinstance(measured_stiffness, dict):
                    measured_stiffness = {
                        **measured_stiffness,
                        "export_m666_s": False,
                        "export_m666_1_c": False,
                        "export_blocked_reason": "corrective_refit_failed",
                        "corrective_refit_failed": True,
                    }
    elif isinstance(measured_stiffness, dict) and (
        bool(measured_stiffness.get("export_m666_s")) or bool(measured_stiffness.get("export_m666_1_c"))
    ):
        # Spool-fitting and non-point-model workflows do not refit geometry with newly identified
        # L1/L3 parameters, so keep those parameters diagnostic-only until jointly supported.
        block_reason = (
            "spool_fit_l1_l3_diagnostic_only"
            if (search_radii or search_buildup)
            else "non_point_model_l1_l3_diagnostic_only"
        )
        measured_stiffness = {
            **measured_stiffness,
            "export_m666_s": False,
            "export_m666_1_c": False,
            "export_blocked_reason": block_reason,
        }

    # Beside an ellipse fit, the point fit sees the same lengths, so the two answers
    # can always be compared.
    if point_model:
        pose_fit = primary_pose_fit
    else:
        pose_fit = fit_pose_least_squares(
            dataset_for_estimation,
            _resolve_anchor_seed(None),
            fit_home_offsets=False,
            home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
            use_noise_mean=bool(use_noise_mean),
            extra_initial_anchors=[anchors],
            spring_k_multiplier=spring_k_multiplier,
            structural_compliance_mm_per_n=structural_compliance_override,
            rope_stiffness_n=rope_stiffness_override,
        )
    raw_model = pose_fit.get("physical_model")
    offset_model = offset_fit.get("physical_model") if isinstance(offset_fit, dict) else None
    home_offsets_fitted_actual = bool(
        isinstance(offset_model, PosePhysicalModel) and offset_model.fit_home_offsets
    ) if offset_fit is not None else False
    if isinstance(raw_model, PosePhysicalModel):
        # Preserve the fitter's actual selected model decisions (never overwrite a skipped
        # home-offset decision from requested CLI flags).
        # When primary_pose_fit ran on shifted lengths after offset_fit fitted home offsets,
        # carry offset_fit's accepted fit_home_offsets decision forward.
        effective_home_offsets = (
            bool(raw_model.fit_home_offsets)
            if pose_fit is offset_fit
            else bool(raw_model.fit_home_offsets or home_offsets_fitted_actual)
        )
        physical_model = replace(
            raw_model,
            fit_home_offsets=effective_home_offsets,
            stiffness_estimated=bool(stiffness_estimated),
            compliance_estimator=str(compliance_estimator),
            structural_compliance_mm_per_n=structural_compliance_override,
            rope_stiffness_n=rope_stiffness_override,
            stiffness_provenance=resolved_provenance,
        )
    else:
        physical_model = PosePhysicalModel(
            spring_k_multiplier=float(spring_k_multiplier),
            fit_home_offsets=home_offsets_fitted_actual,
            use_noise_mean=bool(use_noise_mean),
            fit_stretch_varpro=isinstance(stretch_varpro, dict),
            varpro_fixed_ripple_period=(
                stretch_varpro.get("ripple_period") if isinstance(stretch_varpro, dict) else None
            ),
            stiffness_estimated=bool(stiffness_estimated),
            compliance_estimator=str(compliance_estimator),
            structural_compliance_mm_per_n=structural_compliance_override,
            rope_stiffness_n=rope_stiffness_override,
            stiffness_provenance=resolved_provenance,
        )
    if point_model:
        lengths = dataset_line_lengths(dataset_for_estimation, use_noise_mean=bool(use_noise_mean))["lengths_mm"]
        sigma = float(primary_fit["robust_scale_mm"])
        base_stretch = dataset_stretch(
            dataset_for_estimation,
            spring_k_multiplier=physical_model.spring_k_multiplier,
            sheave_friction_n=physical_model.sheave_friction_n,
            structural_compliance_mm_per_n=physical_model.structural_compliance_mm_per_n,
            rope_stiffness_n=physical_model.rope_stiffness_n,
        )
        home_offsets_active = bool(physical_model.fit_home_offsets)
        jacobian = pose_jacobian(anchors, lengths, machine_type=machine_type, stretch=base_stretch, swivel=swivel)
        offsets = num_anchors - dimensions
        home_prior = max(float(physical_model.home_offset_prior_sigma_mm), 1e-6)
        if not home_offsets_active:
            jacobian = jacobian[:, :-offsets]
        info_joint = jacobian.T @ jacobian / sigma**2
        if home_offsets_active:
            info_joint[-offsets:, -offsets:] += np.eye(offsets) / (home_prior ** 2)
        if sheave_friction is not None:
            # The anchors were fitted at Delta from the matched pairs; carry its error into theirs.
            coupling = jacobian.T @ sheave_friction_jacobian(anchors, lengths, stretch=base_stretch,
                                                             swivel=swivel) / sigma**2
            info_joint = with_fixed_estimate_uncertainty(info_joint, coupling, sheave_friction["std_n"] ** 2)
        info_obs = info_joint
        total_params = int(info_obs.shape[0])
        observations = int(np.isfinite(lengths).sum())
        residual_dof = observations - dimensions * len(lengths)
        cost_raw = float(primary_fit["rms_mm"]**2 * len(lengths) / residual_dof)
        cost = cost_raw / sigma**2
        cal["cost"] = cost
        cal["details"]["noise_metrics"] = {
            "J": cost, "chi2_red": cost * residual_dof / max(1, residual_dof - total_params),
            "residual_dof": residual_dof,
            "n_obs": observations, "params": total_params,
            "norm_mode": "sigma", "noise_normalized": True, "sigma_model_mm": sigma,
        }
    else:
        cost_raw = float(
            _evaluate_cost_at_anchors(
                dataset_for_estimation,
                anchors,
                pointwise_residual_mode=str(pointwise_residual_mode),
                pointwise_filtering=bool(pointwise_filtering),
                pointwise_global_mad=bool(pointwise_global_mad),
                sweep_wise_filtering=bool(sweep_wise_filtering),
                sweep_metric=str(sweep_metric),
                use_noise_mean=bool(use_noise_mean),
                noise_normalized=False,
                sigma_source=str(sigma_source),
            )
        )

        l2_scale = l2_scale_for_machine(machine_type, num_anchors, dimensions)
        info_obs = total_information_matrix(
            anchors,
            sweep_configs_for_info,
            machine_type=machine_type,
            num_anchors=num_anchors,
            dimensions=dimensions,
            l2_scale=l2_scale,
            fd_eps_mm=float(fd_eps_mm),
        )
    cov = _estimate_anchor_covariance(info_obs, regularization=float(regularization))
    noise_metrics = None
    if isinstance(cal, dict):
        details = cal.get("details")
        if isinstance(details, dict):
            nm = details.get("noise_metrics")
            if isinstance(nm, dict):
                noise_metrics = nm
    if isinstance(noise_metrics, dict) and bool(search_radii or search_buildup) and not point_model:
        cost_fn = _build_ellipse_cost_function(
            dataset_for_estimation,
            pointwise_residual_mode=str(pointwise_residual_mode),
            pointwise_filtering=bool(pointwise_filtering),
            pointwise_global_mad=bool(pointwise_global_mad),
            sweep_wise_filtering=bool(sweep_wise_filtering),
            sweep_metric=str(sweep_metric),
            use_noise_mean=bool(use_noise_mean),
            noise_normalized=True,
            sigma_source=str(sigma_source),
        )
        rows = cost_fn.pointwise_residual_rows(np.asarray(anchors, dtype=float).ravel())
        sigma_model_mm = noise_metrics.get("sigma_model_mm")
        if _float_or_none(sigma_model_mm) is None:
            sigma_model_mm = noise_metrics.get("sigma_used_mm")
        rescored = _compute_tau_mad_rescore_from_rows(
            rows,
            cost_noise_normalized_old=cost,
            chi2_red_old=noise_metrics.get("chi2_red"),
            sigma_model_mm=sigma_model_mm,
            params_count=noise_metrics.get("params"),
        )
        noise_metrics = {**noise_metrics, **rescored}
        if isinstance(cal, dict):
            details = cal.get("details")
            if not isinstance(details, dict):
                details = {}
                cal["details"] = details
            details["noise_metrics"] = noise_metrics
    cov_scaled, cov_scale, cov_scale_label = _scale_covariance(cov, noise_metrics)
    ci = _confidence_intervals(cov_scaled)
    workspace_diag = _workspace_diag_mm(
        dataset,
        anchors,
        machine_type=machine_type,
        num_anchors=num_anchors,
        dimensions=dimensions,
    )
    rank = None
    rank_deficient = False
    if info_obs.ndim == 2 and info_obs.shape[0] == info_obs.shape[1]:
        rank = int(np.linalg.matrix_rank(info_obs))
        rank_deficient = rank < info_obs.shape[0]
    cov_scaled_std = _covariance_diag_std(cov_scaled)
    if cov_scaled_std is None or not np.all(np.isfinite(cov_scaled_std)):
        warnings.append("covariance_nonfinite")

    return {
        "sweep_configs_for_info": sweep_configs_for_info,
        "information_settings": {
            "fd_eps_mm": float(fd_eps_mm), "regularization": float(regularization),
        },
        "collection_settings": {
            "find_radii_mode": find_radii_mode, "find_buildup_mode": find_buildup_mode,
            "base_radii": base_radii, "buildup_factor": buildup_factor,
        },
        "dataset": dataset,
        "machine_type": machine_type,
        "num_anchors": num_anchors,
        "dimensions": dimensions,
        "calibration": cal,
        "anchors": anchors,
        "cost": cost,
        "cost_raw": cost_raw,
        "cost_noise_normalized": cost,
        "info": info_obs,
        "covariance": cov,
        "covariance_scaled": cov_scaled,
        "covariance_scale": cov_scale,
        "covariance_scale_label": cov_scale_label,
        "confidence_intervals": ci,
        "workspace_diag_mm": workspace_diag,
        "info_rank": rank,
        "info_rank_deficient": rank_deficient,
        "warnings": warnings,
        "length_model": length_model,
        "spool_model_params": spool_params,
        "line_width_mm": float(line_width),
        "sigma_floor_mm": (None if sigma_floor_mm is None else float(sigma_floor_mm)),
        "dataset_for_estimation": dataset_for_estimation,
        "pose_fit": pose_fit,
        "fit_model": ("point" if point_model and (search_radii or search_buildup or not ellipse_reference_fit)
                      else "ellipse"),
        "home_offsets_mm": home_offsets_mm,
        "force_ripple": force_ripple,
        "stretch_varpro": stretch_varpro,
        "measured_stiffness": measured_stiffness,
        "compliance_estimator": str(compliance_estimator),
        "spring_k_multiplier": float(spring_k_multiplier),
        "sheave_friction": sheave_friction,
        "physical_model": physical_model,
        "home_offsets_fitted": bool(physical_model.fit_home_offsets),
        "use_noise_mean": bool(use_noise_mean),
    }


def _refit_force_ripple(dataset, baseline, home_offsets_mm, use_noise_mean):
    if dataset["machine_type"] != "hangprinter_3" or _at_far_bound(baseline["anchors"], dataset):
        return None
    try:
        correction = correct_hp3_force_ripple(dataset, baseline, home_offsets_mm, use_noise_mean=use_noise_mean)
        if correction is None:
            return None
        corrected, diagnostics = correction
        options = dict(home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, use_noise_mean=use_noise_mean)
        offsets = fit_pose_least_squares(corrected, baseline["anchors"], fit_home_offsets=True, **options)
        if not offsets["success"] or offsets.get("home_offsets_skipped"):
            return None
        home = offsets["home_offsets_mm"]
        shifted = shift_dataset_home_offsets(corrected, home)
        trial = fit_pose_least_squares(shifted, offsets["anchors"], fit_home_offsets=False, **options)
    except (IndexError, KeyError, TypeError, ValueError, np.linalg.LinAlgError):
        return None
    kept = np.ones(baseline["num_points"], dtype=bool)
    kept[baseline["rejected_points"]] = False
    previous = np.linalg.norm(baseline["point_residuals_mm"][kept])
    current = np.linalg.norm(trial["point_residuals_mm"][kept])
    if (not trial["success"] or _at_far_bound(trial["anchors"], dataset)
            or np.any(kept[trial["rejected_points"]])
            or not current < 0.5 * previous):
        return None
    return trial, shifted, home, diagnostics
