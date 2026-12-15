"""Fit and assess a dataset without selecting or collecting another sweep."""
from __future__ import annotations

from dataclasses import replace

from autocal._autocal_common import *  # noqa: F401,F403
from autocal.compliance import (
    configured_stiffness_provenance,
    has_compliance_probes,
    resolve_measured_stiffness,
    with_known_rope_storage,
)
from autocal.ellipse_fit import fit_ellipses
from autocal.equal_strain import is_equal_strain
from autocal.force_ripple import correct_hp3_force_ripple
from autocal.observations import load_observations
from autocal.pose_fit import (
    HOME_OFFSET_PRIOR_SIGMA_MM,
    PosePhysicalModel,
    _at_far_bound,
    dataset_line_lengths,
    fit_pose_least_squares,
    fit_sheave_friction_from_pairs,
    shift_dataset_home_offsets,
)
from autocal.projection_mode import resolve_projection_mode
from autocal.range_information import pose_jacobian, sheave_friction_jacobian, with_fixed_estimate_uncertainty
from autocal.slideprinter_2d.filter_pass import estimate_effective_radii_with_spool_model
from autocal.spool_fit import fit_spools
from autocal.stiffness_acceptance import CORRECTIVE_REFIT_FAILED, StiffnessAcceptance
from autocal.swivel_pulley import swivel_geometry_from_m669


def _uses_projected_angles(dataset: dict, collector_args: Sequence[str]) -> bool:
    requested = _arg_has_flag(collector_args, "--project-zero-tension", "--projectZeroTension")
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
    initial_guess: Optional[np.ndarray] = None,
    initial_radii_mm: Optional[np.ndarray] = None,
    initial_buildup_factor: Optional[np.ndarray] = None,
) -> Dict[str, object]:
    dataset = load_observations(dataset_path)
    remapped_points = _normalize_dataset_point_roles(dataset)
    machine_type = _require_machine_type(dataset, context=str(dataset_path))
    num_anchors, dimensions = int(dataset.get("num_anchors", 4)), int(dataset.get("dimensions", 3))
    warnings: List[str] = [f"point_role_remap_applied:{int(remapped_points)}"] if remapped_points > 0 else []

    prefer_zero_tension_angles = _uses_projected_angles(dataset, collector_args)
    if prefer_zero_tension_angles:
        use_noise_mean = False
        if fit_home_offsets:
            warnings.append("home_offsets_skipped_for_projected_data")
        fit_home_offsets = False

    find_radii_mode = _normalize_spool_find_mode(find_radii)
    find_buildup_mode = _normalize_spool_find_mode(find_buildup_factor)
    theta0_mode_norm = _normalize_theta0_mode(theta0_mode)
    search_radii, search_buildup = _spool_mode_enabled(find_radii_mode), _spool_mode_enabled(find_buildup_mode)

    profiles = [bool((s.get("metadata") or {}).get("sensor_force_profile")) for s in dataset["sweeps"]]
    if not prefer_zero_tension_angles and any(profiles) and not all(profiles):
        raise ValueError("Dataset mixes constant-force and profiled sweeps; fit each measurement model separately")
    if is_equal_strain(dataset) and (search_radii or search_buildup):
        raise ValueError("Spool fitting on profiled sweeps is not supported; use a constant-force dataset")
    if fit_home_offsets and (search_radii or search_buildup):
        raise ValueError("Home-offset and spool fitting are not jointly supported")
    for val, enabled, msg in (
        (r0_bounds, search_radii, "r0_bounds_ignored_without_find_radii"),
        (r0_prior_sigma_mm, search_radii, "r0_prior_sigma_mm_ignored_without_find_radii"),
        (b_bounds, search_buildup, "b_bounds_ignored_without_find_buildup_factor"),
        (b_prior_sigma, search_buildup, "b_prior_sigma_ignored_without_find_buildup_factor"),
    ):
        if val is not None and not enabled:
            warnings.append(msg)

    point_model = (machine_type.startswith("hangprinter_") or machine_type == "cubecorners") and not prefer_zero_tension_angles
    est_buildup = _resolve_buildup_factor_seed(dataset, buildup_factor_override=buildup_factor)

    def _resolve_anchor_seed(base_radii_for_seed: Optional[List[float]]) -> np.ndarray:
        if initial_guess is not None:
            try:
                guess = np.asarray(initial_guess, dtype=float)
                if guess.ndim == 2 and guess.shape == (num_anchors, dimensions) and np.all(np.isfinite(guess)):
                    return guess
            except (TypeError, ValueError):
                pass
        return build_anchor_initial_guess(dataset, machine_type=str(machine_type), base_radii_mm=base_radii_for_seed)

    def _resolve_spool_seed(values: Optional[np.ndarray], *, positive: bool = False) -> Optional[np.ndarray]:
        if values is None:
            return None
        try:
            arr = np.asarray(values, dtype=float).reshape(-1)
        except (TypeError, ValueError):
            return None
        if arr.size == 1 and num_anchors > 1:
            arr = np.full(num_anchors, float(arr[0]), dtype=float)
        if arr.size != num_anchors or not np.all(np.isfinite(arr)) or (positive and np.any(arr <= 0.0)):
            return None
        return arr

    length_model: Optional[Dict[str, object]] = None
    spool_params: Optional[SpoolModelParams] = None
    home_offsets_mm = np.zeros(num_anchors)
    force_ripple = stretch_varpro = sheave_friction = offset_fit = winding_model = winding_anchors = None
    sheave_friction_n = 0.0
    stiffness = StiffnessAcceptance()
    resolved_provenance = (
        stiffness_provenance.strip().lower()
        if isinstance(stiffness_provenance, str) and stiffness_provenance.strip()
        else configured_stiffness_provenance(dataset)
    )
    if point_model and not (search_radii or search_buildup or prefer_zero_tension_angles):
        dataset = with_known_rope_storage(dataset, resolved_provenance)
    swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), num_anchors)
    range_dataset = dataset_for_estimation = dataset
    sweep_configs_for_info = dataset_sweep_configs(dataset)
    _annotate_dataset_noise_model(
        dataset,
        line_width_mm=float(line_width),
        sigma_floor_mm=sigma_floor_mm,
        find_radii_mode=find_radii_mode,
        find_buildup_mode=find_buildup_mode,
        project_zero_tension=prefer_zero_tension_angles,
    )

    ellipse_options = dict(
        pointwise_residual_mode=pointwise_residual_mode,
        pointwise_filtering=pointwise_filtering,
        pointwise_global_mad=pointwise_global_mad,
        sweep_wise_filtering=sweep_wise_filtering,
        sweep_metric=sweep_metric,
        use_noise_mean=use_noise_mean,
        sigma_source=sigma_source,
    )

    def ellipse_calibration(data, seed, *, initializing=False, report_base_path=None):
        return calibrate_elliptical(
            data, output_path=None, initial_guess=seed, verbose=False, use_parallel=False,
            num_restarts=max(1, min(2, solve_restarts)) if initializing else solve_restarts,
            max_iterations=max(60, min(200, solve_iterations)) if initializing else solve_iterations,
            method=solve_optimizer, robust_debug=robust_debug and not initializing,
            generate_report=generate_report and not initializing, report_base_path=report_base_path,
            residuals_csv=None if initializing else residuals_csv, **ellipse_options,
        )

    if search_radii or search_buildup or prefer_zero_tension_angles:
        validate_dataset_has_raw_angles(dataset, prefer_zero_tension_angles=prefer_zero_tension_angles)

    if search_radii or search_buildup:
        lm_params = _resolve_length_model_base_params(dataset, num_anchors=num_anchors, base_radii_override=base_radii)
        base_radii_mm = np.asarray(lm_params["base_radii_mm"], dtype=float)
        gearing = np.asarray(lm_params["spool_to_motor_gearing_factor"], dtype=float)
        mech_adv = np.asarray(lm_params["mechanical_advantage"], dtype=float)
        lines_per_spool = np.asarray(lm_params["lines_per_spool"], dtype=float)
        modeled_buildup = _default_modeled_buildup_values(num_anchors=num_anchors, find_buildup_factor_mode=find_buildup_mode, buildup_factor=est_buildup)
        anchor_initial_guess = _resolve_anchor_seed(base_radii_mm.tolist())
        init_r, init_b = _resolve_spool_seed(initial_radii_mm, positive=True), _resolve_spool_seed(initial_buildup_factor)
        parsed_schedule = _parse_filter_schedule(filter_schedule, label="filter_schedule")

        if machine_type.startswith("hangprinter_"):
            spool = fit_spools(
                dataset, anchor_initial_guess, fit_radii=find_radii_mode, fit_buildup=find_buildup_mode,
                base_radii_mm=base_radii_mm, buildup_factor=modeled_buildup, gearing=gearing,
                mechanical_advantage=mech_adv, lines_per_spool=lines_per_spool,
                radius_bounds=_resolve_r0_bounds(base_radii_mm, find_radii_mode=find_radii_mode, r0_bounds=r0_bounds) if search_radii else (np.zeros(0), np.zeros(0)),
                buildup_bounds=_resolve_b_bounds(modeled_buildup, find_buildup_mode=find_buildup_mode, b_bounds=b_bounds),
                radius_prior_sigma_mm=r0_prior_sigma_mm, buildup_prior_sigma=b_prior_sigma,
                initial_radii_mm=init_r, initial_buildup_factor=init_b, use_noise_mean=bool(use_noise_mean),
            )
            if not spool["success"]:
                raise ValueError("Spool point fit did not converge: " + spool["message"])
            spool_params, dataset_for_estimation = spool["spool_params"], spool["dataset"]
            effective_radii_mm, fitted_buildup = spool["radii_mm"], spool["buildup_factor"]
            radii_fit = {"method": "point_fit", "rejected_points": int(len(spool["rejected_points"]))}
            k_summary = float(np.median(fitted_buildup))
            sweep_configs_for_info = sweep_configs_with_modeled_lengths(sweep_configs_for_info, spool_params)
            primary_pose_fit = primary_fit = spool
            cal = {"anchors": spool["anchors"], "cost": 0.0, "details": {}}
        else:
            seed_anchors = np.asarray(ellipse_calibration(dataset, anchor_initial_guess, initializing=True)["anchors"], dtype=float)
            effective_radii_mm, _, spool_params, dataset_for_estimation, radii_fit = estimate_effective_radii_with_spool_model(
                dataset, seed_anchors, find_radii_mode=find_radii_mode, find_buildup_mode=find_buildup_mode,
                base_radii_mm=base_radii_mm, modeled_buildup_factor=modeled_buildup,
                spool_to_motor_gearing_factor=gearing, mechanical_advantage=mech_adv, lines_per_spool=lines_per_spool,
                r0_bounds=r0_bounds, b_bounds=b_bounds, r0_prior_sigma_mm=r0_prior_sigma_mm, b_prior_sigma=b_prior_sigma,
                spool_outer_iters=int(spool_outer_iters), theta0_mode=theta0_mode_norm,
                solve_restarts=int(solve_restarts), solve_iterations=int(solve_iterations), solve_optimizer=str(solve_optimizer),
                **ellipse_options, robust_debug=bool(robust_debug), prefer_zero_tension_angles=prefer_zero_tension_angles,
                filter_schedule=parsed_schedule, initial_radii_mm=init_r, initial_buildup_factor=init_b,
            )
            fitted_buildup = np.asarray(radii_fit.get("best_modeled_buildup_factor", modeled_buildup.tolist()), dtype=float).reshape(-1)
            if fitted_buildup.size != num_anchors:
                fitted_buildup = modeled_buildup.reshape(-1)
            k_summary = float(np.median(fitted_buildup)) if fitted_buildup.size else float(est_buildup)
            sweep_configs_for_info = sweep_configs_with_modeled_lengths(sweep_configs_for_info, spool_params)
            final_cal = radii_fit.get("filter_schedule_final_calibration") if isinstance(radii_fit, dict) else None
            cal = final_cal if isinstance(final_cal, dict) else ellipse_calibration(dataset_for_estimation, seed_anchors, report_base_path=dataset_path)

        eff_list = [float(v) for v in np.asarray(effective_radii_mm, dtype=float).tolist()]
        length_model = {
            "coord_planning": "L_base_mm", "coord_estimation": "L_model_mm",
            "find_radii_mode": find_radii_mode, "find_buildup_factor_mode": find_buildup_mode,
            "find_radii": search_radii, "find_buildup_factor": search_buildup,
            "buildup_factor_k": k_summary, "base_radii_mm": [float(v) for v in base_radii_mm.tolist()],
            "effective_radii_mm": eff_list, "modeled_radii_mm": eff_list,
            "modeled_buildup_factor": [float(v) for v in np.asarray(fitted_buildup, dtype=float).tolist()],
            "spool_to_motor_gearing_factor": [float(v) for v in gearing.tolist()],
            "mechanical_advantage": [float(v) for v in mech_adv.tolist()],
            "lines_per_spool": [float(v) for v in lines_per_spool.tolist()],
            "r0_bounds_mm": [float(r0_bounds[0]), float(r0_bounds[1])] if isinstance(r0_bounds, tuple) else None,
            "r0_prior_sigma_mm": _float_or_none(r0_prior_sigma_mm),
            "b_bounds": [float(b_bounds[0]), float(b_bounds[1])] if isinstance(b_bounds, tuple) else None,
            "b_prior_sigma": _float_or_none(b_prior_sigma),
            "spool_outer_iters": int(spool_outer_iters), "filter_schedule": [str(v) for v in parsed_schedule],
            "theta0_mode": theta0_mode_norm, "radii_fit": radii_fit, "spool_fit": radii_fit,
        }
    else:
        anchor_initial_guess = _resolve_anchor_seed(None)
        want_varpro = point_model and fit_stretch_varpro and not ellipse_reference_fit
        if fit_home_offsets or point_model:
            has_probes = point_model and has_compliance_probes(dataset)
            pose_opts = dict(fit_home_offsets=fit_home_offsets, use_noise_mean=use_noise_mean, home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM)
            first = fit_pose_least_squares(dataset, anchor_initial_guess, **pose_opts, fit_stretch_varpro=want_varpro and not (fit_home_offsets and has_probes))
            if not first["success"]:
                raise ValueError(f"{'Home-offset' if fit_home_offsets else 'Point'} fit did not converge: " + first["message"])
            winding_model = first.get("physical_model")
            winding_anchors = getattr(winding_model, "winding_anchors", None)
            offsets = first["home_offsets_mm"] if fit_home_offsets else home_offsets_mm
            probe = StiffnessAcceptance(
                resolve_measured_stiffness(
                    dataset, first["anchors"], offsets, swivel=swivel, estimator=compliance_estimator,
                    stiffness_provenance=resolved_provenance, winding_anchors=winding_anchors,
                ) if has_probes else None
            )
            friction = fit_sheave_friction_from_pairs(
                dataset, first["anchors"], offsets, use_noise_mean=use_noise_mean, winding_anchors=winding_anchors, **probe.fit_options
            )
            loss = friction["sheave_friction_n"] if friction else 0.0
            if probe.estimated or loss or (fit_home_offsets and has_probes and want_varpro):
                refit = fit_pose_least_squares(
                    dataset, first["anchors"], **pose_opts, fit_stretch_varpro=want_varpro,
                    sheave_friction_n=loss, winding_model=winding_model, **probe.fit_options,
                )
                if refit["success"]:
                    first = refit
                else:
                    stiffness = stiffness.reject(probe, CORRECTIVE_REFIT_FAILED)
            if not stiffness.refit_failed:
                stiffness, sheave_friction, sheave_friction_n = probe, friction, loss
            if fit_home_offsets:
                offset_fit, home_offsets_mm = first, first["home_offsets_mm"]
                dataset_for_estimation = shift_dataset_home_offsets(dataset, home_offsets_mm)
                sweep_configs_for_info = dataset_sweep_configs(dataset_for_estimation)
            stretch_varpro = first.get("varpro")
        if point_model:
            primary_pose_fit = first
            if fit_home_offsets and stretch_varpro is None and not stiffness.refit_failed:
                primary_pose_fit = fit_pose_least_squares(
                    dataset_for_estimation, first["anchors"], fit_home_offsets=False,
                    home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, use_noise_mean=use_noise_mean,
                    fit_stretch_varpro=want_varpro, sheave_friction_n=sheave_friction_n, winding_model=winding_model,
                    **stiffness.fit_options,
                )
                if not primary_pose_fit["success"]:
                    raise ValueError("Point fit did not converge: " + primary_pose_fit["message"])
                stretch_varpro = primary_pose_fit.get("varpro")
            if fit_force_ripple and fit_home_offsets and not ellipse_reference_fit and not stiffness.refit_failed and not offset_fit.get("home_offsets_skipped"):
                correction = _refit_force_ripple(
                    dataset, primary_pose_fit, home_offsets_mm, bool(use_noise_mean),
                    sheave_friction_n=sheave_friction_n, **stiffness.fit_options,
                )
                if correction is not None:
                    primary_pose_fit, offset_fit, range_dataset, dataset_for_estimation, force_ripple = correction
                    home_offsets_mm = offset_fit["home_offsets_mm"]
                    stretch_varpro = primary_pose_fit.get("varpro")
                    sweep_configs_for_info = dataset_sweep_configs(dataset_for_estimation)
            primary_fit = fit_ellipses(dataset_for_estimation, primary_pose_fit["anchors"], use_noise_mean=bool(use_noise_mean)) if ellipse_reference_fit else primary_pose_fit
            cal = {"anchors": primary_fit["anchors"], "cost": 0.0, "details": {}}
        else:
            cal = ellipse_calibration(dataset_for_estimation, anchor_initial_guess)

    anchors = np.asarray(cal["anchors"], dtype=float)
    cost = float(cal.get("cost", float("nan")))
    proposal = None if stiffness.refit_failed else StiffnessAcceptance(
        resolve_measured_stiffness(
            dataset, anchors, home_offsets_mm, varpro=stretch_varpro, swivel=swivel,
            estimator=compliance_estimator, stiffness_provenance=resolved_provenance, winding_anchors=winding_anchors,
        )
    )
    if proposal is not None and point_model and not (search_radii or search_buildup):
        if stiffness.needs_refit(proposal):
            refit_dataset = range_dataset if fit_home_offsets else dataset_for_estimation
            cand_fric = fit_sheave_friction_from_pairs(
                refit_dataset, anchors, home_offsets_mm, use_noise_mean=bool(use_noise_mean),
                winding_anchors=winding_anchors, **proposal.fit_options,
            )
            cand_fric_n = cand_fric["sheave_friction_n"] if cand_fric is not None else 0.0
            final_refit = fit_pose_least_squares(
                refit_dataset, anchors, fit_home_offsets=bool(fit_home_offsets),
                home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, use_noise_mean=bool(use_noise_mean),
                fit_stretch_varpro=bool(fit_stretch_varpro and not ellipse_reference_fit),
                sheave_friction_n=cand_fric_n, winding_model=winding_model, **proposal.fit_options,
            )
            if final_refit["success"]:
                stiffness, sheave_friction, sheave_friction_n = proposal, cand_fric, cand_fric_n
                if fit_home_offsets:
                    offset_fit, home_offsets_mm = final_refit, final_refit["home_offsets_mm"]
                    dataset_for_estimation = shift_dataset_home_offsets(refit_dataset, home_offsets_mm)
                    sweep_configs_for_info = dataset_sweep_configs(dataset_for_estimation)
                primary_pose_fit, stretch_varpro = final_refit, final_refit.get("varpro")
                primary_fit = fit_ellipses(dataset_for_estimation, primary_pose_fit["anchors"], use_noise_mean=bool(use_noise_mean)) if ellipse_reference_fit else primary_pose_fit
                cal = {"anchors": primary_fit["anchors"], "cost": 0.0, "details": {}}
                anchors = np.asarray(cal["anchors"], dtype=float)
            else:
                stiffness = stiffness.reject(proposal, CORRECTIVE_REFIT_FAILED)
        elif not stiffness.estimated:
            stiffness = stiffness.reject(proposal, None) if proposal.estimated else proposal
    elif proposal is not None and proposal.applied is not None:
        if proposal.applied.get("export_m666_s") or proposal.applied.get("export_m666_1_c"):
            reason = "spool_fit_l1_l3_diagnostic_only" if (search_radii or search_buildup) else "non_point_model_l1_l3_diagnostic_only"
        else:
            reason = proposal.applied.get("export_blocked_reason")
        stiffness = stiffness.reject(proposal, reason)
    if stiffness.refit_failed:
        warnings.append(CORRECTIVE_REFIT_FAILED)

    pose_fit = (
        primary_pose_fit
        if point_model
        else fit_pose_least_squares(
            dataset_for_estimation, _resolve_anchor_seed(None), fit_home_offsets=False,
            home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, use_noise_mean=bool(use_noise_mean),
            extra_initial_anchors=[anchors], **stiffness.fit_options,
        )
    )
    raw_model = pose_fit.get("physical_model")
    offset_model = offset_fit.get("physical_model") if isinstance(offset_fit, dict) else None
    home_offsets_fitted_actual = bool(isinstance(offset_model, PosePhysicalModel) and offset_model.fit_home_offsets) if offset_fit is not None else False
    common_model_kwargs = dict(
        stiffness_estimated=stiffness.estimated, compliance_estimator=str(compliance_estimator),
        **stiffness.fit_options, stiffness_provenance=resolved_provenance,
    )
    if isinstance(raw_model, PosePhysicalModel):
        effective_home = bool(raw_model.fit_home_offsets) if pose_fit is offset_fit else bool(raw_model.fit_home_offsets or home_offsets_fitted_actual)
        physical_model = replace(raw_model, fit_home_offsets=effective_home, **common_model_kwargs)
    else:
        physical_model = PosePhysicalModel(
            fit_home_offsets=home_offsets_fitted_actual, use_noise_mean=bool(use_noise_mean),
            fit_stretch_varpro=isinstance(stretch_varpro, dict),
            varpro_fixed_ripple_period=stretch_varpro.get("ripple_period") if isinstance(stretch_varpro, dict) else None,
            **common_model_kwargs,
        )

    if point_model:
        lengths = dataset_line_lengths(dataset_for_estimation, use_noise_mean=bool(use_noise_mean))["lengths_mm"]
        sigma = float(primary_fit["robust_scale_mm"])
        base_stretch = physical_model.stretch_inputs(dataset_for_estimation)
        home_active = bool(physical_model.fit_home_offsets)
        jac = pose_jacobian(anchors, lengths, machine_type=machine_type, stretch=base_stretch, swivel=swivel)
        n_off = num_anchors - dimensions
        if not home_active:
            jac = jac[:, :-n_off]
        info_obs = jac.T @ jac / sigma**2
        if home_active:
            info_obs[-n_off:, -n_off:] += np.eye(n_off) / (max(float(physical_model.home_offset_prior_sigma_mm), 1e-6) ** 2)
        if sheave_friction is not None:
            coupling = jac.T @ sheave_friction_jacobian(anchors, lengths, stretch=base_stretch, swivel=swivel) / sigma**2
            info_obs = with_fixed_estimate_uncertainty(info_obs, coupling, sheave_friction["std_n"] ** 2)
        total_params = int(info_obs.shape[0])
        observations = int(np.isfinite(lengths).sum())
        residual_dof = observations - dimensions * len(lengths)
        cost_raw = float(primary_fit["rms_mm"] ** 2 * len(lengths) / residual_dof)
        cost = cost_raw / sigma**2
        cal["cost"] = cost
        cal["details"]["noise_metrics"] = {
            "J": cost, "chi2_red": cost * residual_dof / max(1, residual_dof - total_params),
            "residual_dof": residual_dof, "n_obs": observations, "params": total_params,
            "norm_mode": "sigma", "noise_normalized": True, "sigma_model_mm": sigma,
        }
    else:
        cost_raw = float(_evaluate_cost_at_anchors(dataset_for_estimation, anchors, noise_normalized=False, **ellipse_options))
        info_obs = total_information_matrix(
            anchors, sweep_configs_for_info, machine_type=machine_type, num_anchors=num_anchors,
            dimensions=dimensions, l2_scale=l2_scale_for_machine(machine_type, num_anchors, dimensions), fd_eps_mm=float(fd_eps_mm),
        )

    cov = _estimate_anchor_covariance(info_obs, regularization=float(regularization))
    noise_metrics = _plan_noise_metrics({"calibration": cal})
    if isinstance(noise_metrics, dict) and (search_radii or search_buildup) and not point_model:
        cost_fn = _build_ellipse_cost_function(dataset_for_estimation, noise_normalized=True, **ellipse_options)
        rows = cost_fn.pointwise_residual_rows(anchors.ravel())
        sig_mm = noise_metrics.get("sigma_model_mm")
        if _float_or_none(sig_mm) is None:
            sig_mm = noise_metrics.get("sigma_used_mm")
        noise_metrics = {
            **noise_metrics,
            **_compute_tau_mad_rescore_from_rows(
                rows, cost_noise_normalized_old=cost, chi2_red_old=noise_metrics.get("chi2_red"),
                sigma_model_mm=sig_mm, params_count=noise_metrics.get("params"),
            ),
        }
        if isinstance(cal, dict):
            cal.setdefault("details", {})["noise_metrics"] = noise_metrics

    cov_scaled, cov_scale, cov_scale_label = _scale_covariance(cov, noise_metrics)
    ci = _confidence_intervals(cov_scaled)
    workspace_diag = _workspace_diag_mm(dataset, anchors, machine_type=machine_type, num_anchors=num_anchors, dimensions=dimensions)
    rank = int(np.linalg.matrix_rank(info_obs)) if (info_obs.ndim == 2 and info_obs.shape[0] == info_obs.shape[1]) else None
    rank_deficient = bool(rank is not None and rank < info_obs.shape[0])
    cov_scaled_std = _covariance_diag_std(cov_scaled)
    if cov_scaled_std is None or not np.all(np.isfinite(cov_scaled_std)):
        warnings.append("covariance_nonfinite")

    return {
        "sweep_configs_for_info": sweep_configs_for_info,
        "information_settings": {"fd_eps_mm": float(fd_eps_mm), "regularization": float(regularization)},
        "collection_settings": {"find_radii_mode": find_radii_mode, "find_buildup_mode": find_buildup_mode, "base_radii": base_radii, "buildup_factor": buildup_factor},
        "dataset": dataset, "machine_type": machine_type, "num_anchors": num_anchors, "dimensions": dimensions,
        "calibration": cal, "anchors": anchors, "cost": cost, "cost_raw": cost_raw, "cost_noise_normalized": cost,
        "info": info_obs, "covariance": cov, "covariance_scaled": cov_scaled, "covariance_scale": cov_scale,
        "covariance_scale_label": cov_scale_label, "confidence_intervals": ci, "workspace_diag_mm": workspace_diag,
        "info_rank": rank, "info_rank_deficient": rank_deficient, "warnings": warnings,
        "length_model": length_model, "spool_model_params": spool_params,
        "line_width_mm": float(line_width), "sigma_floor_mm": None if sigma_floor_mm is None else float(sigma_floor_mm),
        "dataset_for_estimation": dataset_for_estimation, "pose_fit": pose_fit,
        "fit_model": "point" if (point_model and (search_radii or search_buildup or not ellipse_reference_fit)) else "ellipse",
        "home_offsets_mm": home_offsets_mm, "force_ripple": force_ripple, "stretch_varpro": stretch_varpro,
        "measured_stiffness": stiffness.report(), "compliance_estimator": str(compliance_estimator),
        "spring_k_multiplier": physical_model.spring_k_multiplier, "sheave_friction": sheave_friction,
        "physical_model": physical_model, "home_offsets_fitted": bool(physical_model.fit_home_offsets),
        "use_noise_mean": bool(use_noise_mean),
    }


def _refit_force_ripple(dataset, baseline, home_offsets_mm, use_noise_mean, **model_options):
    if dataset["machine_type"] != "hangprinter_3" or _at_far_bound(baseline["anchors"], dataset):
        return None
    try:
        correction = correct_hp3_force_ripple(dataset, baseline, home_offsets_mm, use_noise_mean=use_noise_mean)
        if correction is None:
            return None
        corrected, diagnostics = correction
        options = dict(home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, use_noise_mean=use_noise_mean, winding_model=baseline.get("physical_model"), **model_options)
        offsets = fit_pose_least_squares(corrected, baseline["anchors"], fit_home_offsets=True, **options)
        if not offsets["success"] or offsets.get("home_offsets_skipped"):
            return None
        shifted = shift_dataset_home_offsets(corrected, offsets["home_offsets_mm"])
        trial = fit_pose_least_squares(shifted, offsets["anchors"], fit_home_offsets=False, **options)
    except (IndexError, KeyError, TypeError, ValueError, np.linalg.LinAlgError):
        return None
    kept = np.ones(baseline["num_points"], dtype=bool)
    kept[baseline["rejected_points"]] = False
    if (
        not trial["success"]
        or _at_far_bound(trial["anchors"], dataset)
        or np.any(kept[trial["rejected_points"]])
        or not np.linalg.norm(trial["point_residuals_mm"][kept]) < 0.5 * np.linalg.norm(baseline["point_residuals_mm"][kept])
    ):
        return None
    return trial, offsets, corrected, shifted, diagnostics
