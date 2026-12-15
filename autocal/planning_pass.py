"""Sweep planning and the one-click fit/plan composition."""
from __future__ import annotations

from collections import Counter

from autocal._autocal_common import *  # noqa: F401,F403
from autocal.active_learning import available_sweeps
from autocal.equal_strain import (
    InfeasibleForceProfileError,
    effective_strand_tension_scale,
    force_planning_parameters,
    is_equal_strain,
    profile_policy_error,
    write_sensor_force_profile,
)
from autocal.fit_stage import fit_ellipse_dataset
from autocal.pose_fit import PosePhysicalModel, dataset_line_lengths, has_extra_sensor_data, has_spare_winches
from autocal.pose_planning import rank_candidates_force_aware, rank_candidates_pose_information
from autocal.workspace import exploration_grid

_PLANNING_ONLY = (
    "candidate_deltas", "candidate_count", "delta_min", "delta_max",
    "exclude_existing", "existing_tol_mm", "min_fixed_delta_spacing_mm",
    "top_k", "write_cfg", "collector_output", "equal_strain", "force_contrast",
)
_PLANNING_OPTIONS = _PLANNING_ONLY + ("fd_eps_mm", "regularization", "collector_args")
_FORCE_CONTRAST_SCALES = (1.0, 2.0)
_SENSOR_FORCE_FLAGS = ("--sensor-force", "--force-sensor", "--sensorForce", "--sensor-collection-force", "--sensorCollectionForce")
_HANGPRINTER_TYPES = ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced")


def _strip_cli_option(args: Sequence[str], option_names: Sequence[str]) -> List[str]:
    """Remove matching CLI flags along with their separate value tokens (or `--flag=value` forms)."""
    names = tuple(option_names)
    cleaned, it = [], iter(args)
    for token in it:
        s = str(token)
        if s in names:
            next(it, None)
        elif not any(s.startswith(n + "=") for n in names):
            cleaned.append(token)
    return cleaned


def _balance_fixed_pairs(ranked, observed):
    """Retain information order within each band and keep every candidate for force checks."""
    counts = Counter(tuple(sorted(cfg.fixed_anchors)) for cfg in observed)
    least = min((counts[tuple(sorted(cfg.fixed_anchors))] for _, cfg in ranked), default=0)
    return sorted(ranked, key=lambda item: counts[tuple(sorted(item[1].fixed_anchors))] >= least + 2)


def plan_ellipse_sweep(
    fit: Dict[str, object],
    dataset_path: Path,
    *,
    candidate_deltas: Optional[List[float]] = None,
    candidate_count: int = 41,
    delta_min: Optional[float] = None,
    delta_max: Optional[float] = None,
    fd_eps_mm: Optional[float] = None,
    regularization: Optional[float] = None,
    exclude_existing: bool = True,
    existing_tol_mm: float = 10.0,
    min_fixed_delta_spacing_mm: float = 20.0,
    top_k: int = 10,
    write_cfg: Optional[Path] = None,
    collector_output: Optional[Path] = None,
    collector_args: Sequence[str] = (),
    equal_strain: bool = True,
    force_contrast: bool = False,
) -> Dict[str, object]:
    """Plan from a frozen fit; no optimizer or measurement collection is run."""
    dataset = fit["dataset"]
    anchors = np.asarray(fit["anchors"], dtype=float)
    machine_type, num_anchors, dimensions = str(fit["machine_type"]), int(fit["num_anchors"]), int(fit["dimensions"])
    spool_params = fit["spool_model_params"]
    sweeps_obs, sweep_configs_for_info = dataset_sweep_configs(dataset), fit["sweep_configs_for_info"]
    l2_scale = l2_scale_for_machine(machine_type, num_anchors, dimensions)
    info_settings, collection_settings = fit["information_settings"], fit["collection_settings"]
    fd_eps_mm = float(info_settings["fd_eps_mm"] if fd_eps_mm is None else fd_eps_mm)
    regularization = float(info_settings["regularization"] if regularization is None else regularization)
    info_obs = fit["info"] if fd_eps_mm == info_settings["fd_eps_mm"] else None

    observed_deltas = [d for cfg in sweeps_obs for d in cfg.fixed_deltas_mm]
    cfg_dict = dataset.get("config") if isinstance(dataset, dict) else None
    max_travel_mm = _float_or_none(cfg_dict.get("max_travel_mm")) if isinstance(cfg_dict, dict) else None
    exploration_bounds = None
    if candidate_deltas is None:
        if machine_type in _HANGPRINTER_TYPES and delta_min is None and delta_max is None:
            candidate_deltas, exploration_bounds = exploration_grid(dataset, candidate_count)
        else:
            lo, hi = _default_delta_range(max_travel_mm=max_travel_mm, observed_deltas=observed_deltas) or (-600.0, 600.0)
            lo = float(delta_min) if delta_min is not None else lo
            hi = float(delta_max) if delta_max is not None else hi
            if not (np.isfinite(lo) and np.isfinite(hi) and hi > lo):
                raise ValueError("candidate delta range must be finite with delta_min < delta_max")
            candidate_deltas = np.linspace(lo, hi, max(3, int(candidate_count))).tolist()

    candidates = available_sweeps(
        dataset,
        generate_candidate_sweeps(
            num_anchors=num_anchors, dimensions=dimensions, fixed_delta_values_mm=candidate_deltas,
            machine_type=machine_type, fixed_delta_bounds_by_anchor=exploration_bounds,
        ),
        exclude_existing=exclude_existing, tolerance_mm=existing_tol_mm,
        spacing_mm=min_fixed_delta_spacing_mm, relax_spacing=True,
    )

    needs_profile = is_equal_strain(dataset) and spool_params is None and machine_type in _HANGPRINTER_TYPES
    collector_args_eff, force_tuning, force_args_applied = _inject_force_args(dataset, collector_args)
    chosen_force_scale = 1.0
    ranked_with_force: Optional[List[Tuple[float, SweepConfig, float]]] = None
    const_base_force, const_max_force = None, float("inf")
    if isinstance(force_tuning, dict) and (raw_mid := _float_or_none(force_tuning.get("force_mid_n"))) is not None and raw_mid > 0.0:
        if (raw_max := _float_or_none(force_tuning.get("force_max_n"))) is not None and raw_max > 0.0:
            const_max_force = raw_max
        const_base_force = min(const_max_force, 5.0 * raw_mid)

    if machine_type.startswith("hangprinter_"):
        estimation_dataset = fit["dataset_for_estimation"]
        placed = candidates if spool_params is None else sweep_configs_with_modeled_lengths(candidates, spool_params)
        commanded = {id(model): cfg for cfg, model in zip(candidates, placed)}
        model = fit.get("physical_model")
        if not isinstance(model, PosePhysicalModel):
            model = PosePhysicalModel(spring_k_multiplier=float(fit.get("spring_k_multiplier", 1.0)))
        obs_stretch = model.stretch_inputs(estimation_dataset, require_pose_evidence=not force_contrast)
        measure_extra = has_extra_sensor_data(dataset)
        common_rank_kwargs = dict(
            machine_type=machine_type,
            observed_lengths_mm=dataset_line_lengths(estimation_dataset)["lengths_mm"],
            candidates=placed,
            points_per_sweep=int(np.median([len(s["data_points"]) for s in estimation_dataset["sweeps"]])),
            sigma_mm=float(fit["pose_fit"]["robust_scale_mm"]),
            regularization=regularization,
            measure_extra_ranges=measure_extra,
            observed_stretch=obs_stretch,
        )
        if force_contrast:
            effective_scale_fn = plan_base_sensor = plan_base_extra = plan_max_extra = None
            cand_scales: Sequence[float] = _FORCE_CONTRAST_SCALES
            if needs_profile:
                if prof_params := force_planning_parameters(dataset, allow_force_contrast=True):
                    plan_base_sensor = float(prof_params["strand_tension_n"]) * np.asarray(prof_params["strands"], dtype=float)
                    plan_base_extra = prof_params.get("extra_sensor_force_n")
                    if (rm := _float_or_none((force_tuning or {}).get("force_max_n"))) is not None and rm > 0.0:
                        plan_max_extra = rm
                effective_scale_fn = lambda cfg_p, req_s: effective_strand_tension_scale(dataset, anchors, commanded[id(cfg_p)], req_s, allow_force_contrast=True)
            elif const_base_force is None:
                cand_scales = (1.0,)
            else:
                plan_base_sensor = const_base_force
                plan_base_extra = const_base_force if measure_extra else None
                plan_max_extra = const_max_force if np.isfinite(const_max_force) else None
                effective_scale_fn = lambda _cfg, req_s: (eff if np.isfinite(eff := min(const_max_force, const_base_force * float(req_s)) / const_base_force) and eff > 0.0 else None)
            ranked_raw = rank_candidates_force_aware(
                anchors, **common_rank_kwargs, top_k=int(top_k), candidate_force_scales=cand_scales,
                base_sensor_force_n=plan_base_sensor, base_extra_force_n=plan_base_extra,
                max_extra_force_n=plan_max_extra, effective_scale_fn=effective_scale_fn,
            )
            ranked_with_force = [(s, commanded[id(c)], sc) for s, c, sc in ranked_raw]
            ranked = [(s, c) for s, c, _ in ranked_with_force]
            if ranked_with_force:
                chosen_force_scale = float(ranked_with_force[0][2])
        else:
            ranked_raw = rank_candidates_pose_information(
                anchors, **common_rank_kwargs, top_k=len(candidates) if needs_profile else int(top_k)
            )
            ranked = [(s, commanded[id(c)]) for s, c in ranked_raw]
            if needs_profile and num_anchors == dimensions + 1:
                ranked = _balance_fixed_pairs(ranked, sweeps_obs)
    else:
        cand_for_rank = sweep_configs_with_modeled_lengths(candidates, spool_params) if spool_params is not None else candidates
        id_map = {id(m): b for b, m in zip(candidates, cand_for_rank)} if spool_params is not None else {}
        ranked_raw = rank_candidates_d_optimal(
            anchors, observed_information=info_obs, machine_type=machine_type, num_anchors=num_anchors,
            dimensions=dimensions, l2_scale=l2_scale,
            observed=sweep_configs_for_info if spool_params is not None else sweeps_obs,
            candidates=cand_for_rank, fd_eps_mm=fd_eps_mm, regularization=regularization,
            exclude_existing=False, existing_tol_mm=float(existing_tol_mm), top_k=int(top_k),
        )
        ranked = [(float(s), id_map.get(id(c), c)) for s, c in ranked_raw]

    collection_fallback = False
    best_cfg = ranked[0][1] if ranked else None
    if best_cfg is None and candidates and machine_type not in _HANGPRINTER_TYPES:
        target_excursion = 0.5 * max_travel_mm if (max_travel_mm is not None and max_travel_mm > 0.0) else None
        best_cfg = candidates[0] if target_excursion is None else min(
            candidates, key=lambda cfg: abs(sum(abs(float(d)) for d in cfg.fixed_deltas_mm) - target_excursion)
        )
        collection_fallback = True
    cfg_path = write_cfg or dataset_path.with_suffix(".active_sweep_cfg.txt")

    if has_spare_winches(dataset) and not has_extra_sensor_data(dataset) and not needs_profile and "--no-extra-sensors" not in collector_args_eff:
        collector_args_eff.append("--no-extra-sensors")
    collector_args_eff, _ = _inject_spool_collection_args(collector_args_eff, **collection_settings)
    modeled_buildup = np.asarray((fit.get("length_model") or {}).get("modeled_buildup_factor", []), dtype=float)
    if np.any(np.isfinite(modeled_buildup) & (modeled_buildup != 0)) and "--line-layering" not in collector_args_eff:
        collector_args_eff.append("--line-layering")
    if "--return-to-origin" not in collector_args_eff and "--returnToOrigin" not in collector_args_eff:
        collector_args_eff.append("--return-to-origin")

    cmd = collection_error = profile_path = None
    if best_cfg is not None:
        if needs_profile:
            profile_path = cfg_path.with_suffix(".sensor_force_profile.json")
            error = profile_policy_error(dataset, allow_force_contrast=True) if force_contrast else profile_policy_error(dataset)
            if error:
                collection_error = error
            elif not equal_strain:
                collection_error = "Cannot append constant-force measurements to profiled data; use a fresh dataset for --no-equal-strain"
            else:
                best_cfg = None
                iter_ranked = ranked_with_force if ranked_with_force is not None else [(s, c, 1.0) for s, c in ranked]
                for idx, (_, cfg, f_scale) in enumerate(iter_ranked):
                    try:
                        written = (
                            write_sensor_force_profile(profile_path, dataset, anchors, [cfg], strand_tension_scale=f_scale, allow_force_contrast=True)
                            if force_contrast
                            else write_sensor_force_profile(profile_path, dataset, anchors, [cfg])
                        )
                    except InfeasibleForceProfileError:
                        continue
                    if not written:
                        collection_error = "Cannot continue profiled collection without M666 W/N/Y/U and tuned forces"
                        break
                    best_cfg, chosen_force_scale = cfg, float(f_scale)
                    ranked = [(s, c) for s, c, _ in iter_ranked[idx : idx + int(top_k)]]
                    break
        elif force_contrast and abs(chosen_force_scale - 1.0) > 1e-6:
            if const_base_force is not None:
                target_f = min(const_max_force, const_base_force * chosen_force_scale)
                chosen_force_scale = float(target_f / const_base_force)
                collector_args_eff = _strip_cli_option(collector_args_eff, _SENSOR_FORCE_FLAGS) + ["--sensor-force", f"{target_f:.4f}"]
            else:
                chosen_force_scale = 1.0
        if best_cfg is not None and collection_error is None:
            if profile_path is not None:
                collector_args_eff.extend(["--sensor-force-profile", str(profile_path)])
            _write_sweep_config_file(cfg_path, best_cfg)
            cmd = _suggested_collect_command(
                cfg_path, best_cfg, machine_type=machine_type, output_file=collector_output,
                completed_sweeps=sum(bool(s.get("data_points")) for s in dataset.get("sweeps", [])),
                extra_args=collector_args_eff,
            )

    return {
        **fit, "ranked": ranked, "best_cfg": best_cfg, "cfg_path": cfg_path,
        "chosen_force_scale": chosen_force_scale, "collection_fallback": collection_fallback,
        "collect_command": cmd, "force_tuning": force_tuning, "collection_error": collection_error,
        "exploration_bounds_mm": exploration_bounds, "force_args_applied": force_args_applied,
    }


def plan_next_ellipse_sweep(
    dataset_path: Path,
    *,
    stage_artifact: Optional[Path] = None,
    fd_eps_mm: float = 1.0,
    candidate_deltas: Optional[List[float]] = None,
    exclude_existing: bool = True,
    existing_tol_mm: float = 10.0,
    top_k: int = 10,
    equal_strain: bool = True,
    force_contrast: bool = False,
    **options,
) -> Dict[str, object]:
    """One-click composition of the independently callable fit and plan stages."""
    all_opts = {
        **options,
        "fd_eps_mm": fd_eps_mm, "candidate_deltas": candidate_deltas, "exclude_existing": exclude_existing,
        "existing_tol_mm": existing_tol_mm, "top_k": top_k, "equal_strain": equal_strain, "force_contrast": force_contrast,
    }
    planning_options = {name: all_opts[name] for name in _PLANNING_OPTIONS if name in all_opts}
    fit_options = {name: value for name, value in all_opts.items() if name not in _PLANNING_ONLY}
    fit = fit_for_planning(dataset_path, planning_options, stage_artifact=stage_artifact, **fit_options)
    return plan_ellipse_sweep(fit, dataset_path, **planning_options)


def fit_for_planning(dataset_path, planning_options, *, stage_artifact=None, **fit_options):
    """Fit one hypothesis and optionally save its replay inputs before choosing any motion."""
    started = time.perf_counter() if stage_artifact is not None else None
    fit = fit_ellipse_dataset(dataset_path, **fit_options)
    if stage_artifact is not None:
        from autocal.stage_artifacts import write_stage_artifact

        write_stage_artifact(stage_artifact, "fit", {
            "fit": fit, "dataset_path": dataset_path, "fit_options": fit_options,
            "planning_options": planning_options, "fit_seconds": time.perf_counter() - started,
        })
    return fit
