"""Point-based least-squares anchor fit.

Specialized Hangprinter runs use this fit for anchors or home offsets.
Standard profiled calibration uses the joint estimator in closure_fit.py.

Every data point holds one length change per line. A rigid machine with n lines
and d effector coordinates leaves n - d consistency conditions on those lengths.
This fit moves the anchors until all points satisfy them, without assuming that a
sweep traces an ellipse.

It can also fit home length offsets. The encoder origin is taken with some lines
slack while every measurement is taken under tension, so the lengths at the origin
do not describe one effector position. Of the n possible per-line offsets, d are
equivalent to moving the home position, which leaves n - d real ones. They are
placed on the last n - d lines. HP4 equal-strain data can also use configured
compliance to estimate the ABC offsets that set the physical home reference.
"""
from __future__ import annotations

import warnings
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import least_squares

from autocal.pose_observations import (
    PoseObservations, _home_strain, dataset_line_lengths, dataset_stretch, has_extra_sensor_data, has_force_contrast, has_spare_winches,
    line_motion_directions, matched_pairs, sheave_friction_per_line, sheave_loss_counts,
    shift_dataset_home_offsets,
)
from autocal.range_information import HOME_OFFSET_PRIOR_SIGMA_MM, pose_information
from autocal.range_model import (
    StaticEquilibrium, consistency_residuals, fit_point_positions, span_forces, stretch_corrected_lengths, with_sheave_friction,
)
# Historical import paths used by replay tools and recorded research.
from autocal.spool_replay import (
    ProbeSpoolReplay, SpoolTraceInputs, UNTRACED_HISTORY_ERROR, WINDING_INTERVAL_RULE, _trace_force_context,
    dataset_spool_corrections, spool_model_key, trace_direction_forces,
    trace_direction_forces_with_sources, untraced_history_error,
)
from autocal.swivel_pulley import home_line_lengths, line_geometry, swivel_geometry_from_m669

from autocal.theoretical_ellipse import anchor_opt_vec_to_matrix, anchors_matrix_to_opt_vec, get_anchor_opt_bounds

SHEAVE_FRICTION_BOUND_N = 2.0
MIN_RANGE_SCALE_MM = 0.02


@dataclass(frozen=True)
class PosePhysicalModel:
    """Coherent fitted physical model shared across fitting, VarPro, covariance, jackknife, and planning."""

    spring_k_multiplier: float = 1.0
    fit_home_offsets: bool = True
    home_offset_prior_sigma_mm: float = HOME_OFFSET_PRIOR_SIGMA_MM
    sheave_friction_n: float = 0.0
    use_noise_mean: bool = True
    fit_stretch_varpro: bool = False
    varpro_fixed_ripple_period: Optional[int] = None
    stiffness_estimated: bool = False
    compliance_estimator: str = "settled"
    structural_compliance_mm_per_n: Optional[Tuple[float, ...]] = None
    rope_stiffness_n: Optional[float] = None
    stiffness_provenance: Optional[str] = None
    winding_anchors: Optional[Tuple[Tuple[float, ...], ...]] = None

    def stretch_inputs(self, dataset: dict, *, require_pose_evidence: bool = True):
        """Apply every accepted physical estimate to the recorded force and material inputs."""
        return dataset_stretch(
            dataset, spring_k_multiplier=self.spring_k_multiplier, sheave_friction_n=self.sheave_friction_n,
            structural_compliance_mm_per_n=self.structural_compliance_mm_per_n, rope_stiffness_n=self.rope_stiffness_n,
            require_pose_evidence=require_pose_evidence,
            winding_anchors=None if self.winding_anchors is None else np.asarray(self.winding_anchors),
        )


# Wheel counts per strand (_WHEELS_PER_STRAND) checked against the scene; Delta and D on other
# machines would rest on the canonical block-and-tackle guess.
SHEAVE_TOPOLOGY_VERIFIED = ("hangprinter_5_pulley_reduced",)


def fit_sheave_friction_from_pairs(
    dataset: dict,
    anchors: np.ndarray,
    home_offsets_mm: Sequence[float],
    *,
    spring_k_multiplier: float = 1.0,
    use_noise_mean: bool = True,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
    winding_anchors: Optional[Sequence[Sequence[float]]] = None,
) -> Optional[Dict[str, float]]:
    """Sheave friction `Delta` (N per wheel) from matched-pair residual gaps.

    The two points of a pair share the setpoint and every force bias that does not depend on the
    direction of motion. Their residuals differ by the sheave loss on the torque-controlled lines,
    which reverses with the lines. `Delta` is the value that closes those gaps; the geometry
    only needs to be close. Gauss-Newton on the near-linear gaps, with outlying gaps dropped.

    The gaps also carry the line stretch at the pair's two tensions, so `Delta` moves with the
    assumed stiffness: `d_delta_d_log_ea_n` reports the change per unit of log(EA).
    Returns None without resolved pairs, on machines outside `SHEAVE_TOPOLOGY_VERIFIED`, or when
    the gaps do not depend on `Delta`.
    """
    pairs = matched_pairs(dataset)
    if not len(pairs):
        return None
    if str(dataset.get("machine_type")) not in SHEAVE_TOPOLOGY_VERIFIED:
        warnings.warn(f"matched pairs ignored: sheave topology of {dataset.get('machine_type')!r} is not verified")
        return None
    lengths = dataset_line_lengths(dataset, use_noise_mean=use_noise_mean)["lengths_mm"]
    swivel = swivel_geometry_from_m669((dataset.get("config") or {}).get("m669"), int(dataset["num_anchors"]))
    both = np.isfinite(lengths[pairs[:, 0]]) & np.isfinite(lengths[pairs[:, 1]])

    def solve(k_multiplier: float):
        stretch = dataset_stretch(
            dataset,
            spring_k_multiplier=k_multiplier,
            structural_compliance_mm_per_n=structural_compliance_mm_per_n,
            rope_stiffness_n=rope_stiffness_n, winding_anchors=winding_anchors,
        )
        if stretch is None:
            return None

        def gaps(delta: float) -> np.ndarray:
            r = consistency_residuals(anchors, lengths, home_offsets_mm,
                                      stretch=with_sheave_friction(stretch, delta), swivel=swivel)
            return np.where(both, r[pairs[:, 1]] - r[pairs[:, 0]], np.nan).ravel()

        delta, step = 0.0, 0.05
        kept = np.isfinite(gaps(0.0))
        for _ in range(4):
            gap = gaps(delta)
            slope = (gaps(delta + step) - gap) / step
            scale = max(1.4826 * float(np.median(np.abs(gap[kept] - np.median(gap[kept])))), MIN_RANGE_SCALE_MM)
            kept = (np.isfinite(gap) & np.isfinite(slope)
                    & (np.abs(gap - np.median(gap[np.isfinite(gap)])) <= REJECT_SCALES * scale))
            information = float(np.sum(slope[kept] ** 2))
            if not information > 0.0:
                warnings.warn("matched-pair gaps do not depend on sheave friction; Delta not fitted")
                return None
            delta = float(np.clip(delta - np.sum(gap[kept] * slope[kept]) / information, 0.0, SHEAVE_FRICTION_BOUND_N))
        sigma = float(np.sqrt(np.mean(gaps(delta)[kept] ** 2)))
        return delta, sigma, sigma / np.sqrt(information)

    fit = solve(spring_k_multiplier)
    stiffer = solve(spring_k_multiplier * 1.05) if fit is not None else None
    if stiffer is None:
        return None
    return {"sheave_friction_n": fit[0], "std_n": float(fit[2]), "num_pairs": int(len(pairs)),
            "gap_rms_mm": fit[1], "d_delta_d_log_ea_n": (stiffer[0] - fit[0]) / float(np.log(1.05))}


# Disturbed points sit tens of scales out, clean ones within a few. Anything from
# 8 to 15 rejects the same points on the robustness datasets.
REJECT_SCALES = 10.0
_REJECT_ROUNDS = 3


def robust_loss(kind: str, num_prior: int):
    """scipy loss: robust on range misfits, quadratic on the trailing Gaussian prior terms.

    A bounded loss on a prior would cap its cost, and an offset the poses cannot
    pin down would then run off and carry the anchors with it.
    """
    def rho(z: np.ndarray) -> np.ndarray:
        out = np.empty((3, z.size))
        if kind == "soft_l1":
            t = 1.0 + z
            out[0], out[1], out[2] = 2.0 * (np.sqrt(t) - 1.0), t ** -0.5, -0.5 * t ** -1.5
        else:
            out[0], out[1], out[2] = np.arctan(z), 1.0 / (1.0 + z ** 2), -2.0 * z / (1.0 + z ** 2) ** 2
        if num_prior:
            out[0, -num_prior:], out[1, -num_prior:], out[2, -num_prior:] = z[-num_prior:], 1.0, 0.0
        return out
    return rho


def point_friction_sensitivity(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    home_offsets_mm: Sequence[float],
    stretch: dict,
    *,
    swivel=None,
) -> Dict[str, np.ndarray]:
    """Static tension amplification ||dT/dF_sensor|| and stretch sensitivity ||dL/dF_sensor|| per point.

    Quantifies how strongly a 1 N directional friction error on the active torque-controlled
    sensor motor perturbs all line tensions and modeled elastic line lengths at each pose.
    """
    anchors = np.asarray(anchors, dtype=float)
    lengths_mm = np.asarray(lengths_mm, dtype=float)
    eff_swivel = swivel if swivel is not None else stretch.get("swivel")
    positions, _ = fit_point_positions(anchors, lengths_mm, home_offsets_mm, stretch=stretch, swivel=eff_swivel)
    dist, dirs = line_geometry(anchors, positions, swivel=eff_swivel)
    num_points = len(lengths_mm)
    dims = anchors.shape[1]
    measured = np.isfinite(lengths_mm)
    known, _ = span_forces(stretch, measured)
    balance = StaticEquilibrium.from_forces(known, stretch["weight"], dims)
    response = balance.response(dirs)
    sensors = np.asarray(stretch["sensors"], dtype=int)
    dT_dF = response[np.arange(num_points), :, dims + sensors]
    _, total = stretch["model"].span_compliance_components(dist)
    dL_dF = dT_dF * total
    return {
        "dT_dF_sensor": dT_dF,
        "dL_dF_sensor_mm_per_n": dL_dF,
        "tension_amplification": np.linalg.norm(dT_dF, axis=1),
        "stretch_sensitivity_mm_per_n": np.linalg.norm(dL_dF, axis=1),
        "sensor_force_n": np.asarray(stretch["forces"], dtype=float),
    }


def fit_pose_least_squares(
    dataset: dict,
    initial_anchors: np.ndarray,
    *,
    fit_home_offsets: bool,
    home_offset_prior_sigma_mm: float,
    use_noise_mean: bool = True,
    extra_initial_anchors: Sequence[np.ndarray] = (),
    fit_stretch_varpro: bool = False,
    varpro_allow_ripple: bool = True,
    varpro_fixed_ripple_period: Optional[int] = None,
    spring_k_multiplier: float = 1.0,
    sheave_friction_n: float = 0.0,
    structural_compliance_mm_per_n: Optional[Sequence[float]] = None,
    rope_stiffness_n: Optional[float] = None,
    winding_model: Optional[PosePhysicalModel] = None,
) -> Dict[str, object]:
    """Fit anchors, and home length offsets once the data determines them.

    Few sweeps can leave an offset free to trade against an anchor: three HP3
    sweeps that all hold D let D's height run to its bound for a slightly smaller
    misfit. So offsets are fitted only when their posterior standard deviation at
    the offset-free fit is below half the prior's, and dropped again if they land
    beyond two prior sigmas. `home_offsets_skipped` then says why.

    Pass `winding_model` to reuse a previous fit's winding geometry during a
    corrective refit. The candidate rope stiffness still controls material density.
    """
    struct_tuple = (
        tuple(float(c) for c in structural_compliance_mm_per_n)
        if structural_compliance_mm_per_n is not None
        else None
    )
    rope_ea_opt = (
        float(rope_stiffness_n)
        if rope_stiffness_n is not None and np.isfinite(rope_stiffness_n) and float(rope_stiffness_n) > 0.0
        else None
    )

    winding_anchors = winding_model.winding_anchors if winding_model is not None else None

    def _attach_model(result: Dict[str, object]) -> Dict[str, object]:
        varpro = result.get("varpro")
        model = PosePhysicalModel(
            spring_k_multiplier=float(spring_k_multiplier),
            fit_home_offsets=bool(result.get("fit_home_offsets", False)) and not result.get("home_offsets_skipped"),
            home_offset_prior_sigma_mm=float(home_offset_prior_sigma_mm),
            sheave_friction_n=float(result.get("sheave_friction_n", 0.0)),
            use_noise_mean=bool(use_noise_mean),
            fit_stretch_varpro=isinstance(varpro, dict),
            varpro_fixed_ripple_period=(varpro.get("ripple_period") if isinstance(varpro, dict) else varpro_fixed_ripple_period),
            structural_compliance_mm_per_n=struct_tuple,
            rope_stiffness_n=rope_ea_opt,
            winding_anchors=winding_anchors,
        )
        return {**result, "physical_model": model}

    def _maybe_varpro(result: Dict[str, object]) -> Dict[str, object]:
        attached = _attach_model(result)
        if not fit_stretch_varpro or not attached.get("stretch_corrected"):
            return attached
        from autocal.stretch_varpro import refine_pose_varpro
        refined = refine_pose_varpro(
            dataset,
            attached, observations, use_noise_mean=use_noise_mean,
            allow_ripple=varpro_allow_ripple, fixed_ripple_period=varpro_fixed_ripple_period,
            home_offset_prior_sigma_mm=home_offset_prior_sigma_mm,
        )
        return attached if refined is None else _attach_model(refined)

    stretch_options = dict(
        spring_k_multiplier=spring_k_multiplier, sheave_friction_n=sheave_friction_n,
        structural_compliance_mm_per_n=struct_tuple, rope_stiffness_n=rope_ea_opt,
    )
    stretch = dataset_stretch(dataset, winding_anchors=winding_anchors, **stretch_options)
    observations = PoseObservations.from_dataset(dataset, stretch, use_noise_mean=use_noise_mean)
    rigid = _fit_points(observations, initial_anchors, fit_home_offsets=False,
                        extra_initial_anchors=extra_initial_anchors, home_offset_prior_sigma_mm=home_offset_prior_sigma_mm)
    # Bootstrap the unknown position-controlled winding loads from an encoder fit.
    # Hold the resulting corrections fixed during the second fit and its information calculations.
    if winding_model is None and stretch is not None and stretch["model"].has_spool_physics and rigid["success"]:
        estimate = rigid["anchors"]
        refined_stretch = dataset_stretch(dataset, winding_anchors=estimate, **stretch_options)
        refined_obs = PoseObservations.from_dataset(dataset, refined_stretch, use_noise_mean=use_noise_mean)
        refined_fit = _fit_points(refined_obs, estimate, fit_home_offsets=False, extra_initial_anchors=(),
                                  home_offset_prior_sigma_mm=home_offset_prior_sigma_mm)
        if refined_fit["success"]:
            winding_anchors = tuple(map(tuple, estimate))
            observations, rigid = refined_obs, refined_fit
    if not fit_home_offsets:
        return _maybe_varpro(rigid)
    num_offsets = int(dataset["num_anchors"]) - int(dataset["dimensions"])
    info = pose_information(rigid["anchors"], observations.lengths_mm, machine_type=observations.machine_type,
                            sigma_mm=rigid["robust_scale_mm"], stretch=observations.stretch, swivel=observations.swivel)
    info[-num_offsets:, -num_offsets:] += np.eye(num_offsets) / home_offset_prior_sigma_mm ** 2
    offset_std = np.sqrt(np.diag(np.linalg.pinv(info))[-num_offsets:])
    if np.any(offset_std > 0.5 * home_offset_prior_sigma_mm):
        return _maybe_varpro({**rigid, "home_offsets_skipped": "undetermined"})
    home_strain = _home_strain(dataset, spring_k_multiplier=spring_k_multiplier) if observations.stretch is None else None
    fit = _fit_points(observations, initial_anchors, fit_home_offsets=True, home_strain=home_strain,
                      extra_initial_anchors=[*extra_initial_anchors, rigid["anchors"]],
                      home_offset_prior_sigma_mm=home_offset_prior_sigma_mm)
    if np.any(np.abs(fit["home_offsets_mm"][-num_offsets:]) > 2.0 * home_offset_prior_sigma_mm):
        return _maybe_varpro({**rigid, "home_offsets_skipped": "implausible"})
    if _at_far_bound(fit["anchors"], dataset) and not _at_far_bound(rigid["anchors"], dataset):
        return _maybe_varpro({**rigid, "home_offsets_skipped": "anchor at bound"})
    return _maybe_varpro({**fit, "home_offsets_skipped": None})


def _at_far_bound(anchors: np.ndarray, dataset: dict) -> bool:
    """An anchor coordinate on a workspace-sized bound, which no measurement put there."""
    machine_type, num_anchors, dimensions = str(dataset["machine_type"]), int(dataset["num_anchors"]), int(dataset["dimensions"])
    lower, upper = get_anchor_opt_bounds(machine_type, num_anchors, dimensions)
    vector = anchors_matrix_to_opt_vec(np.asarray(anchors, dtype=float), machine_type)
    # Near-zero bounds only fix the layout's sign convention.
    far = lambda bound: np.abs(bound) > 100.0
    return bool(np.any(far(lower) & (vector - lower < 1.0)) or np.any(far(upper) & (upper - vector < 1.0)))


def _fit_points(
    observations: PoseObservations,
    initial_anchors: np.ndarray,
    *,
    fit_home_offsets: bool,
    home_offset_prior_sigma_mm: float,
    extra_initial_anchors: Sequence[np.ndarray],
    home_strain=None,
    spool=None,
) -> Dict[str, object]:
    """Fit anchors, and optionally home length offsets, to all points of a sweep dataset.

    `spool` (spool_fit.SpoolTerms) adds spool parameters that regenerate every length
    from the recorded motor angles, with their own Gaussian priors.

    A soft-L1 pass sets the residual scale. A bounded arctan pass at three times that
    scale follows, so no bad point can pull harder than a fixed amount. Points whose
    misfit then exceeds `REJECT_SCALES` scales are dropped and the fit is repeated,
    which removes a line pushed aside for a few points as well as isolated glitches.
    Offsets carry a Gaussian prior of `home_offset_prior_sigma_mm`, which keeps them
    near zero when the poses cannot tell an offset from an anchor move.
    """
    machine_type, dimensions = observations.machine_type, observations.dimensions
    lengths, stretch, swivel = observations.lengths_mm, observations.stretch, observations.swivel
    num_anchors = lengths.shape[1]
    if not lengths.size or not np.all(np.sum(np.isfinite(lengths), axis=1) >= dimensions + 1):
        raise ValueError("Point fit requires finite measurements on at least one point")
    num_offsets = num_anchors - dimensions if fit_home_offsets else 0
    offset_lines = list(range(num_anchors - num_offsets, num_anchors))
    num_spool = 0 if spool is None else spool.start.size
    num_prior = num_offsets + (0 if spool is None else spool.num_prior)

    num_anchor_params = get_anchor_opt_bounds(machine_type, num_anchors, dimensions)[0].size
    spool_idx = num_anchor_params + num_offsets

    def unpack(x: np.ndarray):
        anchors = anchor_opt_vec_to_matrix(x[:num_anchor_params], machine_type, num_anchors, dimensions)
        offsets = np.zeros(num_anchors)
        if home_strain is not None:
            strain, extra_length = home_strain
            offsets[:3] = strain * (home_line_lengths(anchors[:3], swivel=None) + extra_length)
        offsets[offset_lines] = x[num_anchor_params:spool_idx]
        return anchors, offsets

    def residuals(x: np.ndarray, prior_scale: float, correct_stretch: bool = True, kept=None) -> np.ndarray:
        anchors, offsets = unpack(x)
        spool_x = x[spool_idx:]
        raw_used = lengths if spool is None else spool.lengths(spool_x)
        used = raw_used if kept is None else np.where(kept[:, None], raw_used, np.nan)
        offset_prior_weight = prior_scale / home_offset_prior_sigma_mm
        return np.concatenate([
            consistency_residuals(
                anchors, used, offsets,
                stretch=stretch if correct_stretch else None,
                swivel=swivel,
            ).ravel(),
            offsets[offset_lines] * offset_prior_weight,
            *([] if spool is None else [spool.prior(spool_x)]),
        ])

    def point_misfit(x: np.ndarray) -> np.ndarray:
        return np.linalg.norm(residuals(x, 0.0)[: lengths.size].reshape(lengths.shape), axis=1)

    # The same anchor bounds as the ellipse fit: they exclude mirrored layouts that
    # fit a small set of sweeps equally well.
    anchor_lb, anchor_ub = get_anchor_opt_bounds(machine_type, num_anchors, dimensions)
    spool_lb, spool_ub = (np.zeros(0), np.zeros(0)) if spool is None else (spool.lower, spool.upper)
    bounds = (np.concatenate([anchor_lb, np.full(num_offsets, -np.inf), spool_lb]),
              np.concatenate([anchor_ub, np.full(num_offsets, np.inf), spool_ub]))

    def solve(start_anchors: np.ndarray):
        anchor_start = ((anchor_lb + anchor_ub) / 2.0 if start_anchors is None else
                        anchors_matrix_to_opt_vec(np.asarray(start_anchors, dtype=float), machine_type))
        start = np.concatenate([
            np.clip(anchor_start, anchor_lb, anchor_ub),
            np.zeros(num_offsets),
            *([] if spool is None else [np.clip(spool.start, spool_lb, spool_ub)]),
        ])
        x_scale = np.concatenate([np.full(num_anchor_params, 100.0), np.ones(num_offsets),
                                  *([] if spool is None else [spool.x_scale])])
        if stretch is not None:
            # Far trial geometries can have singular static force systems. First
            # solve the well-behaved rigid problem, then refine its nearby fit.
            rigid = least_squares(residuals, start,
                args=(MIN_RANGE_SCALE_MM, False),
                bounds=bounds, x_scale=x_scale, loss=robust_loss("soft_l1", num_prior), f_scale=1.0)
            start = rigid.x
        first = least_squares(residuals, start, args=(MIN_RANGE_SCALE_MM,),
                              bounds=bounds, x_scale=x_scale, loss=robust_loss("soft_l1", num_prior), f_scale=1.0)
        kept = np.ones(len(lengths), dtype=bool)
        fit = first
        for _ in range(_REJECT_ROUNDS):
            # Bad points drag the previous fit and inflate every residual, so
            # measure the scale on the kept points of the latest fit.
            line_residuals = fit.fun[: lengths.size].reshape(lengths.shape)[kept][np.isfinite(lengths[kept])]
            scale = max(1.4826 * float(np.median(np.abs(line_residuals - np.median(line_residuals)))), MIN_RANGE_SCALE_MM)
            fit = least_squares(residuals, fit.x, args=(scale, True, kept),
                                bounds=bounds, x_scale=x_scale, loss=robust_loss("arctan", num_prior), f_scale=3.0 * scale)
            within = point_misfit(fit.x) <= REJECT_SCALES * scale
            # Too few points left means the fit, not the data, is bad.
            if np.array_equal(within, kept) or within.mean() < 0.5:
                break
            kept = within
        return fit, scale, kept

    solutions = [solve(start) for start in [initial_anchors, *extra_initial_anchors]]
    # Starts can estimate different scales. Compare them with one common arctan
    scale = min(solution[1] for solution in solutions)
    # objective, rather than rewarding a solution for choosing a smaller scale or
    # rejecting more points.
    def common_cost(solution):
        values = residuals(solution[0].x, scale)
        return float(np.sum(robust_loss("arctan", num_prior)((values / (3.0 * scale)) ** 2)[0]))
    converged = [solution for solution in solutions if solution[0].success]
    best, _, kept = min(converged or solutions, key=common_cost)
    anchors, offsets = unpack(best.x)
    per_point = point_misfit(best.x)
    return {
        "anchors": anchors,
        "spool_x": best.x[spool_idx:],
        "home_offsets_mm": offsets,
        "sheave_friction_n": stretch["sheave_friction_n"] if stretch is not None else 0.0,
        "rms_mm": float(np.sqrt(np.mean(per_point[kept] ** 2))),
        "robust_scale_mm": float(scale),
        "point_residuals_mm": per_point,
        "rejected_points": np.flatnonzero(~kept),
        "num_points": int(lengths.shape[0]),
        "fit_home_offsets": bool(fit_home_offsets),
        "home_offsets_skipped": None,
        "stretch_corrected": stretch is not None,
        "success": bool(best.success),
        "status": int(best.status),
        "message": str(best.message),
    }
