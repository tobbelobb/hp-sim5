"""Fit cable closure errors with correlated uncertainty in the applied loads.

A command error on one winch redistributes tension through all the held lines.
Project its full range response through the same pose elimination as the geometry.
The result is a small covariance block per pose, including when spare ranges
are missing. A single weight per block bounds the influence of a disturbed pose.
"""
from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares

from autocal.closure_history import ClosureHistory
from autocal.pose_fit import HOME_OFFSET_PRIOR_SIGMA_MM, MIN_RANGE_SCALE_MM, REJECT_SCALES, PosePhysicalModel
from autocal.joint_travel import joint_ranges
from autocal.range_information import geometric_jacobian, project_pose_orthogonal
from autocal.range_model import fit_point_positions, load_response
from autocal.swivel_pulley import home_line_lengths, line_geometry
from autocal.theoretical_ellipse import (
    anchor_opt_vec_to_matrix, anchors_matrix_to_opt_vec, get_anchor_opt_bounds,
)

PRIOR_K_SIGMA = 0.35


class RecoverableFitError(ValueError):
    """The current measurements cannot support a fit. A new path may help."""


def fit_seed(dataset, seed, *, use_noise_mean):
    """Bounded pose-eliminated bootstrap, without home or force nuisances.

    Start rigid to avoid singular load systems far from the machine. Estimate
    winding loads once from the first elastic solution, then hold them fixed.
    The rough check independently differences the full corrected distances.
    """
    machine = dataset["machine_type"]
    n, d = seed.shape
    lengths = joint_ranges(dataset, use_noise_mean=use_noise_mean)["lengths_mm"]
    measured = np.isfinite(lengths)
    if not len(lengths) or np.any(measured.sum(axis=1) <= d):
        raise ValueError("Too few measured lines to check the initial geometry")
    bounds = get_anchor_opt_bounds(machine, n, d)
    x = np.clip(anchors_matrix_to_opt_vec(seed, machine), *bounds)
    model = PosePhysicalModel(fit_home_offsets=False, use_noise_mean=use_noise_mean)
    stretch = model.stretch_inputs(dataset, require_pose_evidence=False)
    if stretch is None:
        raise ValueError("Joint calibration requires configured compliance and recorded commands")
    swivel = stretch["swivel"]

    def evaluate(vector, *, derivatives=False):
        nonlocal cached_vector, cached_pose
        anchors = anchor_opt_vec_to_matrix(vector, machine, n, d)
        # SciPy requests the residual and Jacobian separately at accepted steps.
        # Reuse only an exact match within this load phase.
        if cached_vector is None or not np.array_equal(vector, cached_vector):
            cached_pose = fit_point_positions(anchors, lengths, np.zeros(n), stretch=loads, swivel=swivel)
            cached_vector = vector.copy()
        positions, absolute = cached_pose
        if derivatives:
            jac, _ = geometric_jacobian(anchors, positions, measured, machine, 0, swivel=swivel)
            return jac.reshape(-1, len(vector))
        distance = line_geometry(anchors, positions, swivel=swivel)[0]
        return np.where(measured, distance - absolute, 0.).ravel()

    for phase in ("rigid", "elastic", "winding"):
        if phase == "winding":
            model = PosePhysicalModel(fit_home_offsets=False, use_noise_mean=use_noise_mean,
                                      winding_anchors=tuple(map(tuple, anchors)))  # noqa: F821 - assigned by the preceding elastic phase
            stretch = model.stretch_inputs(dataset, require_pose_evidence=False)
        cached_vector = cached_pose = None
        loads = None if phase == "rigid" else stretch
        fit = least_squares(evaluate, x, bounds=bounds, jac=lambda v: evaluate(v, derivatives=True),
                            loss="soft_l1", f_scale=1. if loads is None else .1, max_nfev=80)
        x = fit.x
        anchors = anchor_opt_vec_to_matrix(x, machine, n, d)
    errors = np.linalg.norm(fit.fun.reshape(lengths.shape), axis=1)
    return dict(anchors=anchors, success=fit.success, physical_model=model, point_residuals_mm=errors,
                robust_scale_mm=max(MIN_RANGE_SCALE_MM, float(np.median(errors))),
                rms_mm=float(np.sqrt(np.mean(errors**2))))


def closure_system(anchors, offsets, lengths, stretch, machine, force_sigma, history):
    """Residual, local derivatives and covariance for each range vector."""
    measured = np.isfinite(lengths)
    positions, absolute = fit_point_positions(anchors, lengths, offsets, stretch=stretch)
    loads = load_response(anchors, positions, measured, stretch)
    residual = np.where(measured, loads.distances_mm - absolute, 0.)
    geometry, direction = geometric_jacobian(
        anchors, positions, measured, machine, len(anchors) - anchors.shape[1], swivel=stretch["swivel"],
    )
    # Match the unilateral tension law used by the loaded range inversion.
    tension = np.maximum(0., loads.nominal_n)
    compliance = np.where(tension > 0., loads.total_mm_per_n, 0.)
    response = project_pose_orthogonal(direction, measured, loads.per_command * compliance[:, :, None])
    # A shared relative extension error can be caused by either stiffness
    # or force realization. It changes no material coordinates or firmware EA.
    rope_extension = loads.rope_mm_per_n * tension
    model = stretch["model"]
    if model.has_home_tension:
        # The encoder counts from a loaded span. Varying the shared rope
        # stiffness also varies that reference, independent of support flex
        # and of the tension used to wind the initial drum material.
        home = home_line_lengths(anchors, swivel=stretch["swivel"])
        home_rope, _ = model.span_compliance_components(home[None, :], reference_ea_n=model.effective_stiffness_n(0))
        rope_extension -= home_rope * model._arrays_for(len(home))["t_home"]
    span = [rope_extension[:, :, None]]
    if history.retained_mm is not None:
        span.append(history.retained_mm[:, :, None])
    extension = project_pose_orthogonal(direction, measured, np.concatenate(span, axis=2))
    effects = np.concatenate([extension, *history.phase_columns(response)], axis=2)
    jacobian = np.concatenate((geometry, -effects), axis=2)
    covariance = MIN_RANGE_SCALE_MM**2 * np.eye(len(anchors)) + force_sigma**2 * response @ response.transpose(0, 2, 1)
    return residual, jacobian, covariance


def fit_closures(dataset, seed, *, use_noise_mean=True, physical_model=None):
    """Refine a checked seed. Condition the result on encoder scale and winding priors."""
    machine = dataset["machine_type"]
    if not np.all(np.isfinite(seed)):
        raise ValueError("Joint calibration requires a finite geometry seed")
    ranges = joint_ranges(dataset, use_noise_mean=use_noise_mean)
    lengths, groups = ranges["lengths_mm"], ranges["sweep_index"]
    model = physical_model or PosePhysicalModel(use_noise_mean=use_noise_mean, winding_anchors=tuple(map(tuple, seed)))
    stretch = model.stretch_inputs(dataset, require_pose_evidence=False)
    if stretch is None:
        raise ValueError("Joint calibration requires configured compliance and recorded commands")
    tuning = dataset["config"].get("force_tuning") or {}
    force_sigma = .25 * float(tuning.get("force_mid_n") or 0.)
    measured = np.isfinite(lengths).sum(axis=1)
    if not np.isfinite(force_sigma) or force_sigma <= 0 or np.any(measured <= seed.shape[1]):
        raise ValueError("Missing force scale or spare ranges")
    if not np.all(np.isfinite([stretch["weight"], stretch["passive"]])):
        raise ValueError("Joint calibration requires finite gravity and passive force inputs")
    history = ClosureHistory.from_dataset(dataset, np.asarray(model.winding_anchors), stretch,
                                          use_noise_mean=use_noise_mean)
    # Only numerical failures of the fit can be retried. Reconstructing the
    # winding history and validating the observations must succeed first.
    try:
        return _solve_closures(machine, seed, lengths, groups, stretch, force_sigma, history)
    except np.linalg.LinAlgError as error:
        raise RecoverableFitError(f"Joint anchor solve failed: {error}") from error


def _solve_closures(machine, seed, lengths, groups, stretch, force_sigma, history):
    n, d = seed.shape
    lower, upper = get_anchor_opt_bounds(machine, n, d)
    k = len(lower)
    # Coordinates, then independent home intercepts, then fit-only effects.
    g = k + n - d
    sigmas = np.array([HOME_OFFSET_PRIOR_SIGMA_MM] * (n - d)
                      + [PRIOR_K_SIGMA, *history.prior_sigmas(force_sigma)])
    x = np.r_[anchors_matrix_to_opt_vec(seed, machine), np.zeros(len(sigmas))]
    prior = np.diag(np.r_[np.zeros(k), 1 / sigmas**2])
    for iteration in range(55):
        anchors = anchor_opt_vec_to_matrix(x[:k], machine, n, d)
        offsets = np.r_[np.zeros(d), x[k:g]]
        residual, jac, covariance = closure_system(anchors, offsets, lengths, stretch, machine, force_sigma, history)
        residual += jac[:, :, g:] @ x[g:]
        precision = np.linalg.inv(covariance)
        squared = np.einsum("pi,pij,pj->p", residual, precision, residual)
        weights = 1 / np.sqrt(1 + squared / 2.5**2)
        # Let the bounded fit settle before removing isolated gross errors.
        # Keep every row in the load trace, path predictions and inlier count.
        # A bad path is evidence against the fit, not a set of bad points.
        errors_mm = np.linalg.norm(residual, axis=1)
        rejected = errors_mm > REJECT_SCALES * max(MIN_RANGE_SCALE_MM, np.median(errors_mm))
        if iteration >= 3:
            for group in np.unique(groups[rejected]):
                rows = groups == group
                if rejected[rows].mean() >= .5:
                    rejected[rows] = False
            weights[rejected] = 0.
        weighted = jac.transpose(0, 2, 1) @ precision * weights[:, None, None]
        info = weighted @ jac
        gradient = np.einsum("pki,pi->pk", weighted, residual)
        normal = info.sum(axis=0) + prior
        step = np.linalg.solve(normal, gradient.sum(axis=0) + prior @ x)
        if np.max(np.abs(step)) < 1e-4 and (iteration >= 3 or not rejected.any()):
            break
        x -= step
    else:
        raise RecoverableFitError("Joint anchor fit did not converge")

    covariance = np.linalg.inv(normal)
    optional = slice(g + 1, None)
    supported = history.supported(x[optional], covariance[optional, optional], force_sigma)
    if supported is not history:
        # Each refit removes at least one group of effects. Never choose a
        # model by whether it would pass a path check.
        return _solve_closures(machine, seed, lengths, groups, stretch, force_sigma, supported)

    # Omit each physical path as a block. Solve the reduced normal equations
    # directly so directions lost with that path cannot disappear in a pseudoinverse.
    shifts = []
    fold_std = []
    errors = []
    for group in np.unique(groups):
        keep = groups != group
        reduced = info[keep].sum(axis=0)
        # A regularizer can conceal a geometric direction supplied by just
        # one path. Require independent information even without offset priors.
        eigen = np.linalg.eigvalsh(reduced[:g, :g])
        if eigen[0] <= eigen[-1] * 1e-12:
            raise RecoverableFitError("Geometry depends on a single measurement path")
        inverse = np.linalg.inv(reduced + prior)
        fold_std.append(float(np.sqrt(np.diag(inverse)[:k]).max()))
        delta = inverse @ (gradient[keep].sum(axis=0) + prior @ x)
        shifts.append(float(np.max(np.abs(delta[:k]))))
        predicted = residual[~keep] - jac[~keep] @ delta
        errors.append(float(np.median(np.linalg.norm(predicted, axis=1))))
    std = np.sqrt(np.diag(covariance))
    checks = dict(max_std_mm=float(max(std[:k])), max_fold_std_mm=max(fold_std),
                  path_shifts_mm=shifts, path_errors_mm=errors,
                  max_shift_mm=max(shifts), max_path_error_mm=max(errors),
                  effective_extension_scale=float(1 + x[g]), extension_scale_std=float(std[g]),
                  rms_mm=float(np.sqrt(np.mean(np.sum(residual**2, axis=1)))),
                  point_errors_mm=errors_mm.tolist(), rejected_points=np.flatnonzero(rejected).tolist(),
                  point_errors_sigma=np.sqrt(np.maximum(0., squared)).tolist(),
                  inlier_fraction=float(np.mean(squared <= 5**2)),
                  points=len(groups), sweeps=len(shifts))
    if history.retained_mm is not None:
        checks.update(retained_extension_scale=float(x[g + 1]), retained_extension_std=float(std[g + 1]))
    if history.phase_rad is not None:
        amplitude = np.hypot(x[-2 * n:-n], x[-n:])
        commanded = np.isfinite(stretch["known"]).any(axis=0)
        commanded[stretch["sensors"]] = True
        checks["phase_amplitude_n"] = [float(a) if used else None for a, used in zip(amplitude, commanded)]
    if (np.any(x[:k] <= lower) or np.any(x[:k] >= upper) or not np.all(np.isfinite(x))
            or not np.all(np.isfinite([*std, *fold_std, *shifts, *errors]))
            or np.any(np.abs(offsets) > 2 * HOME_OFFSET_PRIOR_SIGMA_MM)):
        raise ValueError("Invalid anchor, offset or uncertainty in joint fit")
    return anchors, offsets, checks
