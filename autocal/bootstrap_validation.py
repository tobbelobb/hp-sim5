"""Cross-check refined geometry on the independent constant-force bootstrap paths."""
from __future__ import annotations

import numpy as np

from autocal.anchor_uncertainty import trusted_history_mask
from autocal.pose_fit import MIN_RANGE_SCALE_MM, PosePhysicalModel, consistency_residuals, dataset_line_lengths
from autocal.stiffness_acceptance import CORRECTIVE_REFIT_FAILED


def bootstrap_path_errors(dataset, plan):
    """Median range inconsistency per path with the candidate's geometry and accepted flex.

    These points share the encoder origin but never enter the refined fit. Only
    the per-point effector pose is solved here. One long sweep gets one vote.
    """
    model = plan.get("physical_model")
    if not isinstance(model, PosePhysicalModel) or plan.get("fit_model") != "point":
        return None
    if (plan.get("measured_stiffness") or {}).get(CORRECTIVE_REFIT_FAILED):
        return None
    observations = dataset_line_lengths(dataset, use_noise_mean=model.use_noise_mean)
    lengths = observations["lengths_mm"]
    if len(dataset["sweeps"]) < 3 or not len(lengths):
        return None
    dof = np.isfinite(lengths).sum(axis=1) - dataset["dimensions"]
    try:
        stretch = model.stretch_inputs(dataset, require_pose_evidence=False)
        if stretch is None or np.any(dof <= 0):
            return None
        residual = consistency_residuals(plan["anchors"], lengths, plan["home_offsets_mm"], stretch=stretch)
        # Normalize for spare measured lines. Missing lines have zero residual.
        errors = np.linalg.norm(residual, axis=1) / np.sqrt(dof)
    except (np.linalg.LinAlgError, ArithmeticError):
        # A singular solve or arithmetic failure removes this candidate's
        # validation score. Recording and shape errors still reach the caller.
        return None
    if not np.all(np.isfinite(errors)):
        return None
    groups = observations["sweep_index"]
    if len(np.unique(groups)) != len(dataset["sweeps"]):
        return None
    return [float(np.median(errors[groups == i])) for i in range(len(dataset["sweeps"]))]


def _worse_predictions(errors, reference):
    delta = np.asarray(errors) - reference
    standard_error = np.std(delta, ddof=1) / np.sqrt(len(delta))
    return np.mean(delta) > max(MIN_RANGE_SCALE_MM, standard_error)


def corroborated_checkpoint(history):
    """Retain a trusted active fit when two later acquisitions predict the rough paths worse.

    Failed or divergent jackknives disqualify a fit for application. A divergent
    fit can still reveal that acquisition is degrading independent predictions.
    Among indistinguishable earlier predictions, prefer the fit least sensitive
    to removing one sweep, breaking exact ties in favor of the newest fit.
    """
    if len(history) < 3:
        return None
    previous, current = history[-2:]
    if (previous.get("bootstrap_path_errors_mm") is None or current.get("bootstrap_path_errors_mm") is None
            or current["iteration"] != previous["iteration"] + 1):
        return None
    uncertainties = [row.get("anchor_uncertainty_mm") for row in history]
    trusted = trusted_history_mask(uncertainties)
    eligible = [i for i, row in enumerate(history[:-2])
                if row["iteration"] > 1 and trusted[i] and uncertainties[i] is not None
                and row.get("bootstrap_path_errors_mm") is not None]
    if not eligible:
        return None
    best = min(eligible, key=lambda i: np.mean(history[i]["bootstrap_path_errors_mm"]))
    reference = np.asarray(history[best]["bootstrap_path_errors_mm"])
    if not all(_worse_predictions(row["bootstrap_path_errors_mm"], reference) for row in (previous, current)):
        return None
    comparable = [i for i in eligible if not _worse_predictions(history[i]["bootstrap_path_errors_mm"], reference)]
    return min(comparable, key=lambda i: (uncertainties[i], -i))
