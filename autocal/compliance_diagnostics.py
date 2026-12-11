"""Report loading and unloading observations without changing the firmware fit."""

import numpy as np

from autocal.compliance import estimate_compliance_scale, has_compliance_probes
from autocal.compliance_sysid import identify_compliance_system


def _spread(values):
    if not values:
        return None
    return {
        "count": len(values),
        "median": float(np.median(values)),
        "std": float(np.std(values, ddof=1)) if len(values) > 1 else None,
        "range": [min(values), max(values)],
    }


def _return_residual(probe, mm_per_degree):
    levels = probe.get("levels", [])
    if len(levels) < 3 or levels[0].get("force_n") != levels[-1].get("force_n"):
        return None
    try:
        start = np.asarray(levels[0]["mu_deg"], dtype=float)
        end = np.asarray(levels[-1]["mu_deg"], dtype=float)
    except (KeyError, TypeError, ValueError):
        return None
    if start.shape != mm_per_degree.shape or end.shape != mm_per_degree.shape:
        return None
    delta = (end - start) * mm_per_degree
    if not np.all(np.isfinite(delta)):
        return None
    return delta.tolist()


def estimate_compliance_diagnostics(dataset, anchors, home_offsets_mm=None, *, winding_anchors=None):
    """Report observable branch slopes and the assumptions behind their material proxies.

    A single force-cycle protocol cannot separate retained strain, friction,
    cogging and changing winding history. The inferred material parameters are
    conditional on saturated loading and effectively frozen strain on unloading.
    Neither condition can be inferred from a single settled sample per level.
    """
    if not has_compliance_probes(dataset):
        return None
    scale = np.asarray((dataset.get("config") or {}).get("mm_per_degree", []), dtype=float)
    branches = ("loading", "unloading")
    estimates = {
        branch: estimate_compliance_scale(
            dataset, anchors, home_offsets_mm, branch=branch, use_transient_elastic=False, winding_anchors=winding_anchors,
        )
        for branch in branches
    }
    sysid = identify_compliance_system(dataset, anchors, home_offsets_mm, winding_anchors=winding_anchors)
    cycles = []
    paired_cycles = 0
    for sweep in dataset["sweeps"]:
        probes = [
            probe for probe in (sweep.get("metadata") or {}).get("compliance_probes") or []
            if isinstance(probe, dict) and "sensor_anchor" in probe
        ]
        paired_cycles += sum(probe.get("phase_role") == "antiphase" for probe in probes)
        for primary in probes:
            if primary.get("phase_role") == "antiphase":
                continue
            group = [primary] + [
                probe for probe in probes
                if primary.get("pair_id") and probe.get("pair_id") == primary["pair_id"]
                and probe.get("direction") == primary.get("direction") and probe.get("phase_role") == "antiphase"
            ]
            subset = {**dataset, "sweeps": [{**sweep, "metadata": {"compliance_probes": group}}]}
            cycle = {
                "sweep_id": sweep.get("id"), "sensor_anchor": primary["sensor_anchor"],
                "held_anchors": primary.get("held_anchors"), "direction": primary.get("direction"),
                "return_residual_mm": _return_residual(primary, scale),
            }
            for branch in branches:
                est = estimate_compliance_scale(
                    subset, anchors, home_offsets_mm, branch=branch, use_transient_elastic=False, winding_anchors=winding_anchors,
                )
                cycle[f"{branch}_stiffness_n"] = est["stiffness_n"] if est else None
            if cycle["loading_stiffness_n"] and cycle["unloading_stiffness_n"]:
                cycle["conditional_hysteretic_fraction"] = (
                    cycle["unloading_stiffness_n"] / cycle["loading_stiffness_n"] - 1.0
                )
            cycles.append(cycle)
    for branch in branches:
        if estimates[branch]:
            estimates[branch]["between_probe_stiffness_n"] = _spread([
                c[f"{branch}_stiffness_n"] for c in cycles if c[f"{branch}_stiffness_n"] is not None
            ])
    conditional_fractions = [c["conditional_hysteretic_fraction"] for c in cycles
                             if "conditional_hysteretic_fraction" in c]
    has_sysid = sysid is not None and sysid.get("elastic_stiffness_n") is not None
    return {
        **estimates,
        "primary_cycles": len(cycles),
        "companion_cycles": paired_cycles,
        "cycles": cycles,
        **({"system_identification": sysid} if sysid is not None else {}),
        "conditional_material_estimates": {
            "apparent_elastic_stiffness_n": (
                sysid["elastic_stiffness_n"]
                if has_sysid
                else (estimates["unloading"]["stiffness_n"] if estimates["unloading"] else None)
            ),
            "elastic_stiffness_n": (
                sysid["elastic_stiffness_n"]
                if has_sysid
                else (estimates["unloading"]["stiffness_n"] if estimates["unloading"] else None)
            ),
            "hysteretic_fraction_across_probes": _spread(conditional_fractions),
            "assumption": (
                "Apparent exponential step-transient decomposition (confounds cable creep with "
                "pulley bearing friction, motor dynamics, held-motor motion, and loading history)"
                if has_sysid
                else "loading saturated and retained strain frozen during unloading"
            ),
        },
        "material_parameters_identifiable": False,
        "identifiability_limit": (
            "exponential step transients confound cable creep with pulley bearing friction, "
            "motor dynamics, command latency, and uncontrolled inter-probe loading history"
            if has_sysid
            else "single settled reading per level leaves recovery and force-history effects unresolved"
        ),
    }
