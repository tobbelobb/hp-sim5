"""Report loading and unloading observations without changing the firmware fit."""

import numpy as np

from autocal.compliance import estimate_compliance_scale, has_compliance_probes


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


def estimate_compliance_diagnostics(dataset, anchors, home_offsets_mm=None):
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
        branch: estimate_compliance_scale(dataset, anchors, home_offsets_mm, branch=branch)
        for branch in branches
    }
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
                est = estimate_compliance_scale(subset, anchors, home_offsets_mm, branch=branch)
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
    return {
        **estimates, "primary_cycles": len(cycles), "companion_cycles": paired_cycles,
        "cycles": cycles,
        "conditional_material_estimates": {
            "elastic_stiffness_n": estimates["unloading"]["stiffness_n"] if estimates["unloading"] else None,
            "hysteretic_fraction_across_probes": _spread(conditional_fractions),
            "assumption": "loading saturated and retained strain frozen during unloading",
        },
        "material_parameters_identifiable": False,
        "identifiability_limit": "single settled reading per level leaves recovery and force-history effects unresolved",
    }
