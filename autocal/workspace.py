"""Grow acquisition from completed fixed-target probes, without a scene model."""
from __future__ import annotations

import numpy as np


def exploration_grid(dataset: dict, count: int):
    """One measured excursion beyond each anchor's observed fixed-target range.

    Size tuning supplies an initial step, not a permanent workspace boundary.
    Subsequent successful sweeps extend the next range; failed/empty sweeps do
    not. Predicted geometry and force feasibility are checked by the planner.
    """
    values = [[0.0] for _ in range(int(dataset["num_anchors"]))]
    for sweep in dataset.get("sweeps", []):
        # Sphere-mesh records hold a drive line, not a circle sweep's fixed target.
        if not sweep.get("data_points") or (sweep.get("metadata") or {}).get("mesh"):
            continue
        for anchor, delta in zip(sweep["fixed_anchors"], sweep["fixed_lengths"]):
            if np.isfinite(delta):
                values[int(anchor)].append(float(delta))
    step = (dataset.get("config") or {}).get("max_travel_mm")
    if not isinstance(step, (int, float)) or not np.isfinite(step) or step <= 0:
        step = max(abs(value) for axis in values for value in axis)
    if step <= 0:
        step = max((abs(float(point[key])) for sweep in dataset.get("sweeps", [])
                    for point in sweep.get("data_points", []) for key in ("l_drive", "l_sensor")
                    if point.get(key) is not None and np.isfinite(point[key])), default=0.0)
    if step <= 0:
        raise ValueError("Workspace exploration needs a positive tuned excursion or a completed fixed-target probe")
    bounds = {axis: (min(observed) - step, max(observed) + step)
              for axis, observed in enumerate(values)}
    edges = [edge for pair in bounds.values() for edge in pair]
    grid = np.unique(np.r_[np.linspace(min(edges), max(edges), max(3, int(count))),
                           0.0, edges])
    return grid.tolist(), bounds


def joint_grid(dataset, count=7):
    """Bisect an unsuccessful extension of the shared upper-line range.

    All the joint paths hold the upper line. Shortening it too far can
    leave too little coupled travel across several choices of lower line.
    Keep probing between the last success and the closest failed excursion.
    A rejection inside the measured range says nothing about either edge.
    """
    deltas, bounds = exploration_grid(dataset, count)
    from autocal.sweep_types import MachineConfig, MachineType
    carrying = MachineConfig.from_type(MachineType(dataset["machine_type"])).carrying_anchors
    if not carrying:
        return deltas, bounds
    top = carrying[-1]

    def upper_lengths(rows):
        return [float(length) for row in rows
                for axis, length in zip(row["fixed_anchors"], row["fixed_lengths"]) if axis == top]

    observed = [0., *upper_lengths(s for s in dataset["sweeps"] if s.get("data_points"))]
    shortest, longest = min(observed), max(observed)
    rejected = upper_lengths(dataset.get("acquisition_rejections", []))
    low, high = bounds[top]
    for value in rejected:
        if value < shortest:
            low = max(low, (shortest + value) / 2)
        if value > longest:
            high = min(high, (longest + value) / 2)
    # A sequence of failed bisections can consume every remaining attempt.
    # After three, reserve the rest of the budget for the interior. An
    # extreme reached at constant force may itself fail under a profile.
    if sum(value < shortest for value in rejected) >= 3:
        low = shortest * .75
    if sum(value > longest for value in rejected) >= 3:
        high = longest * .75
    if (low, high) != bounds[top]:
        bounds[top] = low, high
        deltas = sorted({*deltas, low, high})
    return deltas, bounds
