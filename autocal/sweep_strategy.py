"""Shared defaults and precision helpers for the joint closure CLI and job launcher."""
import numpy as np

JOINT_MACHINES = ("slideprinter", "hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced")
DENSE_POINTS = 10
JOINT_POINTS = 4
JOINT_ATTEMPTS = 8
MIN_PROFILED_PATHS = 3

PRECISION_PRESETS_MM = {"low": 5.0, "medium": 1.0, "high": 0.5}
DEFAULT_PRECISION = "medium"
STABLE_STEP_MM = PRECISION_PRESETS_MM[DEFAULT_PRECISION]


def resolve_precision_mm(value: object) -> float:
    """Resolve --precision preset ('low', 'medium', 'high') or numeric mm."""
    if value is None:
        return STABLE_STEP_MM
    if isinstance(value, str):
        key = value.strip().lower()
        if key in PRECISION_PRESETS_MM:
            return PRECISION_PRESETS_MM[key]
        try:
            parsed = float(key)
        except ValueError as exc:
            presets = ", ".join(f"{name}={mm:g}mm" for name, mm in PRECISION_PRESETS_MM.items())
            raise ValueError(f"Expected {presets}, or a nonnegative distance in mm; got {value!r}") from exc
    else:
        try:
            parsed = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"Expected a finite nonnegative distance in mm; got {value!r}") from exc
    if not np.isfinite(parsed) or parsed < 0.0:
        raise ValueError(f"Convergence target must be a finite nonnegative distance in mm; got {value!r}")
    return parsed


class JointBudgetExhausted(ValueError):
    """No validated fit was reached within the allotted profiled attempts."""
