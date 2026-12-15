"""Shared defaults for the production CLI and the isolated research job launcher."""

JOINT_MACHINES = ("slideprinter", "hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced")
DENSE_POINTS = 10
JOINT_POINTS = 4
JOINT_ATTEMPTS = 8
MIN_PROFILED_PATHS = 3


class JointBudgetExhausted(ValueError):
    """No validated fit was reached within the allotted profiled attempts."""
