"""Shared defaults for the production CLI and the isolated research job launcher."""

JOINT_MACHINES = ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced")
DENSE_POINTS = 10
JOINT_ATTEMPTS = 8
MIN_PROFILED_PATHS = 3


def joint_points(machine_type):
    """Positions per direction. Reeved lines need extra coverage under high friction."""
    return 6 if machine_type == "hangprinter_5_pulley_reduced" else 4


class JointBudgetExhausted(ValueError):
    """No validated fit was reached within the allotted profiled attempts."""
