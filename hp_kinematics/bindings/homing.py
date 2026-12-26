"""Offline access to the firmware homing controller for straight lines."""

from dataclasses import dataclass
from enum import IntEnum
from operator import index

import numpy as np

from ._native import ffi, library


class HomingStatus(IntEnum):
    RUNNING = 0
    DONE = 1
    FAILED = 2


class HomingError(IntEnum):
    OK = 0
    BAD_CONFIG = 1
    STUCK_SLACK = 2
    RUNAWAY = 3
    NOT_MOVING = 4
    NO_FIT = 5
    OBSTRUCTED = 6
    TOO_LATE = 7


@dataclass(frozen=True)
class HomingReport:
    status: HomingStatus
    error: HomingError
    ticks: int
    touched: bool
    force_n: np.ndarray
    pos_mm: np.ndarray
    tension_n: np.ndarray
    fit_rms_mm: float
    spread: float


class Homing:
    """One independent homing run. The caller supplies readings and owns time and I/O."""

    def __init__(self):
        self._lib = library()
        instance = self._lib.hp_host_homing_new()
        if instance == ffi.NULL:
            raise MemoryError("Could not allocate a homing instance")
        self._instance = ffi.gc(instance, self._lib.hp_host_homing_free)
        self._count = 0
        self.error = HomingError.OK

    def start(self, lines, *, weight_n: float, min_n: float, max_n: float, reach_mm: float) -> HomingError:
        """Reset for an (N, 10) table.

        Columns are XYZ anchor (mm), origin length (mm), payout per motor turn
        and squared turn, stretch intercept and slope, rotor mass (kg) and
        final hold force (N). The controller validates the values and geometry.
        """
        table = np.require(lines, dtype=np.float32, requirements=["C", "A"])
        if table.ndim != 2 or table.shape[1] != 10:
            raise ValueError("Expected one row of ten values per line")
        self.error = HomingError(self._lib.hp_host_homing_start(
            self._instance, len(table), ffi.from_buffer("const float[]", table),
            weight_n, min_n, max_n, reach_mm))
        self._count = 0 if self.error else len(table)
        return self.error

    def tick(self, encoder_turns, elapsed_ticks: int = 1) -> HomingReport:
        """Advance from a reading per line. Each elapsed tick represents 20 ms."""
        if not self._count:
            raise RuntimeError("Start homing with a valid configuration before ticking")
        turns = np.require(encoder_turns, dtype=np.float32, requirements=["C", "A"])
        if turns.shape != (self._count,):
            raise ValueError(f"Expected {self._count} encoder readings")
        elapsed = index(elapsed_ticks)
        if not 0 <= elapsed <= 0xffffffff:
            raise ValueError("elapsed_ticks must fit an unsigned 32-bit counter")
        report = ffi.new("hp_host_report *")
        if not self._lib.hp_host_homing_tick(
                self._instance, self._count, ffi.from_buffer("const float[]", turns), elapsed, report):
            raise RuntimeError("Homing state and encoder counts disagree")
        self.error = HomingError(report.error)
        return HomingReport(
            HomingStatus(report.status), self.error, report.ticks, bool(report.touched),
            np.frombuffer(ffi.buffer(report.force_n), np.float32, self._count).copy(),
            np.frombuffer(ffi.buffer(report.pos_mm), np.float32).copy(),
            np.frombuffer(ffi.buffer(report.tension_n), np.float32, self._count).copy(),
            report.fit_rms_mm, report.spread)


def turns_from_origin(mm_per_turn: float, mm_per_turn2: float, mm: float) -> float:
    return library().hp_host_turns_from_origin(mm_per_turn, mm_per_turn2, mm)
