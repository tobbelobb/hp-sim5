"""Offline, caller-driven calibration. No machine connection or command transport."""
from dataclasses import astuple, dataclass
from math import isfinite
from operator import index

from ._native import ffi, library


def _action(kind, value):
    label = ffi.typeof(f"hp_{kind}_action").elements[value]
    return label.removeprefix(f"HP_{kind.upper()}_").lower()


@dataclass(frozen=True)
class EdgeReport:
    action: str
    trials: int
    request_n: float | None
    edge_n: float | None
    maximum_travel_deg: float
    slope_deg_per_n: float | None
    peak_deg_per_n: float


class EdgeSearch:
    """Search for a sustained fall in incremental travel over increasing forces."""

    def __init__(self, *, start_n, cap_n, factor=1.4, fraction=.5, minimum_travel_deg=.5,
                 drift_limit_deg=1.5, max_trials=120):
        self._lib = library()
        self._state = ffi.new("hp_edge_search *")
        if not 1 <= index(max_trials) <= 0xffffffff:
            raise ValueError("Expected a positive 32-bit trial limit")
        cfg = ffi.new("hp_edge_config *", [start_n, cap_n, factor, fraction,
                                          minimum_travel_deg, drift_limit_deg, max_trials])
        if self._lib.hp_edge_start(self._state, cfg[0]) == self._lib.HP_EDGE_INVALID:
            raise ValueError("Invalid edge-force search limits")

    @property
    def report(self) -> EdgeReport:
        s = self._state
        return EdgeReport(_action("edge", s.action), s.trials,
                          s.request_n if s.action == self._lib.HP_EDGE_TRIAL else None,
                          s.edge.force_n if s.action == self._lib.HP_EDGE_FOUND else None,
                          s.max_travel_deg, s.slope_deg_per_n if s.has_slope else None, s.peak_deg_per_n)

    def update(self, travel_deg, *, moved, fixed_drift_deg) -> EdgeReport:
        self._lib.hp_edge_update(self._state, travel_deg, int(bool(moved)), fixed_drift_deg)
        return self.report

    def cancel(self) -> EdgeReport:
        self._lib.hp_edge_cancel(self._state)
        return self.report


@dataclass(frozen=True)
class ProbeReading:
    drive_deg: float
    sensor_deg: float
    drive_sigma_deg: float
    sensor_sigma_deg: float


@dataclass(frozen=True)
class ProbeReport:
    action: str
    target_mm: float | None
    sensor_response_deg: float | None


class SpoolProbe:
    """Check local coupling at one preload, with caller-approved targets."""

    def __init__(self, *, start_mm, away_mm, toward_mm, drive_mm_per_deg,
                 sigma_floor_deg, drive_tolerance_mm=0., initial: ProbeReading | None = None):
        self._lib = library()
        self._state = ffi.new("hp_spool_probe *")
        cfg = ffi.new("hp_probe_config *", [start_mm, away_mm, toward_mm, drive_mm_per_deg,
                                            sigma_floor_deg, drive_tolerance_mm])
        baseline = ffi.NULL if initial is None else ffi.new("hp_probe_reading *", astuple(initial))
        if self._lib.hp_probe_start(self._state, cfg[0], baseline) == self._lib.HP_PROBE_INVALID:
            raise ValueError("Invalid spool probe limits")

    @property
    def report(self) -> ProbeReport:
        s = self._state
        return ProbeReport(_action("probe", s.action),
                           s.target_mm if self._lib.hp_probe_pending(s) else None,
                           s.inward_deg if isfinite(s.inward_deg) and s.action in
                           (self._lib.HP_PROBE_ACCEPT, self._lib.HP_PROBE_REJECT) else None)

    def update(self, reading: ProbeReading) -> ProbeReport:
        r = ffi.new("hp_probe_reading *", astuple(reading))
        self._lib.hp_probe_update(self._state, r[0])
        return self.report

    def cancel(self) -> ProbeReport:
        self._lib.hp_probe_cancel(self._state)
        return self.report
