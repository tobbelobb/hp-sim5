"""Fit-only corrections from the same encoder history as the joint range fit."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from autocal.joint_travel import JointTravel
from autocal.spool_replay import _trace_force_context
from autocal.swivel_pulley import home_line_lengths


def _encoder_phases(dataset, use_noise_mean):
    n = int(dataset["num_anchors"])
    rows = [(i, point) for i, sweep in enumerate(dataset.get("sweeps", [])) for point in sweep.get("data_points", [])]
    angles = np.full((len(rows), n), np.nan)
    for row, (_, point) in enumerate(rows):
        raw = point.get("mu") if use_noise_mean else None
        if raw is None:
            raw = point.get("raw_angles_deg")
        if raw is not None and len(raw) == n:
            angles[row] = np.deg2rad(np.asarray(raw, dtype=float))
    return angles, np.array([i for i, _ in rows], dtype=int)


LOADING_S = .25
RECOVERY_S = 60.
RETAINED_SCALE_SIGMA = .35


def retained_extension_mm(span_mm, strain, time_ms, eval_rows=None, eval_time_ms=None):
    """First-order change of active rest length per unit delayed strain fraction.

    A load cycle at fixed length can recover fully. A cycle that loads a long
    span and unloads a short one leaves a net change. Integrate L d(strain).
    No delayed deformation is assigned to stored coils.

    The moment of a load change between encoder reads is unresolved. Average
    predictions from two causal histories, holding either endpoint across
    each elapsed interval. Both estimates stop at the current read.

    By default the result is reported at every read. With `eval_rows` and
    `eval_time_ms`, it is reported at each given time instead. The input
    of row `eval_rows[q]` is held from that row's read until `eval_time_ms[q]`.
    The trace skips reads where neither angle nor command changes, so a
    settled measurement can come well after its last stored read.
    """
    dt = np.diff(time_ms) / 1000.
    if not np.all(np.isfinite(dt) & (dt >= 0)):
        raise ValueError("Joint load history needs ordered, finite timestamps")
    # Fast loading and minute-scale recovery are response assumptions. Only
    # their shared amplitude is estimated. Keep the two states independent.
    taus = np.array([LOADING_S, RECOVERY_S])
    rates = -np.expm1(-dt[:, None] / taus)
    state = np.zeros((2, strain.shape[1]))
    states = np.zeros((len(span_mm), *state.shape))
    increments = np.zeros_like(span_mm, dtype=float)
    for i, (load, recover) in enumerate(rates):
        change = strain[i:i + 2] - state
        step = change * np.where(change > 0, load, recover)
        state += step
        states[i + 1] = state
        increments[i + 1] = (span_mm[i] * step[0] + span_mm[i + 1] * step[1]) / 2
    extension = np.cumsum(increments, axis=0)
    if eval_rows is None:
        return extension
    rows = np.asarray(eval_rows, dtype=int)
    dwell = (np.asarray(eval_time_ms, dtype=float) - time_ms[rows]) / 1000.
    if not np.all(np.isfinite(dwell) & (dwell >= 0)):
        raise ValueError("Joint load history needs each evaluation after its stored read")
    # Both histories saw the same constant input since the stored read.
    change = strain[rows, None] - states[rows]
    rate = -np.expm1(-dwell[:, None, None] / np.where(change > 0, taus[0], taus[1]))
    return extension[rows] + span_mm[rows] * (change * rate).mean(axis=1)


# The collector names its trace clock. Data points name only its kind.
def _point_clock_matches(point, trace_clock):
    source = point.get("clock_source")
    return (source == "wall") == (trace_clock == "collector.Date.now") and source in ("wall", "simulation")


def _measurement_time_ms(point):
    """Middle of the encoder averaging window, else the start of settled sampling."""
    start, end = point.get("noise_clock_start_ms"), point.get("noise_clock_end_ms")
    if isinstance(start, (int, float)) and isinstance(end, (int, float)) and end >= start:
        return (start + end) / 2
    time = point.get("clock_time_ms")
    return float(time) if isinstance(time, (int, float)) else np.nan


def _retained_column(dataset, seed, stretch, limits):
    """Use a common trace clock up to each measurement time, including pullouts."""
    points = [(sweep, point) for sweep in dataset.get("sweeps", []) for point in sweep.get("data_points", [])]
    trace, forces, _ = _trace_force_context(dataset, points, anchors=seed, travel=JointTravel.from_dataset(dataset))
    if not np.all(trace.row_ends > 0):
        return None
    end = int(trace.row_ends.max())
    times = trace.time_ms[:end]
    if not np.all(np.isfinite(times)):
        return None
    # A hardware collector can span several processes using the same clock.
    # A clock change or reset between sessions leaves the gap unknown.
    sessions = np.count_nonzero(trace.session_starts < end)
    segments = {segment.get("session_id"): segment for segment in dataset["spool_trace"]}
    if sessions > 1:
        clocks = {segment.get("clock") for segment in dataset["spool_trace"][:sessions]}
        starts = trace.session_starts[1:sessions]
        if len(clocks) != 1 or None in clocks or np.any(times[starts] < times[starts - 1]):
            return None
    # Evaluate at the measurement, not the last stored read. A stationary
    # settle-and-sample dwell stores no reads but lets the load response move.
    rows = trace.row_ends - 1
    measured = np.array([_measurement_time_ms(point) for _, point in points])
    clocks_match = [_point_clock_matches(point, segments[point["spool_trace_session"]].get("clock"))
                    for _, point in points]
    if not (all(clocks_match) and np.all(np.isfinite(measured))):
        return None
    # A measurement precedes the next stored read of its session. A noise
    # read stored inside the averaging window can postdate its middle. Hold
    # that row's input from then on.
    session_of = np.searchsorted(trace.session_starts, np.arange(len(trace.time_ms)), side="right") - 1
    has_next = trace.row_ends < len(trace.time_ms)
    following = np.minimum(trace.row_ends, len(trace.time_ms) - 1)
    has_next &= session_of[following] == session_of[rows]
    measured = np.where(has_next, np.minimum(measured, trace.time_ms[following]), measured)
    measured = np.maximum(measured, times[rows])
    model = stretch["model"]
    home = home_line_lengths(seed, swivel=stretch["swivel"])
    guy = np.asarray(model.guy_wire_lengths) / model.mechanical_advantage
    span = home + trace.lengths_mm[:end] + guy
    if not np.all(np.isfinite(span) & (span > 0)):
        return None
    # Bound ill-conditioned static solves during transits. The proxy starts
    # unloaded before the first resolved load. Storage stays on its own basis.
    bounded = np.clip(np.nan_to_num(forces[:end], nan=0.), 0., limits)
    strain = model.proximal_strand_tension_matrix(bounded) / model.rope_stiffness_n()
    return retained_extension_mm(span, strain, times, rows, measured)


@dataclass(frozen=True)
class ClosureHistory:
    """Optional columns, evaluated once per fit at the frozen winding seed."""

    retained_mm: np.ndarray | None = None
    phase_rad: np.ndarray | None = None

    @classmethod
    def from_dataset(cls, dataset, seed, stretch, *, use_noise_mean):
        config = dataset["config"]["m666_before_data_collection"]
        phase = retained = None
        if config.get("J") is not None:
            # One electrical cycle every four full steps. Fit both quadratures
            # independently per motor so the encoder zero can be arbitrary.
            angles, _ = _encoder_phases(dataset, use_noise_mean)
            steps = np.broadcast_to(np.asarray(config["J"], dtype=float), (len(seed),))
            if np.all(np.isfinite(angles)) and np.all(np.isfinite(steps) & (steps > 0)):
                phase = angles * (steps / 4)

        if dataset.get("spool_trace") and config.get("X") is not None:
            limits = np.broadcast_to(np.asarray(config["X"], dtype=float), (len(seed),))
            if np.all(np.isfinite(limits) & (limits > 0)):
                retained = _retained_column(dataset, seed, stretch, limits)
        return cls(retained, phase)

    def prior_sigmas(self, force_sigma):
        sigmas = []
        if self.retained_mm is not None:
            sigmas.append(RETAINED_SCALE_SIGMA)
        if self.phase_rad is not None:
            sigmas.extend([2 * force_sigma] * (2 * self.phase_rad.shape[1]))
        return sigmas

    def supported(self, estimate, covariance, force_sigma):
        """Select effects before validation, using their joint local evidence.

        Compare the Gaussian posterior density at zero with the prior density
        there. The volume penalty prevents fitting noise with a whole bank of
        motor harmonics. This is a local approximation with frozen pose weights.
        A negative delayed response puts the constrained optimum at zero.
        """
        if not len(estimate):
            return self
        sigmas = self.prior_sigmas(force_sigma)
        signal = estimate @ np.linalg.solve(covariance, estimate)
        sign, log_volume = np.linalg.slogdet(covariance)
        if sign <= 0 or not np.isfinite(signal + log_volume):
            raise np.linalg.LinAlgError("Invalid history covariance")
        if signal + log_volume <= 2 * np.log(sigmas).sum():
            return ClosureHistory()
        if self.retained_mm is not None and estimate[0] < 0:
            return ClosureHistory(phase_rad=self.phase_rad)
        return self

    def phase_columns(self, response):
        """Map each motor's command discrepancy to all affected measured ranges."""
        if self.phase_rad is None:
            return []
        phase = self.phase_rad[:, None, :]
        return [response * np.sin(phase), response * np.cos(phase)]
