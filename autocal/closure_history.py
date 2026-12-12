"""Fit-only corrections from the same encoder history as the joint range fit."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from autocal.spool_replay import _trace_force_context
from autocal.stretch_varpro import _encoder_phases
from autocal.swivel_pulley import home_line_lengths


LOADING_S = .25
RECOVERY_S = 60.
RETAINED_SCALE_SIGMA = .35


def retained_extension_mm(span_mm, strain, time_ms):
    """First-order change of active rest length per unit delayed strain fraction.

    A load cycle at fixed length can recover fully. A cycle that loads a long
    span and unloads a short one leaves a net change. Integrate L d(strain).
    No delayed deformation is assigned to stored coils.

    The moment of a load change between encoder reads is unresolved. Average
    predictions from two causal histories, holding either endpoint across
    each elapsed interval. Both estimates stop at the current read.
    """
    dt = np.diff(time_ms) / 1000.
    if not np.all(np.isfinite(dt) & (dt >= 0)):
        raise ValueError("Joint load history needs ordered, finite timestamps")
    # Fast loading and minute-scale recovery are response assumptions. Only
    # their shared amplitude is estimated. Keep the two states independent.
    rates = -np.expm1(-dt[:, None] / np.array([LOADING_S, RECOVERY_S]))
    state = np.zeros((2, strain.shape[1]))
    increments = np.zeros_like(span_mm, dtype=float)
    for i, (load, recover) in enumerate(rates):
        change = strain[i:i + 2] - state
        step = change * np.where(change > 0, load, recover)
        state += step
        increments[i + 1] = (span_mm[i] * step[0] + span_mm[i + 1] * step[1]) / 2
    return np.cumsum(increments, axis=0)


def _retained_column(dataset, seed, stretch, limits):
    """Use a common trace clock up to the last fitted read, including pullouts."""
    trace, forces, _ = _trace_force_context(dataset, anchors=seed)
    if not np.all(trace.row_ends > 0):
        return None
    end = int(trace.row_ends.max())
    times = trace.time_ms[:end]
    if not np.all(np.isfinite(times)):
        return None
    # A hardware collector can span several processes using the same clock.
    # A clock change or reset between sessions leaves the gap unknown.
    sessions = np.count_nonzero(trace.session_starts < end)
    if sessions > 1:
        clocks = {segment.get("clock") for segment in dataset["spool_trace"][:sessions]}
        starts = trace.session_starts[1:sessions]
        if len(clocks) != 1 or None in clocks or np.any(times[starts] < times[starts - 1]):
            return None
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
    return retained_extension_mm(span, strain, times)[trace.row_ends - 1]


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
