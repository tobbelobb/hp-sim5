"""One-way transverse response for film, adapted from Cobalt's signals.spans.

Free-span endpoints remain constrained to the mechanical recording. This is
a shallow-sag display model. It estimates the shape between the endpoints
and never adds forces, spool payout or motor noise to the recording.
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class String:
    density: float = 0.00062  # kg / m, film estimate
    drag: float = 18.0  # s^-1
    quadratic_drag: float = 85.0  # m^-1
    gravity: float = 9.81  # m / s^2
    minimum_span: float = 0.35  # m, short internal runs use their contact geometry


def transverse(ends, rest, force, rigidity, dt, model=String()):
    """Return one midpoint displacement in metres for each step and span.

    Pass a continuous run of native samples, including the lead-in. Between
    contacts interpolate as a chord plus x*sin(pi*u). The force is unilateral.
    A slack line has no transverse restoring force until the elastic length
    of the bent path consumes the available slack. Deep loops are out of scope.
    """
    ends = np.asarray(ends, float)
    rest = np.asarray(rest, float)
    force = np.asarray(force, float)
    ea = np.broadcast_to(np.asarray(rigidity, float), rest.shape[1:])
    if (
        rest.ndim != 2
        or len(rest) < 3
        or ends.shape != rest.shape + (2, 3)
        or force.shape != rest.shape
        or not 0 < dt <= 0.02
        or not all(np.isfinite(v).all() for v in (ends, rest, force, ea))
        or np.any(force < 0)
        or np.any(rest <= 0)
        or np.any(ea <= 0)
        or not all(math.isfinite(x) for x in vars(model).values())
        or model.density <= 0
        or min(model.drag, model.quadratic_drag, model.minimum_span) < 0
    ):
        raise ValueError("Expected consecutive native samples and positive SI parameters")
    a, b = ends[:, :, 0], ends[:, :, 1]
    length = np.linalg.norm(b - a, axis=-1)
    if np.any(length < 1e-6):
        raise ValueError("Coincident contacts")
    active = length.max(axis=0) >= model.minimum_span
    result = np.zeros_like(a)
    if not active.any():
        return result
    length = length[:, active]
    slack = np.maximum(0, rest[:, active] - length) / length
    if np.any(slack > 0.01):
        raise ValueError("Deep slack requires a distributed line model")
    axis = (b[:, active] - a[:, active]) / length[..., None]
    midpoint = 0.5 * (a[:, active] + b[:, active])
    acceleration = np.gradient(np.gradient(midpoint, dt, axis=0), dt, axis=0)
    # First Fourier coefficient of uniform gravity minus the acceleration
    # of the linearly interpolated endpoint frame.
    load = (np.array([0.0, 0.0, -model.gravity]) - acceleration) * (4 / math.pi)
    frequency = (math.pi / length) ** 2 / model.density
    strain_factor = (math.pi / (2 * length)) ** 2
    ea = ea[active]
    force = force[:, active]
    x = np.zeros_like(axis[0])
    v = x.copy()
    steps = math.ceil(dt / 0.002)
    h = dt / steps
    for i in range(1, len(length)):
        normal = axis[i]
        for _ in range(steps):
            strain = (x * x).sum(axis=1) * strain_factor[i]
            tension = np.maximum(0, force[i] + ea * (strain - slack[i]))
            k = (frequency[i] * tension)[:, None]
            damping = model.drag + model.quadratic_drag * np.linalg.norm(v, axis=1, keepdims=True)
            v = (v + h * (load[i] - k * x)) / (1 + h * damping + h * h * k)
            v -= normal * (v * normal).sum(axis=1, keepdims=True)
            x += h * v
            x -= normal * (x * normal).sum(axis=1, keepdims=True)
        result[i, active] = x
    if not np.isfinite(result).all() or np.any(
        np.linalg.norm(result[:, active], axis=2) > 0.08 * length
    ):
        raise ValueError("Large deflection exceeds the first-mode approximation")
    return result


def bend(ends, mode, samples=25):
    """Sample the transverse mode. Preserve each exact contact point."""
    if samples < 3 or samples % 2 == 0:
        raise ValueError("Need an odd sample count including the midpoint")
    u = np.linspace(0, 1, samples)[:, None]
    shape = np.sin(math.pi * u)
    shape[[0, -1]] = 0
    return ends[..., 0:1, :] * (1 - u) + ends[..., 1:2, :] * u + mode[..., None, :] * shape
