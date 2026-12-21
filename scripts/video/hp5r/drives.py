"""Generate signed, clocked stepper voices from the HP5r shaft recordings.

The five simulated drum encoders and simulated loads control the synthesis.
This 1:1, 200-full-step drive model reuses the timbre of Makers. The machine
resonances and bearings are illustrative. No microphone recording is implied.
"""

import csv
from pathlib import Path
import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.signal import butter, sosfilt

RATE = 48000
DRUMS = tuple("Spool" + k for k in "ABCDI")
FRAME_COLUMNS = ("frame", "sim_step", "recording_s", "sample", *(f"{k}_rev_s" for k in DRUMS))


def write_frames_csv(path, steps, dt, rps, *, fps=25, extra_columns=(), extra_rows=None):
    """Write the shared per-frame timing and shaft-speed table."""
    if not fps or fps < 1 or RATE % fps:
        raise ValueError(f"Frame rate {fps} must evenly divide {RATE}")
    stride = RATE // fps
    with Path(path).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([*FRAME_COLUMNS, *extra_columns])
        for i, step in enumerate(steps):
            tail = extra_rows[i] if extra_rows is not None else ()
            writer.writerow([i + 1, int(step), int(step) * dt, i * stride, *rps[i], *tail])


def drives(meta, data):
    """Sample native speeds before making footage selections. Units are rev/s and N."""
    angles = np.column_stack([data[f"encoders/default/{k}/angle_rad"].ravel() for k in DRUMS])
    rps = np.gradient(angles, meta["dt"], axis=0) / (2 * np.pi)
    loads = np.zeros_like(angles)
    for path in meta["paths"]:
        key = "cable_forces/default/" + path["name"]
        loads[:, DRUMS.index(path["links"][0])] += data[key][:, 0]
    return rps, loads


def ease(x):
    x = np.clip(x, 0.0, 1.0)
    return (3.0 - 2.0 * x) * x * x


def band(x, lo, hi):
    return sosfilt(butter(2, [lo, hi], fs=RATE, btype="bandpass", output="sos"), x, axis=0)


def voice(rps, load, mic, index, rng):
    """Synthesize one shaft. The velocity is signed through a reversal."""
    x = np.arange(len(rps)) / RATE
    phase = cumulative_trapezoid(rps, dx=2 * np.pi / RATE, initial=0.0)
    speed = abs(rps)
    torque = np.clip(load * 0.03 / 1.52, 0, 1)
    # A two-phase 200-step motor has 50 electrical cycles per revolution.
    angle = (
        phase * 50
        + 0.62 * np.arcsin(torque)
        + 0.13 * np.sin(phase * 2 + 0.23 * index)
        + 0.075 * np.sin(phase + index)
        + rng.uniform(0, 2 * np.pi)
    )
    signal = np.zeros_like(angle)
    for k, level in [
        (1, 0.31),
        (2, 0.57),
        (4, 0.68),
        (6, 0.096),
        (8, 0.262),
        (12, 0.159),
        (16, 0.103),
        (20, 0.071),
        (24, 0.05),
        (32, 0.038),
        (40, 0.022),
        (48, 0.018),
    ]:
        rolloff = ease((17250 - speed * 50 * k) / 6250)
        color = (0.76 + 0.89 * torque) if k >= 8 else (0.90 + 0.42 * torque)
        signal += (
            color
            * level
            * rolloff
            * np.sin(k * angle + 0.28 * np.sin(0.509 * k + index) + 0.14 * np.sin(angle))
        )
    y = band(signal, 49, 10800)
    center = 731 + 57 * index
    y += 0.57 * band(y, 0.913 * center, 1.076 * center) + 0.32 * band(y, 2250, 3560)
    y += band((torque + 0.17) * np.sin(16 * angle + 0.31), 1550, 4800) * 0.148
    for low, high, amplitude in [
        (1130, 7700, 0.018 + 0.011 * speed),
        (175, 724, 0.066 * np.sqrt(speed)),
    ]:
        hiss = band(rng.standard_normal(len(y)), low, high)
        y += amplitude * hiss / max(1e-8, np.sqrt(np.mean(hiss**2)))
    gain = ease(speed / 0.162) * (0.405 + 0.595 * np.minimum(1, speed / 2.09) ** 0.51)
    gain *= ease(x / 0.012) * ease((x[-1] - x) / 0.021)
    gain *= (0.85 + 0.20 * mic[:, 0]) ** (-0.56)
    pan = 0.66 * mic[:, 1]
    return (gain * y)[:, None] * np.sqrt(np.column_stack((1 - pan, 1 + pan)))


def synthesize(speeds, loads, steps, cuts, microphone=None, fps=25, seed=74557):
    """Time-compress the mechanical events, preserving native process pitch.

    Cuts are zero-based, end-exclusive frame boundaries including the first
    and last. Every frame samples the same solver step as Blender. Interpolate
    the underlying *native* signals, never through an edit or across a seek.
    A hold retains the last speed through the final exposure within a take.
    """
    steps = np.asarray(steps)
    cuts = np.asarray(cuts)
    if (
        steps.ndim != 1
        or steps.dtype.kind not in "iu"
        or not len(steps)
        or min(steps) < 0
        or max(steps) >= len(speeds)
        or not fps
        or RATE % fps
        or fps < 1
        or cuts.ndim != 1
        or cuts.dtype.kind not in "iu"
        or len(cuts) < 2
        or cuts[0] != 0
        or cuts[-1] != len(steps)
        or min(np.diff(cuts)) <= 0
    ):
        raise ValueError("Invalid frame plan")
    if (
        speeds.ndim != 2
        or speeds.shape != loads.shape
        or speeds.shape[1] != len(DRUMS)
        or not np.isfinite(speeds).all()
        or not np.isfinite(loads).all()
        or np.any(loads < 0)
    ):
        raise ValueError("Expected native rates and nonnegative line loads for five shafts")
    if microphone is None:
        microphone = np.zeros((len(steps), len(DRUMS), 2))
    if (
        microphone.shape != (len(steps), len(DRUMS), 2)
        or not np.isfinite(microphone).all()
        or np.any(microphone[..., 0] < 0)
        or np.any(abs(microphone[..., 1]) > 1.001)
    ):
        raise ValueError("Expected frame distance and stereo direction per shaft")
    block = RATE // fps
    rng = np.random.default_rng(seed)
    y = np.zeros((len(steps) * block, 2))
    frame_rates = np.empty((len(steps), len(DRUMS)))
    for a, b in zip(cuts, cuts[1:]):
        if np.any(np.diff(steps[a:b]) <= 0):
            raise ValueError("Supply forward motion between cuts")
        frames = np.arange(b - a)
        x = np.arange((b - a) * block) / block
        tick = np.interp(x, frames, steps[a:b])
        lo = np.floor(tick).astype(int)
        hi = np.minimum(lo + 1, len(speeds) - 1)
        alpha = tick - lo
        for j in range(len(DRUMS)):
            rate = speeds[lo, j] * (1 - alpha) + speeds[hi, j] * alpha
            load = loads[lo, j] * (1 - alpha) + loads[hi, j] * alpha
            mic = np.column_stack([np.interp(x, frames, f) for f in microphone[a:b, j].T])
            frame_rates[a:b, j] = rate[::block]
            y[a * block : b * block] += voice(rate, load, mic, j, rng) * (0.94 if j == 4 else 1.0)
    if not np.array_equal(frame_rates, speeds[steps]):
        raise ValueError("Motor and image clocks diverged")
    return y, frame_rates
