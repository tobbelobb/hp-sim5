"""Generate repeatable textile and lathe maps in physical dimensions."""

from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter

OUT = Path(__file__).resolve().parents[3] / "output/filament/maps"
OUT.mkdir(exist_ok=True, parents=True)
rng = np.random.default_rng(42)


def save(name, f):
    arr = (np.clip(f, 0, 1) * 255 + 0.5).astype("uint8")
    Image.fromarray(arr[::-1]).save(OUT / (name + ".png"))


def noise(shape, blur):
    field = gaussian_filter(rng.normal(size=shape), blur, mode="wrap")
    return field / field.std()


def normal(h, w, l):
    dx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) * (h.shape[1] / (w * 2))
    dy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) * (h.shape[0] / (l * 2))
    n = np.stack((-dx, -dy, np.ones_like(h)), axis=2)
    return n / np.linalg.norm(n, axis=2, keepdims=True) * 0.5 + 0.5


def textile():
    # Eight counter-wound carriers, each containing several fine filaments.
    # A full wrap covers 4.90 mm. Sixteen picks repeat every 31.68 mm.
    w, h = 320, 2304
    v, u = np.mgrid[:h, :w] / np.array([h, w])[:, None, None]
    x = 4 * u + 16 * v + 0.012 * noise(v.shape, (12, 6))
    y = 4 * u - 16 * v + 0.012 * noise(v.shape, (16, 8))

    def yarn(field, cross, hand):
        index = np.rint(field)
        phase = field - index
        crown = np.clip(1 - 4 * phase * phase, 0, 1) ** 0.6
        over = hand * np.cos(np.pi * (cross - index))
        fibril = 2 * np.pi * phase
        micro = (np.cos(fibril * 5 + 0.4 * np.sin(fibril * 4)) + np.sin(fibril * 9)) * 0.0039
        height = 0.055 * crown + 0.038 * over + micro + 0.0018 * rng.normal(size=v.shape)
        tone = (
            np.where(index % 4 == 0, 1.08, 0.96) if hand > 0 else np.where(index % 4 == 1, 0.86, 1)
        )
        tone = tone * (0.59 + 0.34 * crown + 0.09 * over + 27 * micro)
        # One darker tracer inside a bundle, with short contrasting yarns.
        tracer = (index % 4 == 1) * (phase > -0.12) * (phase < 0.33) * (hand < 0)
        trace = (index % 4 == 2) * (phase > 0.03) * (phase < 0.32) * (hand > 0)
        color = np.array([0.855, 0.57, 0.267]) * tone[:, :, None]
        color[tracer] *= [0.52, 0.39, 0.39]
        color[trace] *= [1.11, 1.28, 1.88]
        rough = 0.42 - 0.075 * over + 0.04 * noise(v.shape, (2, 1))
        return height, color, rough

    a, al, ar = yarn(x, y, 1)
    b, bl, br = yarn(y, x, -1)
    mix = np.clip((a - b) * 140 + 0.5, 0, 1)
    height = np.maximum(a, b)
    color = al * mix[:, :, None] + bl * (1 - mix[:, :, None])
    color *= np.clip(
        0.95
        + height * 1.25
        + 0.073 * noise(v.shape, (0.7, 0.45))
        + 0.046 * noise(v.shape, (13, 6)),
        0.59,
        1.18,
    )[:, :, None]
    save("flax", color)
    save("silk", normal(height, 2 * np.pi * 0.78, 31.68))
    save("dressing", ar * mix + br * (1 - mix))


def face():
    n = 1024
    y, x = (np.mgrid[:n, :n] + 0.5) / n * 16 - 8
    r = np.hypot(x, y)
    a = np.arctan2(y, x)
    stock = noise(x.shape, 1.1)
    rings = np.sin(r * 110 + 0.22 * stock) + 0.55 * np.sin(r * 235) + 0.38 * np.sin(r * 43)
    stain = noise(x.shape, 16)
    radial = np.sin(113 * a + 0.6 * r) + np.cos(231 * a + 0.12 * r)
    tone = (
        0.78
        + 0.038 * rings
        + 0.012 * stock
        + 0.016 * stain
        + 0.011 * radial
        + 0.035 * np.cos(a * 3 + 1.6)
    )
    height = 0.0007 * rings + 0.0007 * stock + 0.00023 * radial
    rough = 0.28 + 0.022 * stain + 0.024 * rings + 0.013 * stock + 0.033 * np.sin(4 * a + r * 0.3)
    color = np.array([0.91, 0.944, 0.976]) * tone[:, :, None]
    for rad, w in [(4.42, 0.093), (4.68, 0.027), (6.92, 0.045), (7.13, 0.027)]:
        k = np.exp(-(((r - rad) / w) ** 2))
        height -= 0.034 * k
        color *= (1 - 0.64 * k)[:, :, None]
    for _ in range(43):
        start = rng.uniform(-3.14, 3.14)
        k = np.exp(
            -(((a - start + (r - 6) * rng.uniform(-0.2, 0.2)) / 0.005) ** 2)
            - ((r - rng.uniform(4.5, 7.3)) / 0.65) ** 2
        )
        height -= 0.004 * k
        rough += 0.17 * k
    # Small centre-punch marks beside a lacquer witness mark.
    for angle, rad, size in [
        (0.37, 5.75, 0.39),
        (0.55, 5.75, 0.25),
        (2.18, 5.9, 0.33),
        (-1.91, 5.65, 0.29),
    ]:
        p = np.hypot(x - rad * np.cos(angle), y - rad * np.sin(angle)) / size
        height -= 0.132 * np.clip(1 - p * p, 0, 1)
        color *= (1 - 0.88 * np.clip((1 - p) * 11, 0, 1))[:, :, None]
        rough += 0.29 * np.clip(1.15 - p, 0, 1)
    k = np.clip((0.062 - abs(a - 0.115 + 0.005 * stock + 0.01 * stain)) * 100, 0, 1) * np.clip(
        (r - 4.91) * 12, 0, 1
    )
    k *= np.clip((7.76 - r) * 18, 0, 1)
    height += k * 0.018
    rough = rough * (1 - k) + 0.49 * k
    color = color * (1 - k[:, :, None]) + np.array([0.95, 0.41, 0.091]) * k[:, :, None]
    save("turning", color)
    save("grit", rough)
    save("toolmarks", normal(height, 16, 16))
    save("oxide", 0.94 - 0.7 * k)


if __name__ == "__main__":
    textile()
    face()
