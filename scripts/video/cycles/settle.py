"""Small-strain viscous stack model for the HP5r clay print, in build coordinates.

Each horizontal column carries its neighbours' share of the print. Integrate
layer compression under the changing head of clay, then accumulate the
downward surface velocities from the bed up. Only a deposited interface can
move. A fresh layer thus fills the extra space left below the fixed toolpath.
"""

from pathlib import Path
import numpy as np
from scipy.ndimage import gaussian_filter as blur
from scipy.spatial import cKDTree


STEP = 6.0  # mm
X0, Y0 = -636.0, -444.0
HOUR = 3600.0
RHO = 1920.0  # kg/m3, assumed
ETA = 2.45e7  # effective initial compressive viscosity in Pa s, visual parameter
HEIGHT = np.r_[5.0, np.full(55, 10.0)]


def raster(take):
    ids = np.flatnonzero(take["ext"])
    pts = take["tip"][ids] * 1000.0
    layer = np.rint((pts[:, 2] - 5.0) / 10.0).astype(int)
    assert np.all(np.diff(layer) >= 0) and set(layer) == set(range(56))
    y, x = np.mgrid[Y0 : -Y0 + STEP : STEP, X0 : -X0 + STEP : STEP]
    xy = np.stack((x, y), -1)
    born, fill = [], []
    for k in range(len(HEIGHT)):
        use = layer == k
        # The nearest depositing sample owns the column. A smooth footprint
        # distributes each bead's weight to adjoining support columns.
        dist, j = cKDTree(pts[use, :2]).query(xy, workers=6)
        born.append(ids[use][j] * float(take["dt"]))
        fill.append(blur(np.clip(0.5 + ((5.1 if k == 0 else 5.85) - dist) / STEP, 0, 1), 0.84))
    print(len(ids), "extruding samples,", len(HEIGHT), "layers", flush=True)
    return np.stack(born), np.stack(fill)


def heterogeneous(shape):
    rng = np.random.default_rng(2645)

    def field(sz):
        a = blur(rng.standard_normal(shape), sz)
        return a / a.std()

    # Correlate viscosity along runs and between adjacent courses.
    return np.clip(1 + 0.26 * field((6, 7, 7)) + 0.13 * field((1.3, 2.4, 2.4)), 0.48, 1.66)


def increment(age, weight, unit, compliance, fill, dt):
    """Return local compression and interface drop (mm) over one time step.

    Arrays run from bottom to top. Negative age means a future deposit.
    Weight and unit are the load in pascals for occupied and full cells.
    Compliance includes both the layer height and the inverse viscosity.
    """
    live = age >= 0
    mass = weight * live
    over = np.cumsum(mass[::-1], axis=0)[::-1] - mass
    mobile = np.maximum(0, 1 - np.maximum(age, 0) / HOUR) ** 3
    speed = (over + 0.5 * unit) * compliance * mobile * live
    # Only cells occupied by clay contribute to shortening of the layers
    # above. Sample a thin band beyond the silhouette.
    dc = speed * np.minimum(1, fill * 5.0) * dt
    return dc, np.cumsum(dc, axis=0) * live


def solve(born, fill, first, samples, root, step=6.0):
    if step <= 0 or not np.isfinite(step):
        raise ValueError("A positive time step is required")
    # Restrict work to columns near the toolpath over the full build.
    active = fill.max(0) > 0.003
    fill_active = fill[:, active]
    start = born[:, active]
    soft = heterogeneous(born.shape)
    compliance = soft[:, active] * HEIGHT[:, None] / ETA
    unit = HEIGHT[:, None] * 0.001 * RHO * 9.81
    # Limit edge unloading: a free thin wall still carries its own weight.
    weight = unit * np.clip(1.38 * fill[:, active], 0, 1)

    def expand(v):
        a = np.zeros_like(fill)
        a[:, active] = v
        return a

    z = np.zeros_like(start)
    strain_mm = np.zeros_like(start)
    # A layer below a new course continues settling until dry, carrying
    # every already-printed layer above it. Use midpoint stresses and
    # shorten the step at shot boundaries to sample the exact camera clock.
    now = 0.0
    for sec, name in sorted(samples):
        while now < sec:
            dt = min(step, sec - now)
            mid = now + 0.5 * dt
            k0 = max(0, np.searchsorted(first, mid - HOUR) - 1)
            k1 = np.searchsorted(first, mid, side="right")
            if k1 > k0:
                cut = slice(k0, k1)
                age = mid - start[cut]
                dc, dz = increment(
                    age, weight[cut], unit[cut], compliance[cut], fill_active[cut], dt
                )
                strain_mm[cut] += dc
                z[cut] += dz
            now += dt
        assert np.isfinite(z).all() and (z >= 0).all()
        # Blur across bonded neighbours, never across height. Extend to the
        # outer surface using occupancy-normalized interpolation.
        support = fill * (born <= sec)
        den = blur(support, (0, 1.15, 1.15))

        def smooth(a):
            return blur(a * support, (0, 1.15, 1.15)) / np.maximum(0.003, den)

        drop = smooth(expand(z))
        shorten = smooth(expand(strain_mm))
        # Radial spreading proportional to lost thickness, plus mild lateral
        # creep towards a locally more compliant portion of the wall.
        sy, sx = np.gradient(soft, axis=(1, 2))
        shift = np.stack([drop * sx * 1.35, drop * sy * 1.35, drop, shorten, soft], axis=-1)
        if name:
            count = np.searchsorted(first, sec, side="right")
            np.save(root / (name + ".npy"), shift[: max(count, 1)].astype("f"))
        ok = support > 0.27
        if ok.any():
            print(
                f"{name} {sec:.2f} s   drop p50/p95/max (mm)",
                np.percentile(drop[ok], [50, 95, 100]).round(4),
                "max local squeeze (mm)",
                round(shorten[ok].max(), 4),
                flush=True,
            )
        assert drop.max() < 7 and shorten.max() < 1.55
    return z


def bake(take, root, step=6.0):
    root.mkdir(exist_ok=True, parents=True)
    with np.load(take) as data:
        starts = data["starts"]
        times = data["clock"]
        samples = []
        for i, j in zip(starts, [*starts[1:], len(times)]):
            for k in (i, j - 1):
                samples.append((times[k], str(k)))
        samples.append((times[-1] + HOUR, "dry"))
        for m in range(3, 60, 3):
            samples.append((times[-1] + 60 * m, f"minute{m}"))
        ids = np.flatnonzero(data["ext"])
        layers = np.rint((data["tip"][ids, 2] * 1000 - 5) / 10).astype(int)
        first = ids[np.searchsorted(layers, np.arange(56))] * float(data["dt"])
        born, fill = raster(data)
    np.savez_compressed(
        root / "columns.npz", born=born.astype("f"), fill=fill.astype("f"), first=first
    )
    solve(born, fill, first, samples, root, step)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("take", type=Path, help="HP5r 56-layer chair take.npz")
    parser.add_argument("out", type=Path, help="Directory for the per-shot displacement grids")
    parser.add_argument("--step", type=float, default=6.0, help="Maximum step in seconds")
    args = parser.parse_args()
    bake(args.take, args.out, args.step)
