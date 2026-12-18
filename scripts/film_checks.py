"""Geometry checks for animation plates, independent of the physics solver.

The HP5r adapter uses the ordering and dimensions of the pier's hp5r.json
and davit.py. World coordinates are metres. Guide calculations use local mm.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def check_box(start, end, center, rotation, half_size, radius):
    """Reject cable capsules entering a solid oriented box, including grazing.

    Rotation maps local to world. Expand the box by the cable radius before
    intersecting slabs. This is conservative near edges and corners. Place
    attachment points at exterior eyelets, not inside the solid.
    """
    a, b = (np.asarray(point, float) for point in (start, end))
    rot = np.asarray(rotation, float)
    h = np.asarray(half_size, float) + radius
    if radius <= 0 or np.any(h <= radius) or not np.allclose(rot.T @ rot, np.eye(3)):
        raise ValueError("Invalid cable radius, box size or rotation")
    x = (a - center) @ rot
    v = (b - a) @ rot
    if not all(np.isfinite(q).all() for q in (x, v, h)):
        raise ValueError("Non-finite geometry")
    fixed = abs(v) < 1e-12
    divisor = np.where(fixed, 1.0, v)
    lo = (-h - x) / divisor
    hi = (h - x) / divisor
    enter = np.maximum(0, np.where(fixed, -np.inf, np.minimum(lo, hi)).max(-1))
    leave = np.minimum(1, np.where(fixed, np.inf, np.maximum(lo, hi)).min(-1))
    hit = (enter <= leave) & ~(fixed & (abs(x) > h)).any(-1)
    if np.any(hit):
        raise ValueError(
            f"Cable touches platform at index {np.argwhere(hit)[0].tolist()}"
        )


def route(outside, inside, center, axis, limit=0.89):
    """Route two ordered spans through the opening, retaining the remote ends.

    Outside ends at the guide. Inside starts there and ends on the sheave.
    Project a straight pass into the bore disk. A constrained bend belongs
    at the lip, not at a fictitious fixed pin in the middle of the opening.
    """
    a, b = outside[:, -2], inside[:, -1]
    normal = (a - b) @ axis
    u = ((center - b) @ axis) / np.where(normal == 0, 1, normal)
    if np.any((u <= 0) | (u >= 1) | (abs(normal) < 1e-8)):
        raise ValueError("Expected endpoints on opposite sides of guide")
    offset = b + (a - b) * u[:, None] - center
    join = center + offset * np.minimum(
        1, limit / np.maximum(np.linalg.norm(offset, axis=1, keepdims=True), 1e-12)
    )
    t = np.linspace(0, 1, outside.shape[1])[None, :, None]
    outside[:] += (join - outside[:, -1])[:, None] * t
    inside[:] = join[:, None] * (1 - t) + b[:, None] * t


def check_bore(paths, center, axis, major, minor, radius=0.78):
    """Check all segments traversing a nominal ceramic torus, in mm."""
    p = paths - center
    if not np.isfinite(p).all():
        raise ValueError("Non-finite cord coordinates")
    z = p @ axis
    if np.any(z.min(1) * z.max(1) >= 0):
        raise ValueError("Cord does not cross guide plane")
    # Require a crossing inside the hole as well as no contact with ceramic.
    dz = np.diff(z, axis=1)
    fraction = -z[:, :-1] / np.where(dz == 0, 1, dz)
    v = np.diff(p, axis=1)
    cut = p[:, :-1] + fraction[..., None] * v
    through = (
        (dz != 0)
        & (fraction >= 0)
        & (fraction <= 1)
        & (np.linalg.norm(cut, axis=2) < major - minor - radius)
    )
    if not through.any(axis=1).all():
        raise ValueError("Cord misses guide bore")
    # Only segments near the bounding sphere can touch. Sample around their
    # closest approach to the origin. Distance to the ring is 1-Lipschitz,
    # so subtract half a step to bound the continuous clearance.
    a = p[:, :-1]
    lengths = np.linalg.norm(v, axis=2)
    unit = v / np.maximum(lengths[..., None], 1e-15)
    nearest = np.clip(-(a * unit).sum(2), 0, lengths)
    reach = major + minor + radius + 1
    near = np.linalg.norm(a + unit * nearest[..., None], axis=2) <= reach
    start = a[near]
    direction = unit[near]
    length = lengths[near]
    mid = nearest[near]
    clearance = 1.0
    step = 0.08
    for d in np.arange(-reach, reach + step, step):
        point = start + direction * np.clip(mid + d, 0, length)[:, None]
        height = point @ axis
        radial = np.linalg.norm(point - height[:, None] * axis, axis=1)
        gap = np.hypot(radial - major, height) - minor - radius - step / 2
        clearance = min(clearance, gap.min())
    if clearance <= 0:
        raise ValueError(f"Possible ceramic contact ({clearance:.3f} mm)")
    return clearance


def check_wheels(b, tip, meta):
    wheels = [i for i in meta["members"] if meta["names"][i].startswith("Wheel")]
    if len(wheels) != 24 or meta["names"][77] != "Effector":
        raise ValueError("Expected the HP5r pier rig")
    inv = Rotation.from_quat(b[:, 77, 3:], scalar_first=True).inv()
    drift = 0.0
    for i in wheels:
        r = Rotation.from_quat(b[:, i, 3:], scalar_first=True)
        axis = inv.apply(r.apply([0, 0, 1]))
        local = inv.apply(b[:, i, :3] - tip)
        delta = np.linalg.norm(local - local[0], axis=1)
        if (
            not np.isfinite(delta).all()
            or delta.max() > 1e-6
            or np.linalg.norm(axis - axis[0], axis=1).max() > 1e-3
        ):
            raise ValueError(
                f"Off-axis wheel {meta['names'][i]} (max drift {delta.max()*1000:.4f} mm)"
            )
        drift = max(drift, delta.max())
    print(f"24 wheel centers and axes, maximum drift {drift*1000:.6f} mm")
    return inv


def route_lift(row, lower, upper):
    """Orient from the lower wheel first. Restore both overwritten samples
    of the HP5r first-mode curve before setting the guide points.
    """
    t = np.linspace(0, 1, row.shape[1])[None, :, None]
    mode = row[:, row.shape[1] // 2] - 0.5 * (row[:, 0] + row[:, -1])
    for j in (1, -2):
        u = t[:, j]
        row[:, j] = row[:, 0] * (1 - u) + row[:, -1] * u + mode * np.sin(np.pi * u)
    for path, center in [(row, lower), (row[:, ::-1], upper)]:
        if center is None:
            continue
        if np.max(np.linalg.norm(path[:, 0] - center, axis=1)) > 14:
            raise ValueError("Guide more than 14 mm from wheel")
        path[:, 1] = center


def prepare(take, meta):
    """Return display lines only, leaving the measured and simulated data intact."""
    tip = take["tip"][take["k"]]
    inv = check_wheels(take["b"], tip, meta)
    orig = take["lines"]
    if orig.shape != (len(tip), 68, 25, 3) or not np.isfinite(orig).all():
        raise ValueError("Invalid HP5r line data")
    p = np.einsum("fij,fsnj->fsni", inv.as_matrix(), orig - tip[:, None, None]) * 1000
    before = p.copy()
    gaps = []
    for group, (x, y) in enumerate(
        [
            (-250, -290),
            (250, -290),
            (290, -250),
            (290, 250),
            (250, 290),
            (-250, 290),
            (-290, 250),
            (-290, -250),
        ]
    ):
        for j, h in [(1, 220), (5, 160.5)]:
            k = group * 6 + j
            a, b = (
                (p[:, k], p[:, k + 1]) if j == 1 else (p[:, k, ::-1], p[:, k - 1, ::-1])
            )
            center = np.array([x, y, h])
            axis = np.where(abs(center) == 290, np.sign(center), 0)
            if np.linalg.norm(a[:, -1] - center, axis=1).max() > 1.1:
                raise ValueError(f"Unexpected guide position on span {k}")
            route(a, b, center, axis)
            gaps.append(check_bore(np.concatenate([a, b], 1), center, axis, 3.2, 1.38))
    result = orig + np.einsum(
        "fij,fsnj->fsni", inv.inv().as_matrix(), (p - before) * 0.001
    )
    guides = take["guides"]
    if guides.shape != (16, 2, 3):
        raise ValueError("Expected 16 overhead lines")
    rotation = inv.inv()
    for i, (bottom, top) in enumerate(guides * 1000):
        k = 49 + 5 * (i // 4) + i % 4
        a, b = meta["joints"][k]
        reverse = meta["names"][b].endswith("_bottom")
        if not meta["names"][b if reverse else a].endswith("_bottom"):
            raise ValueError("Missing lower wheel")
        view = result[:, k, :: -1 if reverse else 1]
        mm = view * 1000
        upper = top if i % 4 != 3 else None
        route_lift(mm, tip * 1000 + rotation.apply(bottom), upper)
        local = np.einsum("fij,fnj->fni", inv.as_matrix(), mm - tip[:, None] * 1000)
        gaps.append(check_bore(local, bottom, [0, 0, 1], 1.98, 0.67))
        if upper is not None:
            gaps.append(check_bore(mm, upper, [0, 0, 1], 1.98, 0.67))
        view[:] = mm * 0.001
    print(
        f"{len(tip)} frames, {len(gaps)} passages per frame, clearance bound {min(gaps):.3f} mm"
    )
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("rig", type=Path)
    cli.add_argument("metadata", type=Path)
    cli.add_argument(
        "--lines", type=Path, help="Write checked display paths to a new .npy file"
    )
    args = cli.parse_args()
    with np.load(args.rig) as take:
        result = prepare(take, json.loads(args.metadata.read_text()))
    if args.lines:
        with args.lines.open("xb") as file:
            np.save(file, result)
