"""Bake the Nocturne HP5r close-up into fixed material coordinates for Cycles.

All construction here uses millimetres in the effector frame. Only the shot
geometry is changed. Source samples and simulator assets are read-only.
"""

import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
from film_checks import prepare, check_bore

SOURCE = ROOT / "output/nocturne2"
OUT = ROOT / "output/filament"
R = 6.5
RAD = 0.78
FRAMES = 65
Z = np.array([0.0, 0.0, 1.0])


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def tangent(p, center, axis, sense):
    v = p - center
    v -= axis * np.dot(axis, v)
    u = unit(v)
    c = R / np.linalg.norm(v)
    return R * (c * u + sense * np.sqrt(1 - c * c) * np.cross(axis, u))


def turn(p, q, axis):
    return np.arctan2(np.dot(axis, np.cross(p, q)), p @ q)


def rim(center, a, b, axis, sense):
    sweep = (turn(a, b, axis) * sense) % (2 * np.pi)
    assert 1.25 < sweep < 3.3, sweep
    angle = np.linspace(0, sweep * sense, 145)[:, None]
    return center + a * np.cos(angle) + np.cross(axis, a) * np.sin(angle)


def route(path_in, path_out, center, other, axis, overhead):
    # Both lift legs are oriented by the identity of the lower sheave.
    # For A and D the rope runs from upper eye to lower eye.
    first, last = path_in[-1], path_out[0]
    sense = 1 if overhead else -1
    a = tangent(first, center, axis, sense)
    b = tangent(last, other, axis, -sense)
    if overhead:
        parts = [rim(center, a, b, axis, sense)]
    else:
        mid = R * sense * np.cross(-Z, axis)
        parts = [rim(center, a, mid, axis, sense), rim(other, mid, b, axis, sense)]
    pts = np.vstack([path_in, *parts, path_out])
    delta = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    assert delta.min() > 1e-5
    s = np.r_[0, np.cumsum(delta)]
    return pts, s - s[len(path_in)], a


def sample(s, pts, where):
    assert where.min() > s.min() and where.max() < s.max()
    return np.column_stack([np.interp(where, s, v) for v in pts.T])


def integrate(attitude):
    """Continuous signed twist about the local axle, including reversals."""
    step = (attitude[:-1].inv() * attitude[1:]).as_rotvec()
    assert abs(step[:, :2]).max() < 1e-4 and abs(step[:, 2]).max() < np.pi * 0.95
    return np.r_[0, np.cumsum(step[:, 2])]


def main():
    OUT.mkdir(exist_ok=True, parents=True)
    full = dict(np.load(SOURCE / "rig.npz"))
    meta = json.loads((SOURCE / "hp5r.json").read_text())
    # A short piece of recorded action, played in slow motion. Preserve the
    # nonuniform 500 Hz timestamp rounding, and interpolate on one clock.
    sl = slice(132, 175)
    take = full.copy()
    for key in ("clock", "b", "k", "lines"):
        take[key] = full[key][sl]
    t = take["clock"]
    f = np.linspace(t[2], t[-3], FRAMES)

    def interp(data):
        return PchipInterpolator(t, data, axis=0)(f)

    b = take["b"]
    lines = prepare(take, meta)
    tip = take["tip"][take["k"]]
    body = Rotation.from_quat(b[:, 77, 3:], scalar_first=True)
    local = np.einsum("tij,tskj->tski", body.inv().as_matrix(), lines - tip[:, None, None]) * 1000
    local = interp(local)
    spin = {}
    data = dict(
        clock=f,
        origin=interp(tip),
        attitude=Slerp(t, body)(f).as_quat(scalar_first=True),
        guides=take["guides"],
    )
    for i in (9, 11, 52, 54, 59, 60):
        w = body.inv() * Rotation.from_quat(b[:, i, 3:], scalar_first=True)
        spin[i] = interp(integrate(w))
        spin[i] -= spin[i][0]
        data[f"center{i}"] = body.inv().apply(b[:, i, :3] - tip).mean(0) * 1000
        data[f"axis{i}"] = w[0].apply(Z)
        data[f"angle{i}"] = spin[i]
    for i, j in [(9, 11), (52, 54)]:
        assert max(abs(spin[i] - spin[j])) * R < 0.01
    gaps = []
    for i, j, kin, kout in [(9, 11, 1, 5), (52, 54, 43, 47), (59, 59, 49, 50), (60, 60, 51, 52)]:
        lift = i in (59, 60)
        c, d, axis = data[f"center{i}"], data[f"center{j}"], data[f"axis{i}"]
        if lift:
            centers = take["guides"][[kin - 49, kout - 49], 0] * 1000
            normal = Z
            major, minor = 1.98, 0.67
        else:
            normal = np.array([0.0, -1.0, 0.0]) if i == 9 else np.array([-1.0, 0.0, 0.0])
            centers = np.array([c + 20 * normal + 7.25 * Z, d + 20 * normal - 7.25 * Z])
            major, minor = 3.2, 1.38
        arclength = (
            np.arange(-98, 131, 0.18)
            if lift
            else (
                np.r_[
                    np.arange(-1200, -230, 2.0),
                    np.arange(-230, 324, 0.22),
                    np.arange(324, 1300, 2.0),
                ]
                if i == 52
                else np.arange(-230, 324, 0.22)
            )
        )
        pts = []
        advance = []
        for n in range(FRAMES):
            incoming = local[n, kin].copy()
            outgoing = local[n, kout].copy()
            if lift:
                incoming = incoming[:-1]
                outgoing = outgoing[1:]
                assert np.linalg.norm(incoming[-1] - centers[0]) < 0.001
                assert np.linalg.norm(outgoing[0] - centers[1]) < 0.001
            else:
                for a, p in zip([incoming[-1], outgoing[0]], centers):
                    a[:] = p + (a - p) * 0.83
            path, s, a = route(incoming, outgoing, c, d, axis, lift)
            if n == 0:
                a0 = a
            # At a moving tangent the surface angle is the wheel phase minus
            # the contact's angular displacement. Use the cord pitch radius.
            dist = (1 if lift else -1) * R * (spin[i][n] - turn(a0, a, axis))
            advance.append(dist)
            # The fast, distant D return uses sliding UVs on a stationary
            # tessellation to avoid taking shortcuts inside the sheave.
            pts.append(sample(s, path, arclength + (dist if i != 52 else 0)))
        pts = np.array(pts)
        for g in centers:
            clearance = check_bore(pts, g, normal, major, minor, RAD)
            gaps.append(clearance)
        data[f"path{i}"] = pts.astype("f")
        data[f"s{i}"] = arclength.astype("f")
        data[f"travel{i}"] = np.array(advance)
        print(
            f'{meta["names"][i]}: signed distance {advance[-1]:.3f} mm, range {min(advance):.3f} to {max(advance):.3f}, swing {np.degrees(np.ptp(spin[i])):.2f} degrees'
        )
    # Other cords beyond the focus plane come from the same corrected pose.
    data["far"] = local[:, [7, 11, 13, 17, 19, 23, 25, 29, 31, 35, 37, 41]].astype("f")
    print(f"{len(gaps)} close-up bores, minimum clearance bound {min(gaps):.4f} mm")
    np.savez(OUT / "travel.npz", **data)
    keys = ["clock", *[f"{field}{i}" for i in (9, 52, 59, 60) for field in ("angle", "travel")]]
    with (OUT / "travel.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "frame",
                "source_seconds",
                *[key + ("_rad" if key.startswith("angle") else "_mm") for key in keys[1:]],
            ]
        )
        for n in range(FRAMES):
            writer.writerow([n + 1, *[data[key][n] for key in keys]])


if __name__ == "__main__":
    main()
