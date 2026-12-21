"""Reconstruct rigid members, contacts, free spans and line coordinates.

The Rerun arrays remain read-only inputs. Only the derived film geometry is
aligned at the moving guides and widened into tubes.
"""

from pathlib import Path
import json
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.film_checks import check_bore, route as route_bore

from .recording import WORLD, POINT, FEED, body_key, read_recording, sha
from .sag import String, transverse, bend

RADIUS = 0.00078  # outer radius of the visible cord in the Cobalt hardware


def norm(v):
    return np.linalg.norm(v, axis=-1)


def unit(v):
    n = norm(v)
    if np.min(n) < 1e-10:
        raise ValueError("Degenerate cord segment")
    return v / n[..., None]


def apply(matrix, vectors):
    return np.einsum("tij,t...j->t...i", matrix, vectors)


def material(rest, stored):
    """Metres from the fixed tail, decreasing in path order.

    Each rolling wrap between two spans contributes its recorded storage.
    The winding before the first free span is outside this coordinate range.
    """
    if rest.ndim != 2 or stored.shape != (len(rest), rest.shape[1] + 1):
        raise ValueError("Supply one rest length per span and one stored length per link")
    if not (np.all(rest > 0) and np.all(stored >= 0) and np.all(stored[:, -1] == 0)):
        raise ValueError("Invalid free lengths, winding or tail")
    first = np.cumsum((rest + stored[:, 1:])[:, ::-1], axis=1)[:, ::-1]
    return np.stack((first, first - rest), axis=2)


def frames(meta, data):
    """World poses at the common recorded step. Members use local XYZW."""
    local = {o["name"]: data[body_key(o)].astype(float) for o in meta["bodies"]}
    eff = local["Effector"]
    motion = Rotation.from_quat(eff[:, 3:])
    world = {}
    for obj in meta["bodies"]:
        k = obj["name"]
        v = local[k]
        if obj["parent"] == "Effector":
            pos = eff[:, :3] + motion.apply(v[:, :3])
            rot = motion * Rotation.from_quat(v[:, 3:])
            world[k] = np.column_stack((pos, rot.as_quat()))
        elif obj["parent"]:
            raise ValueError("Unexpected rigid parent")
        else:
            world[k] = v
    return local, world


def spin(pose):
    """Unwrap at the native clock before selecting any film frames."""
    q = Rotation.from_quat(pose[:, 3:])
    v = (q[:-1].inv() * q[1:]).as_rotvec()
    if np.max(abs(v[:, :2])) > 1e-5 or np.max(abs(v[:, 2])) >= np.pi * 0.95:
        raise ValueError("Unexpected changes of axle or ambiguous turn")
    return np.r_[0, np.cumsum(v[:, 2])]


def align(paths, data, world, moving):
    """Fit one rigid correction from the observed eyes to the final body.

    Contacts are observed during projection, the body after the solver step.
    A correction shared by all moving contacts retains the complete geometry
    between them. The stationary hardware and its contacts stay fixed.
    """
    source = []
    target = []
    for p in paths:
        s = data[WORLD + "cables/" + p["name"] + "/segments"]
        for j, k in enumerate(p["links"]):
            if k in moving and p["kinds"][j] == "pinhole":
                source.append(s[:, j, 0])
                target.append(world[k][:, :3])
    if len(source) not in (16, 32):
        raise ValueError("Expected all carriage pinholes")
    a = np.stack(source, axis=1).astype(float)
    b = np.stack(target, axis=1)
    ca, cb = a.mean(axis=1), b.mean(axis=1)
    aa, bb = a - ca[:, None], b - cb[:, None]
    u, _, vh = np.linalg.svd(np.einsum("tni,tnj->tij", bb, aa))
    rot = u @ vh
    if np.any(np.linalg.det(rot) < 0):
        raise ValueError("Reflection in the guide frame")
    peak, scatter = norm(a - b).max(), norm(apply(rot, aa) - bb).max()
    if peak > 0.00025 or scatter > 0.000002:
        raise ValueError(f"Check native contact phase, {peak=} {scatter=}")
    return rot, cb - apply(rot, ca), dict(correction_mm=peak * 1000, residual_mm=scatter * 1000)


def solve(meta, data, model=String()):
    """Integrate continuously before decimation or cutting between shots."""
    paths = meta["paths"]
    local, world = frames(meta, data)
    moving = {o["name"] for o in meta["bodies"] if o["parent"]}
    rot, shift, checks = align(paths, data, world, moving)
    checks.update(
        steps=len(rot),
        dt=meta["dt"],
        paths=len(paths),
        spans=sum(len(p["joints"]) for p in paths),
        encoders={},
        routes={},
    )
    if checks["paths"] != 12 or checks["spans"] not in (68, 96) or len(meta["encoders"]) != 37:
        raise ValueError("Expected the HP5r routing and 37 rotors")
    if checks["spans"] == 68:
        checks["warning"] = (
            "Legacy lift has no recorded overhead guides. Check for crossing returns before rendering."
        )
        warnings.warn(checks["warning"], stacklevel=2)
    for k in meta["encoders"]:
        err = abs(spin(local[k]) - data[f"encoders/default/{k}/angle_rad"].ravel()).max()
        if err > 1e-5:
            raise ValueError(f"Encoder and orientation disagree on {k} by {err} rad")
        checks["encoders"][k] = err
    for k in world:
        if k not in moving and k != "Effector" and np.ptp(world[k][:, :3], axis=0).max() > 1e-6:
            raise ValueError("Fixed point moved on " + k)
    checks["missed_steps"] = {
        k: float(abs(data[f"motors/default/{k}/missed_steps"]).max()) for k in meta["motors"]
    }
    tip = data[POINT].astype(float)
    eff = world["Effector"]
    offset = Rotation.from_quat(eff[:, 3:]).inv().apply(tip - eff[:, :3])
    checks["tip_local_m"] = offset.mean(0).tolist()
    if np.ptp(offset, axis=0).max() > 1e-6:
        raise ValueError("Tool point shifted on carriage")
    state = {}
    for p in paths:
        n = p["name"]
        ends = data[WORLD + "cables/" + n + "/segments"].astype(float)
        for j, k in enumerate(p["links"]):
            if k in moving:
                for i, side in ((j - 1, 1), (j, 0)):
                    ends[:, i, side] = apply(rot, ends[:, i, side]) + shift
        rest = data[f"material/default/{n}/rest_m"]
        stored = data[f"material/default/{n}/stored_m"]
        coordinates = material(rest, stored)
        tension = data[f"cable_forces/default/{n}"]
        drift = np.ptp(stored.sum(1) + rest.sum(1))
        if drift > 1e-7:
            raise ValueError(f"Material drift on {n}, {drift} m")
        span_lengths = norm(ends[:, :, 1] - ends[:, :, 0])
        report = dict(
            material_drift_m=drift,
            minimum_winding_m=stored[:, 0].min(),
            zero_force_span_samples=int(np.count_nonzero(tension == 0)),
            max_free_surplus_mm=float(1000 * np.maximum(0, rest - span_lengths).max()),
        )
        if p["links"][1].startswith("Anchor"):
            u = unit(ends[:, 1, 1] - ends[:, 1, 0])
            v = unit(ends[:, 5, 0] - ends[:, 5, 1])
            report["outbound_return_deg"] = np.degrees(2 * np.arcsin(norm(u - v) / 2)).max()
        elif len(p["joints"]) == 12:
            spans = ends[:, [2, 5, 8, 11]]
            u = unit(spans[:, :, 1] - spans[:, :, 0]) * np.array([-1, 1, -1, 1])[:, None]
            report["lift_parallel_deg"] = float(
                np.degrees(2 * np.arcsin(norm(u - u[:, :1]) / 2)).max()
            )
        checks["routes"][n] = report
        state[n] = dict(ends=ends, material=coordinates, rest=rest, tension=tension, stored=stored)

    # Share the integration loop across the entire machine.
    def join(key):
        return np.concatenate([r[key] for r in state.values()], axis=1)

    stiffness = np.concatenate([np.full(len(p["joints"]), p["rigidity"]) for p in paths])
    modes = transverse(join("ends"), join("rest"), join("tension"), stiffness, meta["dt"], model)
    begin = 0
    for n, r in state.items():
        end = begin + r["ends"].shape[1]
        r["mode"] = modes[:, begin:end]
        checks["routes"][n]["midspan_mm"] = float(1000 * norm(r["mode"]).max())
        begin = end
    return world, state, checks


def guided(p, r, world, idx):
    """Fit the first-mode chords to the physical Cobalt bore positions.

    Overhead runs can face either way in the recording. Only their lower
    sheave identities determine the orientation. The attachment has no
    upper bore. Dimensions within the bore checks are in local mm.
    """
    lines = bend(r["ends"][idx], r["mode"][idx])
    tip_frame = world["Effector"][idx]
    rot = Rotation.from_quat(tip_frame[:, 3:]).as_matrix()
    inv = rot.transpose(0, 2, 1)
    gaps = []
    guides = []
    if p["links"][1].startswith("Anchor"):
        for j, outer, inner, order in ((2, 1, 2, 1), (5, 5, 4, -1)):
            k = p["links"][j]
            center = world[k][idx, None, :3]
            a, b = [apply(inv, lines[:, i, ::order] - center) * 1000 for i in (outer, inner)]
            axis = np.zeros(3)
            xy = world[k][0, :2] - world["Effector"][0, :2]
            side = np.argmax(abs(xy))
            axis[side] = np.sign(xy[side])
            # Leave room for the visible cord over the whole curved lip,
            # including the approach from an oblique anchor.
            cosine = unit(a[:, -2]) @ axis
            limit = np.minimum(0.89, 3.2 - 2.27 / np.maximum(cosine, 1e-8))
            if np.any(limit <= 0):
                raise ValueError(f"Excessive lead angle on {k}")
            route_bore(a, b, np.zeros(3), axis, limit[:, None])
            gaps.append(check_bore(np.concatenate([a, b], 1), np.zeros(3), axis, 3.2, 1.38))
            lines[:, outer, ::order] = center + apply(rot, a * 0.001)
            lines[:, inner, ::order] = center + apply(rot, b * 0.001)
            guides.append(dict(eye=k, span=outer))
    elif len(p["joints"]) == 12:
        for i, k in enumerate(p["links"]):
            if p["kinds"][i] != "pinhole":
                continue
            center = world[k][idx, None, :3]
            full = np.concatenate([lines[:, i - 1], lines[:, i, 1:]], axis=1) - center
            if k.endswith("_bottom"):
                full = apply(inv, full)
            gaps.append(check_bore(full * 1000, np.zeros(3), [0, 0, 1], 1.98, 0.67))
            guides.append(dict(eye=k, before=i - 1, after=i))
        for j in (2, 5, 8, 11):
            direction = 1 if p["links"][j].endswith("_bottom") else -1
            if np.any(direction * np.diff(lines[:, j, :, 2], axis=1) <= 0):
                raise ValueError("Lift span doubles back")
    else:
        # Legacy 68-span recordings have no overhead eye observations.
        # Inventing fixed redirects here would change the tangent to the rim.
        return lines, None, []
    return lines, min(gaps), guides


def wrap(p, j, pose, ends, stored, radius):
    """A circular pitch arc, preserving both recorded contact points."""
    center = pose[:, :3]
    q = Rotation.from_quat(pose[:, 3:])
    a, b = ends[:, j - 1, 1], ends[:, j, 0]
    v = q.inv().apply(a - center)
    w = q.inv().apply(b - center)
    sign = 1 - 2 * int(p["clockwise"][j])
    first = np.arctan2(v[:, 1], v[:, 0])
    angle = sign * (np.arctan2(w[:, 1], w[:, 0]) - first) % (2 * np.pi)
    dr = max(abs(norm(v) - radius).max(), abs(norm(w) - radius).max())
    dz = max(abs(v[:, 2]).max(), abs(w[:, 2]).max())
    ds = abs(angle * radius - stored[:, j]).max()
    if dr > 2.0e-6 or dz > 1.0e-5 or ds > 2.0e-6:
        raise ValueError(f'Invalid wrap at {p["links"][j]}, {dr=}, {dz=}, {ds=}')
    count = max(3, int(np.ceil(angle.max() / 0.06)))
    u = np.arange(1, count + 1) / count
    phi = first[:, None] + sign * angle[:, None] * u
    xyz = np.stack(
        [radius * np.cos(phi), radius * np.sin(phi), v[:, 2, None] * (1 - u) + w[:, 2, None] * u],
        axis=2,
    )
    arc = center[:, None] + apply(q.as_matrix(), xyz)
    arc[:, -1] = b
    return arc, u, (dr, dz, ds)


def sweep(xyz, sides=12, radius=RADIUS):
    """Circular sections with minimum rotation along the cord.

    The first normal is derived from the fixed drum axis, independent of
    shot order. Torsional twist is not among the recorded observables.
    """
    edge = unit(np.diff(xyz, axis=1))
    tangent = unit(np.concatenate((edge[:, :1], edge[:, 1:] + edge[:, :-1], edge[:, -1:]), axis=1))
    side = np.empty_like(tangent)
    side[:, 0] = unit(np.cross(tangent[:, 0], [0.0, 0.0, 1.0]))
    # Rodrigues' shortest rotation from the previous tangent to this one.
    a, b = tangent[:, :-1], tangent[:, 1:]
    turns = np.cross(a, b)
    divisor = 1 + (a * b).sum(2, keepdims=True)
    if np.min(divisor) < 1.0e-5:
        raise ValueError("Fold in cord path")
    for j in range(len(turns[0])):
        d = side[:, j]
        delta = np.cross(turns[:, j], d)
        side[:, j + 1] = d + delta + np.cross(turns[:, j], delta) / divisor[:, j]
    up = np.cross(tangent, side)
    phi = np.arange(sides) * 2 * np.pi / sides
    return (
        xyz[:, :, None, :]
        + radius * (side[:, :, None] * np.cos(phi)[:, None] + up[:, :, None] * np.sin(phi)[:, None])
    ).astype("f")


def geometry(p, r, world, idx, radii, report):
    lines, gap, guides = guided(p, r, world, idx)
    ends, stored, m = (r[k][idx] for k in ("ends", "stored", "material"))
    points = [lines[:, 0, 0:1]]
    meters = [m[:, 0, 0:1]]
    spans = []
    errors = []
    i = 0
    for j, k in enumerate(p["links"][:-1]):
        line = lines[:, j]
        if p["kinds"][j] == "rolling":
            arc, u, err = wrap(p, j, world[k][idx], ends, stored, radii[k])
            errors.append(err)
            points.append(arc)
            meters.append(m[:, j - 1, 1:2] - stored[:, j : j + 1] * u)
            i += len(u)
        if (
            norm(line[:, 0] - points[-1][:, -1]).max() > 1e-6
            or abs(m[:, j, 0] - meters[-1][:, -1]).max() > 1e-8
        ):
            raise ValueError("Detached joint or broken material at " + k)
        # Distribute this span's rest length by arclength *after* bending.
        length = np.cumsum(norm(np.diff(line, axis=1)), axis=1)
        u = length / length[:, -1:]
        points.append(line[:, 1:])
        meters.append(m[:, j, 0:1] * (1 - u) + m[:, j, 1:2] * u)
        spans.append([i, i + u.shape[1]])
        i += u.shape[1]
    center = np.concatenate(points, axis=1)
    meter = np.concatenate(meters, axis=1)
    if not np.all(np.diff(meter, axis=1) < 0) or np.any(meter[:, -1] != 0):
        raise ValueError("Material coordinates must decrease to the tie")
    dr, dz, ds = np.max(errors, axis=0)
    report.update(
        guide_clearance_mm=gap,
        pitch_error_mm=1000 * dr,
        plane_error_mm=1000 * dz,
        wrap_error_mm=1000 * ds,
    )
    return (
        dict(centers=center, coord=meter, spans=np.asarray(spans, "i"), mesh=sweep(center)),
        guides,
    )


def bake(source, indices, directory, model=String(), extra=None):
    """Make a self-contained intermediate for stock Blender Python.

    'indices' contains one integer solver step per output frame. The first
    entry corresponds to Blender frame one. An optional callback receives
    the uncut solver arrays to prepare shot-specific sound or deposition.
    """
    from dataclasses import asdict

    directory = Path(directory)
    source = Path(source)
    directory.mkdir(exist_ok=True, parents=True)
    meta, data = read_recording(source)
    idx = np.asarray(indices)
    if (
        idx.ndim != 1
        or idx.dtype.kind not in "iu"
        or not len(idx)
        or idx.min() < 0
        or idx.max() >= len(data[POINT])
    ):
        raise ValueError("Specify one valid integer native step per frame")
    world, state, report = solve(meta, data, model)
    tracks = {
        "step": idx,
        "time": idx * meta["dt"],
        "tip": data[POINT][idx],
        "feed": np.cumsum(data[FEED].ravel())[idx],
    }
    layout = dict(
        source=source.name,
        sha256=sha(source),
        recording_id=meta["recording_id"],
        bodies=meta["bodies"],
        encoders=meta["encoders"],
        motors=meta["motors"],
        solver_dt=meta["dt"],
        radius=RADIUS,
        response=asdict(model),
        paths={},
    )
    radii = {o["name"]: o.get("radius") for o in meta["bodies"]}
    for k, v in world.items():
        tracks[k] = v[idx]
    for k in meta["encoders"]:
        tracks[k + "_angle"] = data[f"encoders/default/{k}/angle_rad"].ravel()[idx]
    report["frames"] = len(idx)
    for p in meta["paths"]:
        n = p["name"]
        r = state[n]
        stats = report["routes"][n]
        geom, guides = geometry(p, r, world, idx, radii, stats)
        stats["frame_midspan_mm"] = float(1000 * norm(r["mode"][idx]).max())
        layout["paths"][n] = dict(**p, guides=guides)
        for k, v in geom.items():
            tracks[n + "_" + k] = v
        for k in ("material", "tension", "mode", "stored", "ends"):
            tracks[n + "_" + k] = r[k][idx]
    if extra:
        extra(meta, data, world, state, report, tracks, layout)
    np.savez(directory / "motion.npz", **tracks)
    for name, obj in [("layout", layout), ("checks", report)]:
        (directory / (name + ".json")).write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")
    print(
        f"Baked {len(idx)} frames from {len(data[POINT])} native steps and {len(state)} paths",
        flush=True,
    )
