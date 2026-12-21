"""Plan HP5r passes from the archived Makers curves, or run one cached take."""

import argparse
import csv
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.io.wavfile import write
from scipy.spatial.transform import Rotation

from . import drives, machine, motion, recording

ROOT = machine.ROOT
HERE = Path(__file__).parent
SLUGS = dict(
    zip(
        (2, 3, 4, 6, 8, 9, 10, 11, 12, 13, 14, 15, 17),
        "record canoe chair wind open press bike cello exo pack dome skate family".split(),
    )
)


def interpolate(path, u):
    return np.column_stack(
        [np.interp(u, np.linspace(0, 1, len(path)), column) for column in path.T]
    )


def waypoints(path, u):
    """Include the opening stub and the final exposure, but no unused tail."""
    grid = np.linspace(0, 1, len(path))
    t = np.unique(np.r_[grid[grid < u[-1]], u])
    xyz = interpolate(path, t)
    length = np.r_[0, np.cumsum(motion.norm(np.diff(xyz, axis=0)))]
    if not length[-1] > 0 or np.any(np.diff(u) <= 0) or u[0] < 0 or u[-1] > 1:
        raise ValueError("Invalid path or non-increasing exposure positions")
    return xyz[np.r_[True, np.diff(length) > 1e-8]], np.interp(u, t, length) / length[-1]


def plan(folder, slug, rig, override):
    scale = override.get("model_scale", 1.0)
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("Invalid display scale")
    prefix = str(rig["id"]) + "_"
    with np.load(folder / (slug + ".npz")) as file:
        origin = file[prefix + "base"][0, :16, :2].mean(0, dtype=float)
        origin = np.r_[np.round(origin, 5), override.get("origin_z", 0.0)]
        moves = []
        for start, stop, label, _ in rig["segments"]:
            if label in ("hold", "retract"):
                continue
            key = f"{prefix}{start}_"
            u = file[key + "u"]
            radius, lead = file[key + "material"]
            path = file[key + "trace"].astype(float)
            tip = file[prefix + "tip"]
            frames = file[prefix + "frames"]
            reference = tip[(frames >= start) & (frames < stop)]
            if (
                len(u) != stop - start
                or motion.norm(interpolate(path, u) - reference).max() > 0.0001
            ):
                raise ValueError(f"{slug} has a different printing curve at {start}")
            xyz, progress = waypoints(path, u)
            moves.append((start, stop, label, radius, lead, xyz, progress))
        points = np.concatenate([m[5] for m in moves]) - origin
        points /= scale
        r = float(motion.norm(points[:, :2]).max())
        z = float(points[:, 2].max())
        old = file[prefix + "base"][0]
    # The archived moving pivots only suggest a workspace extent. Never replay
    # their motion or reuse their old drum coordinates on the new machine.
    profile = dict(
        reach=round(
            max(1.45, r * 1.9, float(motion.norm(old[:16, :2] - origin[:2]).mean()) - 0.29), 3
        ),
        rail=0.45,
        tool=0.54,
        crown=round(max(float(old[-8:, 2].mean()) - origin[2], z + 1.6 + 1.55 * r), 3),
        mass=1.28,
        preload=2.5,
        reserve=round(max(8.0, 5 * z + 2 * r), 2),
    )
    settings = dict(
        origin_z=0.0,
        model_scale=1.0,
        exposures=None,
        yaw=0.0,
        speed_mm_s=160.0,
        ram_diameter_mm=50.0,
        deck_m=0.0,
        tower=[round(max(1.2, 1.25 * r), 3), round(max(1.2, 1.4 * r), 3)],
    )
    for key, value in override.items():
        if key in profile:
            profile[key] = value
        elif key in settings:
            settings[key] = value
        else:
            raise ValueError(f"Unknown option {key}")
    rot = Rotation.from_euler("z", -settings["yaw"], degrees=True)
    job = ["; Virtual K6 film job only", "G21", "G90", "G92 X0 Y0 Z0", "M83", "M302 P1", "T0"]
    passes = []
    paths = {}
    safe = z + 0.105
    speed = settings["speed_mm_s"]
    ram = settings["ram_diameter_mm"]
    if not np.isfinite(
        [*profile.values(), speed, ram, settings["yaw"], settings["deck_m"], *settings["tower"]]
    ).all():
        raise ValueError("Non-finite profile")
    if min(speed, ram) <= 0:
        raise ValueError("Specify positive speed and ram diameter")
    for i, (start, stop, label, radius, lead, points, progress) in enumerate(moves):
        xyz = rot.apply(points - origin) / scale
        job.extend(
            [
                f"; {label} {start}",
                f"G1 Z{1000*safe:.5f} F12000",
                "G1 X%.5f Y%.5f F12000" % tuple(1000 * xyz[0, :2]),
                f"G1 Z{1000*xyz[0,2]:.5f} F6000",
            ]
        )
        # Nominal elliptical bead 2r wide, 1.6r high. E in mm of ram stroke.
        ds = motion.norm(np.diff(xyz, axis=0))
        feed = ds * 1000 * (2000 * radius / scale / ram) ** 2 * 0.8
        for p, e in zip(xyz[1:], feed):
            job.append("G1 X%.5f Y%.5f Z%.5f E%.7f F%.2f" % (*tuple(1000 * p), e, speed * 60))
        job.append("G1 Z%.5f F6000" % (1000 * (xyz[-1, 2] + 0.06)))
        paths[f"path{i}"] = xyz
        paths[f"u{i}"] = progress
        passes.append(
            dict(
                start=start,
                stop=stop,
                label=label,
                radius_m=float(radius),
                lead_m=float(lead),
                length_m=float(ds.sum() * scale),
                ram_mm=float(feed.sum()),
            )
        )
    if settings["exposures"] is not None:
        for item, count in zip(passes, settings["exposures"], strict=True):
            if not isinstance(count, int) or count < 2:
                raise ValueError("Invalid pass length")
            item["exposures"] = count
    job.append("M400")
    info = dict(
        slug=slug,
        rig=rig["id"],
        origin_m=origin.tolist(),
        profile=profile,
        **settings,
        passes=passes,
    )
    return info, paths, "\n".join(job) + "\n"


def sample_moves(feed, items, paths, stretch):
    active = np.flatnonzero(feed > 0)
    groups = np.split(active, np.flatnonzero(np.diff(active) > 80) + 1)
    if len(groups) != len(items) or not active.size:
        raise ValueError("The scheduled extrusion groups do not match the selected passes")
    steps = []
    cuts = [0]
    for i, (g, p) in enumerate(zip(groups, items)):
        emitted = feed[g].cumsum()
        if abs(emitted[-1] - p["ram_mm"]) > max(0.002, 1.0e-5 * p["ram_mm"]):
            raise ValueError(f"Check extrusion on pass {i}")
        u = paths[f"u{i}"]
        count = p.get("exposures", max(2, round(len(u) * stretch)))
        progress = np.interp(np.linspace(0, len(u) - 1, count), np.arange(len(u)), u)
        selected = np.rint(np.interp(progress, emitted / emitted[-1], g)).astype(int)
        if np.any(np.diff(selected) <= 0):
            raise ValueError(f"Too few distinct solver steps on pass {i}. Reduce stretch or speed.")
        steps.extend(selected)
        cuts.append(len(steps))
    return np.array(steps), cuts, groups


def prepare(rrd, out, info, paths, stretch):
    meta, data = recording.read_recording(rrd)
    steps, cuts, groups = sample_moves(data[recording.FEED].ravel(), info["passes"], paths, stretch)
    del meta, data

    def extras(meta, data, world, state, report, tracks, layout):
        layout.update(fps=25, cuts=cuts, film=info)
        speeds, force = drives.drives(meta, data)
        audio, rps = drives.synthesize(speeds, force, steps, cuts)
        audio *= 0.65 / max(abs(audio).max(), 1.0e-9)
        write(out / "motors.wav", drives.RATE, audio.astype("f"))
        report["pass_errors_mm"] = []
        pose = Rotation.from_euler("z", info["yaw"], degrees=True)
        with (out / "frames.csv").open("w", newline="") as f:
            log = csv.writer(f)
            log.writerow(
                [
                    "frame",
                    "pass",
                    "source_frame",
                    "sim_step",
                    "recording_s",
                    "sample",
                    *drives.DRUMS,
                ]
            )
            for i, (p, g) in enumerate(zip(info["passes"], groups)):
                a, b = cuts[i : i + 2]
                path = paths[f"path{i}"]
                length = np.r_[0, np.cumsum(motion.norm(np.diff(path, axis=0)))]
                progress = data[recording.FEED].ravel()[g].cumsum() / p["ram_mm"]
                expected = np.column_stack(
                    [np.interp(progress * length[-1], length, v) for v in path.T]
                )
                error = 1000 * motion.norm(data[recording.POINT][g] - expected).max()
                report["pass_errors_mm"].append(float(error))
                if error > max(2.0, p["radius_m"] * 500):
                    raise ValueError(
                        f"Pass {i} deviates by {error:.2f} mm. Check the fixed layout or reduce speed."
                    )
                nodes = np.unique(np.r_[np.arange(g[0], g[-1], 5), steps[a:b], g[-1]])
                tracks[f"course{i}"] = (
                    pose.apply(data[recording.POINT][nodes]) * info.get("model_scale", 1.0)
                    + info["origin_m"]
                    - [0, 0, p["lead_m"]]
                )
                tracks[f"time{i}"] = nodes * meta["dt"]
                tracks[f"sample{i}"] = np.searchsorted(nodes, steps[a:b])
                for j, q in enumerate(np.linspace(p["start"], p["stop"] - 1, b - a), a):
                    log.writerow([j + 1, i, q, steps[j], steps[j] * meta["dt"], 1920 * j, *rps[j]])
        if any(report["missed_steps"].values()):
            raise ValueError("Missed steps. Check the profile before rendering.")

    motion.bake(rrd, steps, out, extra=extras)


def write_json(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")


def run(args, slug, rig):
    index = args.only_pass
    if index is not None:
        strokes = [s for s in rig["segments"] if s[2] not in ("hold", "retract")]
        if not 0 <= index < len(strokes):
            raise ValueError("No such pass on this rig")
        rig = dict(rig, segments=[strokes[index]])
    info, paths, program = plan(args.paths, slug, rig, args.options)
    info["trail_index"] = sum(
        kind not in ("hold", "retract")
        for prior in json.loads((args.paths / (slug + ".json")).read_text())
        if prior["id"] < rig["id"]
        for _, _, kind, _ in prior["segments"]
    )
    out = args.out.resolve() / slug / str(rig["id"])
    if index is not None:
        out = out / f"pass-{index}"
        info["trail_index"] += index
    out.mkdir(parents=True, exist_ok=True)
    write_json(out / "proposal.json", info)
    print(
        f"{slug}/{rig['id']}  {len(info['passes'])} passes  {sum(p['length_m'] for p in info['passes']):.2f} m",
        flush=True,
    )
    if not args.build:
        return
    machine.fixed_machine(out, **info["profile"])
    cfg = out / "config.g"
    scene = out / "machine.usda"
    job = out / "job.gcode"
    job.write_text(program)
    can = out / "job.can"
    take = out / "take.rrd"
    stamp = out / "capture.json"
    sources = [
        job,
        scene,
        cfg,
        machine.ROOT / "RRF/build/rrf_simulator",
        HERE / "capture.mjs",
        HERE / "recording.py",
        ROOT / "src/wasm/cable_solver/target/native/physics.node",
    ]
    identities = {f.name: recording.sha(f) for f in sources}
    identities["revision"] = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip()
    if args.fresh or not (
        stamp.exists()
        and take.exists()
        and can.exists()
        and json.loads(stamp.read_text())
        == dict(inputs=identities, can=recording.sha(can), rrd=recording.sha(take))
    ):
        machine.compile_job(job, cfg, can)
        recording.capture(scene, cfg, job, can, take)
        write_json(stamp, dict(inputs=identities, can=recording.sha(can), rrd=recording.sha(take)))
    else:
        print("Reused verified CAN and RRD", flush=True)
    edit = out / ("edit-" + str(args.stretch))
    edit_inputs = dict(
        rrd=recording.sha(take),
        settings=info,
        stretch=args.stretch,
        paths=recording.sha(args.paths / (slug + ".npz")),
        bake={
            p.name: recording.sha(p)
            for p in (
                HERE / "makers.py",
                HERE / "motion.py",
                HERE / "sag.py",
                HERE / "drives.py",
                ROOT / "scripts/film_checks.py",
            )
        },
    )
    marker = edit / "bake.json"
    products = [
        edit / f for f in ("layout.json", "motion.npz", "frames.csv", "motors.wav", "checks.json")
    ]
    if (
        marker.exists()
        and all(p.exists() for p in products)
        and json.loads(marker.read_text())
        == dict(inputs=edit_inputs, outputs=[recording.sha(p) for p in products])
    ):
        print("Reused baked geometry and audio")
    else:
        prepare(take, edit, info, paths, args.stretch)
        write_json(marker, dict(inputs=edit_inputs, outputs=[recording.sha(p) for p in products]))
    if args.blender:

        def blender(script, scene, *tail):
            subprocess.run(
                [
                    args.blender,
                    "-b",
                    "--factory-startup",
                    "--disable-autoexec",
                    *([scene] if scene else []),
                    "--python-exit-code",
                    "1",
                    "-P",
                    HERE / script,
                    "--",
                    *tail,
                ],
                check=True,
            )

        if args.studio:
            asset = ROOT / "output/makers-hp5r/studio/Machine.blend"
            if not asset.exists():
                blender("studio/template.py", ROOT / "output/cobalt/logo/animated.blend")
            if (
                info["profile"]["tool"] < 0.2
                or info["profile"]["rail"] + (info["origin_m"][2] - info["deck_m"]) / info["model_scale"] < 0.20
            ):
                raise ValueError(
                    "Adapt the studio barrel or station geometry to this profile first"
                )
            blender(
                "studio/dress.py", args.paths.parent / "scenes" / (slug + ".blend"), edit, asset
            )
            target = edit / "Print.blend"
        else:
            blender("preview.py", None, edit)
            target = edit / "Inspection.blend"
        blender("audit.py", target, edit, edit / (target.stem + "-audit.json"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", choices=["all", *SLUGS.values()])
    parser.add_argument("--paths", type=Path, default=ROOT / "output/makers-cycles/paths")
    parser.add_argument("--out", type=Path, default=ROOT / "output/makers-hp5r/passes")
    parser.add_argument("--profile", type=Path, help="JSON overrides for this machine")
    parser.add_argument(
        "--build", action="store_true", help="Run the host and native solver for this clip"
    )
    parser.add_argument("--fresh", action="store_true", help="Ignore the cached recording")
    parser.add_argument("--rig", type=int)
    parser.add_argument(
        "--only-pass",
        type=int,
        help="Capture a single zero-based deposition pass in its own folder",
    )
    parser.add_argument("--stretch", type=float, default=1.0)
    parser.add_argument("--blender", help="Also build and check a packed rig")
    parser.add_argument(
        "--studio",
        action="store_true",
        help="Use the archived set, finished hardware and deposited bead",
    )
    args = parser.parse_args()
    if args.studio and not args.blender:
        parser.error("Supply --blender for a studio scene")
    if args.blender:
        args.build = True
    args.options = json.loads(args.profile.read_text()) if args.profile else {}
    if args.stretch <= 0 or not np.isfinite(args.stretch):
        parser.error("Use a positive length multiplier")
    if args.clip == "all" and (args.profile or args.build or args.only_pass is not None):
        parser.error("Use a named clip for a custom profile or capture")
    for slug in SLUGS.values() if args.clip == "all" else [args.clip]:
        rigs = json.loads((args.paths / (slug + ".json")).read_text())
        if args.rig is not None:
            rigs = [r for r in rigs if r["id"] == args.rig]
            if not rigs:
                parser.error("Unknown rig")
        for rig in rigs:
            run(args, slug, rig)


if __name__ == "__main__":
    main()
