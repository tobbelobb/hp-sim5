"""Rebuild the approved Makers reel from its archived sets and print paths."""

import argparse
import hashlib
from .recording import sha
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
import sys
from .makers import ROOT, HERE, SLUGS

OUT = ROOT / "output/makers-hp5r/reel"
ARCHIVE = ROOT / "output/makers-cycles"
# Tool length, local datum, first frame of the original product reveal
SHOTS = dict(
    chair=(0.29, 0.18, 180),
    wind=(0.45, 0.70, 179),
    open=(0.24, 0.06, 162),
    press=(0.34, 0.30, 112),
    bike=(0.24, 0.05, 174),
    cello=(0.23, 0.09, 161),
    exo=(0.23, 0.01, 148),
    pack=(0.26, 0.27, 176),
    skate=(0.23, 0.06, 153),
)


def takes():
    for slug, (tool, z, end) in SHOTS.items():
        profile = dict(tool=tool, origin_z=z, rail=round(tool - 0.035, 3))
        if slug == "wind":
            for i, (level, frames) in enumerate(zip([0.70, 1.39, 1.93], [66, 58, 55])):
                yield slug, 0, i, dict(
                    profile, origin_z=level, reach=2.45, crown=5.1 - level, tower=[1.95, 1.95]
                ), frames
            continue
        if slug == "exo":
            profile.update(exposures=[49, 60, 39])
        yield slug, 0, None, profile, end
    for slug, heights, scale, reach, crown, tool in [
        ("record", [3.0, 9.0, 11.8], 3.2, 1.65, 19, 0.36),
        ("dome", [18, 28.5, 38.5], 18.0, 3.45, 87, 0.34),
    ]:
        for i, z in enumerate(heights):
            profile = dict(
                tool=tool,
                origin_z=z,
                rail=tool - 0.04,
                model_scale=scale,
                reach=reach,
                crown=(crown - z) / scale,
                tower=[reach * 0.8, reach * 0.88],
            )
            yield slug, 0, i, profile, ([62, 53, 135] if slug == "record" else [71, 57, 61])[i]
    for rig in range(3):
        yield "family", rig, None, dict(
            tool=0.23,
            rail=0.19,
            origin_z=0.06,
            reach=1.13,
            tower=[0.97, 1.28],
            yaw=20,
            exposures=[[33, 46, 171], [30, 42, 99], [42, 57]][rig],
        ), [250, 171, 99][rig]


def jobs():
    for slug, rig, i, profile, n in takes():
        name = slug + (f"-{i}" if i is not None else f"-{rig}" if rig else "")
        folder = OUT / "jobs" / slug / str(rig)
        opts = ["--rig", str(rig)]
        parts = json.loads((ARCHIVE / "paths" / f"{slug}.json").read_text())[rig]["segments"]
        lengths = [h - a for a, h, k, _ in parts if k not in ("hold", "retract")]
        if i is not None:
            folder = folder / f"pass-{i}"
            opts += ["--only-pass", str(i)]
            lengths = [lengths[i]]
        stretch = min(
            (round(n / sum(lengths) + x / 10000, 5) for x in range(-150, 151)),
            key=lambda t: (abs(n - sum(round(k * t) for k in lengths)), abs(t - n / sum(lengths))),
        )
        yield name, folder / ("edit-" + str(stretch)), slug, profile, opts + [
            "--stretch",
            str(stretch),
        ]


def workshop(blender, log):
    dirs = [j[1] for j in jobs() if j[2] == "family"]
    dest = dirs[0] / "Workshop.blend"
    recipe = HERE / "studio/replicas.py"
    inputs = [sha(f) for f in [recipe, *[p / "Print.blend" for p in dirs]]]
    stamp = dest.with_suffix(".json")
    for p in dirs:
        assert (
            json.loads((p / "Print-audit.json").read_text())["sha256"]
            == json.loads((p / "layout.json").read_text())["sha256"]
        )
    if not (stamp.exists() and dest.exists() and json.loads(stamp.read_text()) == inputs):
        subprocess.run(
            [
                blender,
                "-b",
                "--factory-startup",
                "--disable-autoexec",
                dirs[0] / "Print.blend",
                "--python-exit-code",
                "1",
                "-P",
                recipe,
                "--",
                *dirs,
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
        stamp.write_text(json.dumps(inputs))
    return dest


def plate_key(scene):
    studio = HERE / "studio"
    return hashlib.sha256(
        "".join(sha(p) for p in (scene, studio / "frames.py", studio / "device.py")).encode()
    ).hexdigest()[:16]


def render_job(name, edit, stage, blender, log):
    scene = workshop(blender, log) if name == "family" else edit / "Print.blend"
    layout = json.loads((edit / "layout.json").read_text())
    cuts = layout["cuts"]
    audit = json.loads((edit / "Print-audit.json").read_text())
    assert audit["frames"] == cuts[-1] and audit["sha256"] == layout["sha256"]
    frames = list(range(1, cuts[-1] + 1))
    proof = [f for a, h in zip(cuts, cuts[1:]) for f in (a + 1, (a + h + 1) // 2, h)]
    if name == "family":
        proof = [1, 30, 51, 80, 113, 144, 157, 200, 248]
    if stage == "proof":
        frames = proof
    studio = HERE / "studio"
    key = plate_key(scene)
    dest = edit / "plates" / key
    dest.mkdir(parents=True, exist_ok=True)
    if any(not (dest / f"{f:04d}.png").exists() for f in frames):
        subprocess.run(
            [
                blender,
                "-b",
                "--factory-startup",
                "--disable-autoexec",
                scene,
                "--python-exit-code",
                "1",
                "-P",
                studio / "frames.py",
                "--",
                dest,
                "reel",
                json.dumps(frames),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    subprocess.run(
        [
            "montage",
            *[dest / f"{f:04d}.png" for f in proof],
            "-geometry",
            "320x+1+1",
            "-tile",
            "3x",
            OUT / "proof" / f"{name}.jpg",
        ],
        check=True,
    )
    (edit / "plates.txt").write_text(key)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["capture", "studio", "proof", "render"])
    parser.add_argument("names", nargs="*")
    parser.add_argument("--blender", default="blender")
    parser.add_argument("-j", type=int, default=2)
    args = parser.parse_args()
    names = {j[0] for j in jobs()}
    if set(args.names) - names:
        parser.error("Valid takes are " + ", ".join(sorted(names)))
    for part in ("logs", "profiles", "proof"):
        (OUT / part).mkdir(parents=True, exist_ok=True)

    def run(job):
        name, edit, slug, settings, opts = job
        path = OUT / "profiles" / f"{name}.json"
        path.write_text(json.dumps(settings, indent=2) + "\n")
        cmd = [
            sys.executable,
            "-m",
            "scripts.video.hp5r.makers",
            slug,
            "--build",
            "--out",
            OUT / "jobs",
            "--profile",
            path,
            *opts,
        ]
        if args.stage == "studio":
            cmd.extend(["--studio", "--blender", args.blender])
        log = OUT / "logs" / f"{name}.{args.stage}"
        with log.open("w") as f:
            if args.stage in ("proof", "render"):
                try:
                    code = render_job(name, edit, args.stage, args.blender, f)
                except Exception as exc:
                    print(exc, file=f)
                    code = 1
            else:
                code = subprocess.call(cmd, stdout=f, stderr=subprocess.STDOUT)
        print(name, "ok" if code == 0 else f"failed, see {log.name}", flush=True)
        return code

    with ThreadPoolExecutor(1 if args.stage in ("proof", "render") else args.j) as pool:
        selected = [j for j in jobs() if not args.names or j[0] in args.names]
        if args.stage in ("proof", "render"):
            selected = [j for j in selected if not j[0].startswith("family-")]
        if not selected:
            parser.error("No matching take")
        return max(pool.map(run, selected))


if __name__ == "__main__":
    sys.exit(main())
