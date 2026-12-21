"""Render a proof sheet or a 720p25 printing clip from a checked Makers scene."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess as sp
from .recording import sha


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("--blender", default="blender")
    parser.add_argument(
        "--full",
        action="store_true",
        help="Render all frames with OptiX and encode a film with motors",
    )
    args = parser.parse_args()
    scene = args.scene.resolve()
    out = scene.parent
    studio = Path(__file__).parent / "studio"
    cuts = json.loads((out / "layout.json").read_text())["cuts"]
    audit = json.loads((out / (scene.stem + "-audit.json")).read_text())
    if (
        audit["frames"] != cuts[-1]
        or audit["sha256"] != json.loads((out / "layout.json").read_text())["sha256"]
    ):
        raise ValueError("Run the matching scene audit first")
    mode = "full" if args.full else "proof"
    frames = (
        list(range(1, cuts[-1] + 1))
        if args.full
        else [f for a, b in zip(cuts, cuts[1:]) for f in (a + 1, (a + b + 1) // 2, b)]
    )
    key = hashlib.sha256(
        "".join(sha(p) for p in (scene, studio / "frames.py", studio / "device.py")).encode()
    ).hexdigest()[:16]
    target = out / "plates" / key / mode
    target.mkdir(parents=True, exist_ok=True)
    if any(not (target / f"{i:04d}.png").is_file() for i in frames):
        with (out / (mode + ".log")).open("a") as log:
            sp.run(
                [
                    args.blender,
                    "-b",
                    "--factory-startup",
                    "--disable-autoexec",
                    scene,
                    "-t",
                    "7",
                    "--python-exit-code",
                    "1",
                    "-P",
                    studio / "frames.py",
                    "--",
                    target,
                    mode,
                    json.dumps(frames),
                ],
                stdout=log,
                stderr=sp.STDOUT,
                check=True,
            )
    if not args.full:
        result = scene.with_suffix(".jpg")
        sp.run(
            [
                "montage",
                *[target / f"{i:04d}.png" for i in frames],
                "-tile",
                "3x",
                "-background",
                "#171d24",
                "-geometry",
                "424x+1+1",
                result,
            ],
            check=True,
        )
    else:
        result = scene.with_suffix(".mp4")
        tmp = target / "new.mp4"
        sp.run(
            [
                "ffmpeg",
                "-v",
                "error",
                "-y",
                "-framerate",
                "25",
                "-start_number",
                "1",
                "-i",
                target / "%04d.png",
                "-i",
                out / "motors.wav",
                "-vf",
                "scale=1280:720:flags=lanczos:out_color_matrix=bt709:out_range=tv,format=yuv420p,setsar=1",
                "-c:v",
                "libx264",
                "-preset",
                "slow",
                "-crf",
                "14",
                "-colorspace",
                "bt709",
                "-color_primaries",
                "bt709",
                "-color_trc",
                "bt709",
                "-c:a",
                "aac",
                "-b:a",
                "256k",
                "-movflags",
                "+faststart",
                tmp,
            ],
            check=True,
        )
        sp.run(["ffmpeg", "-v", "error", "-xerror", "-i", tmp, "-f", "null", "-"], check=True)
        tmp.replace(result)
    print(result)


if __name__ == "__main__":
    main()
