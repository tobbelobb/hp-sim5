"""Encode the untouched Cycles plates and make a fixed-crop motion check."""

import csv
import json
from pathlib import Path
import subprocess as sp
from fractions import Fraction

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parents[3] / "output/filament"


def encode(name, options):
    target = HERE / name
    sp.run(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-xerror",
            "-nostdin",
            "-n",
            "-framerate",
            "24",
            "-start_number",
            "1",
            "-i",
            str(HERE / "frames/gear-%04d.png"),
            "-frames:v",
            "65",
            "-an",
            *options,
            "-movflags",
            "+faststart",
            str(target),
        ],
        check=True,
    )
    metadata = json.loads(
        sp.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=time_base,r_frame_rate,width,height:frame=best_effort_timestamp",
                "-of",
                "json",
                str(target),
            ]
        )
    )
    stream = metadata["streams"][0]
    assert (stream["width"], stream["height"]) == (1920, 800)
    assert Fraction(stream["r_frame_rate"]) == 24
    frames = metadata["frames"]
    assert len(frames) == 65
    tb = Fraction(stream["time_base"])
    assert all(
        int(f["best_effort_timestamp"]) * tb == Fraction(i, 24) for i, f in enumerate(frames)
    )
    sp.run(
        ["ffmpeg", "-loglevel", "error", "-xerror", "-i", str(target), "-f", "null", "-"],
        check=True,
    )
    print(target.name, "65 frames at 24 fps, decoded and verified")


def review():
    t = np.load(HERE / "travel.npz")
    project = np.loadtxt(HERE / "projected.csv", delimiter=",", skiprows=1)
    assert len(project) == 65
    travel = t["travel9"]
    reverse = 1 + int(np.argmin(travel))
    print(
        "Forward stroke",
        -min(travel),
        "mm, reversal frame",
        reverse,
        "return",
        travel[-1] - min(travel),
        "mm",
    )
    # Measure which side of the eye plane the material point lies on.
    index = np.argmin(abs(t["s9"] - (0.128 - 0.32) * 31.68))
    y = t["path9"][:, index, 1] + 290.0
    through = np.flatnonzero(np.diff(np.signbit(y))) + 1
    assert len(through) == 2 and through[0] < reverse < through[1]
    print("Dye crosses the front bore between", [(int(k), int(k + 1)) for k in through])
    rows = (1, int(through[0]), reverse, 65)
    labels = ("Moving out", "Passing through the eye", "Turning back", "Through the eye again")
    font = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    title = ImageFont.truetype(font, 24)
    small = ImageFont.truetype(font, 18)
    sheet = Image.new("RGB", (1408, 984), "#151719")
    draw = ImageDraw.Draw(sheet)
    draw.text(
        (34, 20),
        "Watch the double ink mark on the braid and the orange marks on the rims.",
        fill="#fdfaf4",
        font=title,
    )
    with (HERE / "review.csv").open("w", newline="") as log:
        writer = csv.writer(log)
        writer.writerow(
            [
                "frame",
                "time_s",
                "dye_mm_inside_eye",
                "lateral_turn_deg",
                "I_front_deg",
                "lateral_lacquer_pixels",
                "I_front_lacquer_pixels",
            ]
        )
        previous = None
        for num, row in enumerate(project, 1):
            with Image.open(HERE / f"frames/gear-{num:04}.png") as im:
                assert im.size == (1920, 800)
                if num in rows:
                    k = rows.index(num)
                    x0, y0 = 34 + 676 * (k % 2), 72 + 451 * (k // 2)
                    draw.text((x0, y0), labels[k], font=title, fill="#efb973")
                    draw.text(
                        (x0 + 660, y0 + 4),
                        f"Frame {num}   ·   {(num-1)/24:.3f} s",
                        anchor="ra",
                        font=small,
                        fill="#e8e4de",
                    )
                    sheet.paste(im.crop((604, 116, 1264, 512)), (x0, y0 + 36))
                # Presence check around the projected witness marks. A mark
                # is allowed to be occluded behind a cheek or its bolt.
                counts = []
                for x, y0 in row[5:].reshape(2, 2).round().astype(int):
                    r, g, b = np.asarray(
                        im.crop((x - 8, y0 - 8, x + 9, y0 + 9)), dtype=float
                    ).transpose(2, 0, 1)
                    counts.append(int(((r > 60) & (r > 1.55 * g) & (g > 1.32 * b)).sum()))
                tile = np.asarray(im.crop((700, 160, 1190, 520)), dtype=float)
                if previous is not None:
                    assert np.abs(tile - previous).mean() > 0.2
                previous = tile
            writer.writerow(
                [
                    num,
                    (num - 1) / 24,
                    y[num - 1],
                    *np.degrees([t["angle9"][num - 1], t["angle60"][num - 1]]),
                    *counts,
                ]
            )
    sheet.save(HERE / "reversal.png")
    result = np.loadtxt(HERE / "review.csv", delimiter=",", skiprows=1)
    print("Frames with lacquer near projected marks", np.sum(result[:, -2:] >= 12, axis=0))


if __name__ == "__main__":
    review()
    encode(
        "running-gear.mp4",
        ["-c:v", "libx264", "-preset", "slow", "-crf", "12", "-pix_fmt", "yuv420p"],
    )
    encode(
        "running-gear-edit.mov", ["-c:v", "prores_ks", "-profile:v", "3", "-pix_fmt", "yuv422p10le"]
    )
