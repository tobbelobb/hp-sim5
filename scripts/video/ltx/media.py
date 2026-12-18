"""Prepare and inspect an LTX motion guide without synthesizing or aligning frames."""

import csv
import json
import subprocess as sp
from contextlib import contextmanager
from fractions import Fraction

from PIL import Image, ImageChops, ImageDraw, ImageFont, ImageOps, ImageStat

FPS = 24


def probe(path):
    command = [
        "ffprobe",
        "-v",
        "error",
        "-select_streams",
        "v:0",
        "-show_entries",
        "stream=width,height,r_frame_rate,avg_frame_rate,nb_frames",
        "-of",
        "json",
        str(path),
    ]
    stream = json.loads(sp.check_output(command))["streams"][0]
    rate = Fraction(stream["avg_frame_rate"])
    if rate <= 0 or rate != Fraction(stream["r_frame_rate"]) or "nb_frames" not in stream:
        raise ValueError(f"Expected a constant-rate clip with a frame count: {path}")
    return (stream["width"], stream["height"]), rate, int(stream["nb_frames"])


def sample_map(rate, count, limit):
    """Round timestamps to nearest available source frame, keeping the first."""
    if rate < FPS:
        raise ValueError("A source of at least 24 fps avoids repeated frames")
    n = min(count * FPS // rate, limit)
    if n < 9:
        raise ValueError("Need at least nine frames at 24 fps")
    return [int(i * rate / FPS + Fraction(1, 2)) for i in range(1 + 8 * ((n - 1) // 8))]


@contextmanager
def decode(path, size, frames):
    command = [
        "ffmpeg",
        "-nostdin",
        "-v",
        "error",
        "-noautorotate",
        "-i",
        str(path),
        "-map",
        "0:v:0",
        "-frames:v",
        str(frames),
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-",
    ]
    with sp.Popen(command, stdout=sp.PIPE) as process:

        def read():
            data = process.stdout.read(size[0] * size[1] * 3)
            if len(data) != size[0] * size[1] * 3:
                raise ValueError(f"Short frame from {path}")
            return Image.frombytes("RGB", size, data)

        try:
            yield read
            if process.wait():
                raise sp.CalledProcessError(process.returncode, command)
        finally:
            # Close the decoder on early errors as well.
            if process.poll() is None:
                process.terminate()
            process.stdout.close()


@contextmanager
def encode(path, size, guide=False):
    width, height = size
    command = [
        "ffmpeg",
        "-nostdin",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-s",
        f"{width}x{height}",
        "-pix_fmt",
        "rgb24",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-crf",
        "0" if guide else "12",
        "-pix_fmt",
        "yuv444p" if guide else "yuv420p",
        "-movflags",
        "+faststart",
        str(path),
    ]
    with sp.Popen(command, stdin=sp.PIPE) as process:

        def write(frame):
            if frame.mode != "RGB" or frame.size != size:
                raise ValueError("Wrong video buffer shape")
            process.stdin.write(frame.tobytes())

        yield write
    if process.returncode:
        raise sp.CalledProcessError(process.returncode, command)


def prepare(source, still, prompt, out, size, limit, seed):
    if any(v < 64 or v % 64 for v in size):
        raise ValueError("Both dimensions must be positive multiples of 64")
    original, rate, count = probe(source)
    indices = sample_map(rate, count, limit)
    look = ImageOps.exif_transpose(Image.open(still)).convert("RGB")
    for w, h in [original, look.size]:
        if abs(w * size[1] / (h * size[0]) - 1) > 0.015:
            raise ValueError("Use matching aspect ratios for the guide, draft and look still")
    if not prompt.strip():
        raise ValueError("Supply the real-world shot description")
    out.mkdir(parents=True, exist_ok=False)
    with decode(source, original, indices[-1] + 1) as read, encode(
        out / "layout.mp4", size, guide=True
    ) as write, (out / "sample-map.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["draft_index", "time_s", "source_index", "source_time_s"])
        cursor = -1
        for i, index in enumerate(indices):
            while cursor < index:
                frame = read()
                cursor += 1
            if i == 0:
                frame.save(out / "source-first.png")
                delta = ImageChops.difference(frame.resize(size), look.resize(size))
                if max(ImageStat.Stat(delta).mean) < 2:
                    raise ValueError("Supply a separately art-directed still based on frame one")
            write(frame.resize(size, Image.Resampling.BOX))
            writer.writerow([i, i / FPS, index, float(index / rate)])
    look.resize(size, Image.Resampling.LANCZOS).save(out / "look.png")
    job = dict(
        width=size[0],
        height=size[1],
        frames=len(indices),
        fps=FPS,
        seed=seed,
        prompt=prompt.strip(),
    )
    (out / "shot.json").write_text(json.dumps(job, indent=2) + "\n")
    return job


def compare(out):
    """Keep the original pixels side by side, including any geometry drift."""
    guide = out / "layout.mp4"
    raw = out / "draft-model.mp4"
    size, rate, count = probe(guide)
    if rate != FPS or probe(raw) != (size, rate, count):
        raise ValueError(
            "Check guide and output frame rates, dimensions and lengths before comparing"
        )
    w, h = size
    row_size = (w * 2 + 4, h + 40)
    sheet = Image.new("RGB", (row_size[0], row_size[1] * 3))
    rows = (0, count // 2, count - 1)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 16)
    except OSError:
        font = ImageFont.load_default()
    with decode(guide, size, count) as source, decode(raw, size, count) as result, encode(
        out / "side-by-side.mp4", row_size
    ) as write:
        for i in range(count):
            panel = Image.new("RGB", row_size, "#121515")
            draw = ImageDraw.Draw(panel)
            for x, image, label in [(0, source(), "Source"), (w + 4, result(), "LTX 2.5")]:
                panel.paste(image, (x, 40))
                draw.text(
                    (x + 12, 9),
                    f"{label}    Frame {i+1}    {i / FPS:.3f} s",
                    fill="white",
                    font=font,
                )
            write(panel)
            if i in rows:
                panel.save(out / f"compare-{i+1:03}.png")
                sheet.paste(panel, (0, rows.index(i) * row_size[1]))
    sheet.save(out / "contact-sheet.png")
    # Keep generated audio out of the picture edit. No video re-encode.
    sp.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-nostdin",
            "-n",
            "-i",
            str(raw),
            "-map",
            "0:v:0",
            "-c:v",
            "copy",
            "-movflags",
            "+faststart",
            str(out / "draft.mp4"),
        ],
        check=True,
    )
