"""Mix and assemble the checked HP5r reel. Run after reel render."""

import argparse
import csv
import json
import subprocess as sp
import sys
import numpy as np
from scipy.ndimage import maximum_filter1d, uniform_filter1d

from .reel import jobs, OUT, SHOTS, ARCHIVE, SLUGS, plate_key
from .recording import sha

DOCK = OUT.parent / "03-dock"
AUDIO = OUT / "audio"
CLIPS = OUT / "clips"
CUT = OUT / "edit"
FF = ["ffmpeg", "-hide_banner", "-v", "error", "-nostdin", "-y"]
TOTAL = 3350


def _load_archive_tools():
    source_dir = ARCHIVE / "source"
    if not source_dir.is_dir():
        raise FileNotFoundError(
            f"Missing local Makers archive source directory: {source_dir}. "
            "Restore output/makers-cycles/source before running assemble."
        )
    if str(source_dir) not in sys.path:
        sys.path.insert(0, str(source_dir))
    from catalog import rows, stem
    from signal_tools import R, S, load, save, roomtone, ease, gain
    from mix import loud

    title = {row[0]: row[1] for row in rows}
    if list(title) != list(SLUGS.values()):
        raise ValueError("Makers archive catalog slugs do not match SLUGS")
    return dict(
        rows=rows,
        stem=stem,
        title=title,
        R=R,
        S=S,
        load=load,
        save=save,
        roomtone=roomtone,
        ease=ease,
        gain=gain,
        loud=loud,
    )


def shots():
    offset = 0
    for slug in SLUGS.values():
        count = 350 if slug == "canoe" else 250
        yield slug, offset, count
        offset += count
    assert offset == TOTAL


def sections(slug):
    if slug == "canoe":
        yield slug, DOCK, 0, 287
        return
    offset = 0
    for name, p, s, _, _ in jobs():
        if s != slug:
            continue
        layout = json.loads((p / "layout.json").read_text())
        audit = json.loads((p / "Print-audit.json").read_text())
        n = layout["cuts"][-1]
        assert audit["sha256"] == layout["sha256"] and audit["frames"] == n
        assert audit["cord_intersections"] == 0 and audit["cords"] == 12
        if slug == "family":
            offset = 250 - n
        yield name, p, offset, n
        offset += n
    assert (
        offset == dict({k: v[2] for k, v in SHOTS.items()}, record=250, dome=189, family=250)[slug]
    ), (slug, offset)


def sound():
    tools = _load_archive_tools()
    R, S = tools["R"], tools["S"]
    load, save, roomtone, ease, gain, loud = (
        tools["load"],
        tools["save"],
        tools["roomtone"],
        tools["ease"],
        tools["gain"],
        tools["loud"],
    )
    # Keep every mechanical sample on the 1,920-sample frame grid.
    tracks = []
    with (OUT / "sync.csv").open("w", newline="") as f:
        out = csv.writer(f)
        out.writerow(
            [
                "take",
                "reel_frame",
                "sample",
                "sim_step",
                "recording_s",
                "A_rps",
                "B_rps",
                "C_rps",
                "D_rps",
                "I_rps",
            ]
        )
        for slug, offset, n in shots():
            motor = np.zeros((n * S, 2))
            canoe = slug == "canoe"
            for name, p, a, length in sections(slug):
                with (p / ("sound/motors.csv" if canoe else "frames.csv")).open() as progress:
                    log = list(csv.DictReader(progress))
                assert len(log) == length
                for i, row in enumerate(log):
                    assert int(row["sample"]) == i * S
                    q = offset + a + i
                    out.writerow(
                        [
                            name,
                            q + 1,
                            q * S,
                            row["sim_step"],
                            row["recording_s"],
                            *[
                                row.get(f"Spool{k}_rev_s", row.get(f"Spool{k}"))
                                for k in "ABCDI"
                            ],
                        ]
                    )
                if canoe:
                    motor = load(p / "sound/motors.wav")
                    location = load(p / "sound/location.wav")
                    continue
                audio = load(p / "motors.wav")
                assert audio.shape == (length * S, 2)
                level = np.percentile(np.sqrt(np.mean(audio.reshape(length, -1) ** 2, axis=1)), 75)
                assert level > 0
                audio *= gain(-22.8) / level
                if slug == "family":
                    # Let the newly commissioned machine take the foreground.
                    motor[a * S :] *= (1 - 0.52 * ease(np.arange(length * S) / (0.24 * R)))[:, None]
                motor[a * S : (a + length) * S] += audio
            if not canoe:
                exterior = slug in ("record", "wind", "dome")
                motor = roomtone(motor, 0.31 if exterior else 0.44, 0.075 if exterior else 0.136)
                location = load(ARCHIVE / "edit/audio" / (slug + "-location.wav"))
                location *= (
                    1.24
                    if slug in ("record", "press", "skate", "dome")
                    else 1.06 if slug == "cello" else 1.61
                )
            assert motor.shape == location.shape == (n * S, 2)
            fade = ease(np.arange(480) / 479)[:, None]
            for x in (motor, location):
                x[:480] *= fade
                x[-480:] *= fade[::-1]
            tracks.append((motor, location))
    mo, lo = [np.concatenate(group) for group in zip(*tracks)]
    # Open on the machine alone. The extra four seconds leave all score
    # phrases aligned to their original shots from the chair onward.
    sc = np.pad(load(ARCHIVE / "edit/audio/score.wav"), ((4 * R, 0), (0, 0)))
    assert sc.shape == mo.shape == (TOTAL * S, 2)
    env = np.sqrt(np.maximum(0, uniform_filter1d(np.mean(mo * mo, axis=1), int(0.62 * R))))
    sc *= (1.053 - 0.252 * ease(env / 0.045))[:, None]
    amp = gain(-18.0 - loud(mo + lo + sc)["lufs"])
    y = np.maximum(abs(mo + lo + sc), abs(mo + lo)).max(1) * amp
    level = (
        amp
        / uniform_filter1d(np.maximum(1, maximum_filter1d(y, size=2401) / gain(-2.2)), size=1729)
    )[:, None]
    report = {}
    for k, data in [
        ("motors", mo),
        ("location", lo),
        ("score", sc),
        ("machine", mo + lo),
        ("mix", mo + lo + sc),
    ]:
        x = data * level
        save(AUDIO / f"{k}.wav", x)
        report[k] = loud(x)
        if k == "mix":
            for slug, a, n in shots():
                save(AUDIO / (slug + ".wav"), x[a * S : (a + n) * S])
    assert abs(report["mix"]["lufs"] + 18) < 1 and report["mix"]["tp"] < -0.8
    print(report, flush=True)
    (AUDIO / "levels.json").write_text(json.dumps(report, indent=2) + "\n")


def sources(slug):
    h = 0
    for name, p, a, n in sections(slug):
        if slug == "family" and name != "family":
            continue
        assert h == a
        if slug == "canoe":
            yield p / "plates", 3, 1, n
        else:
            key = (p / "plates.txt").read_text().strip()
            scene = p / ("Workshop.blend" if slug == "family" else "Print.blend")
            if key != plate_key(scene):
                raise ValueError(f"Render {name} again after its scene or render settings changed")
            yield p / "plates" / key, 4, 1, n
        h += n
    end = 350 if slug == "canoe" else 250
    if h < end:
        yield ARCHIVE / "plates" / slug, 3, 250 - (end - h), end - h


def stream(slug, n):
    dest = CUT / (slug + ".mp4")
    inputs = list(sources(slug))
    assert sum(k for _, _, _, k in inputs) == n
    for folder, digits, start, length in inputs:
        for i in range(start, start + length):
            path = folder / f"{i:0{digits}d}.png"
            if not path.is_file():
                raise FileNotFoundError(path)
    tmp = dest.with_suffix(".tmp.mp4")
    scale = "scale=1280:720:flags=lanczos+accurate_rnd+full_chroma_int:out_color_matrix=bt709:out_range=tv,format=yuv420p,setsar=1"
    with sp.Popen(
        [
            *FF,
            "-f",
            "rawvideo",
            "-pixel_format",
            "yuv420p",
            "-video_size",
            "1280x720",
            "-framerate",
            "25",
            "-i",
            "-",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "slow",
            "-threads",
            "8",
            "-crf",
            "14",
            "-g",
            "50",
            "-keyint_min",
            "10",
            "-colorspace",
            "bt709",
            "-color_primaries",
            "bt709",
            "-color_trc",
            "bt709",
            tmp,
        ],
        stdin=sp.PIPE,
    ) as encoder:
        for folder, digits, start, length in inputs:
            sp.run(
                [
                    *FF,
                    "-framerate",
                    "25",
                    "-start_number",
                    str(start),
                    "-i",
                    folder / f"%0{digits}d.png",
                    "-vf",
                    scale,
                    "-frames:v",
                    str(length),
                    "-fps_mode",
                    "passthrough",
                    "-f",
                    "rawvideo",
                    "-",
                ],
                stdout=encoder.stdin,
                check=True,
            )
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError(slug)
    tmp.replace(dest)
    return dest


def mux(video, audio, dest, title, frames, meta=None):
    tmp = dest.with_suffix(".tmp.mp4")
    cmd = [*FF, "-i", video, "-i", audio]
    if meta:
        cmd += ["-f", "ffmetadata", "-i", meta, "-map_chapters", "2"]
    sp.run(
        [
            *cmd,
            "-map",
            "0:v:0",
            "-map",
            "1:a:0",
            "-c:v",
            "copy",
            "-c:a",
            "aac",
            "-b:a",
            "256k",
            "-movflags",
            "+faststart",
            "-metadata",
            "title=" + title,
            tmp,
        ],
        check=True,
    )
    sp.run([*FF, "-xerror", "-i", tmp, "-f", "null", "-"], check=True)
    info = json.loads(
        sp.check_output(
            ["ffprobe", "-v", "error", "-show_streams", "-show_chapters", "-of", "json", tmp]
        )
    )
    v, a = info["streams"][:2]
    assert (int(v["nb_frames"]), v["width"], v["height"], v["avg_frame_rate"]) == (
        frames,
        1280,
        720,
        "25/1",
    )
    assert a["sample_rate"] == "48000" and abs(float(a["duration"]) - frames / 25) < 0.001
    if meta:
        assert len(info["chapters"]) == len(SLUGS)
    tmp.replace(dest)
    print(dest.name, frames, flush=True)
    return dict(file=dest.name, frames=frames, sha256=sha(dest), seconds=frames / 25)


def encode():
    tools = _load_archive_tools()
    stem, title = tools["stem"], tools["title"]
    reports = []
    chapters = [";FFMETADATA1"]
    concat = CUT / "concat.txt"
    with concat.open("w") as f:
        for slug, a, n in shots():
            video = stream(slug, n)
            reports.append(
                mux(video, AUDIO / (slug + ".wav"), CLIPS / (stem(slug) + ".mp4"), title[slug], n)
            )
            print("file " + video.name, file=f)
            chapters.extend(
                [
                    "[CHAPTER]",
                    "TIMEBASE=1/25",
                    "START=" + str(a),
                    "END=" + str(a + n),
                    "title=" + title[slug],
                ]
            )
    meta = CUT / "chapters.txt"
    meta.write_text("\n".join(chapters) + "\n")
    reel = CUT / "film.mp4"
    sp.run([*FF, "-f", "concat", "-safe", "1", "-i", concat, "-c:v", "copy", reel], check=True)
    for name, track in [("Makers-HP5r", "mix"), ("Makers-HP5r-machine", "machine")]:
        reports.append(
            mux(
                reel,
                AUDIO / (track + ".wav"),
                OUT / (name + ".mp4"),
                "Hangprinter  •  Makers",
                TOTAL,
                meta,
            )
        )
    (OUT / "exports.json").write_text(json.dumps(reports, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["sound", "encode", "all"], default="all", nargs="?")
    args = parser.parse_args()
    for folder in (AUDIO, CLIPS, CUT):
        folder.mkdir(parents=True, exist_ok=True)
    if args.stage != "encode":
        sound()
    if args.stage != "sound":
        encode()
