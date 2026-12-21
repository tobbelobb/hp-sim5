"""Run a K6 job in isolation or bake selected steps of an existing take."""

from argparse import ArgumentParser, ArgumentTypeError
import csv
from pathlib import Path
import subprocess
import shutil

import numpy as np
from scipy.io.wavfile import write

from .recording import capture
from .machine import compile_job, fixed_machine
from .motion import bake
from .drives import drives, synthesize, RATE, DRUMS
from .sag import String


def shot(text):
    """Parse a range with explicit native step numbers, excluded stop."""
    try:
        start, stop, stride = map(int, text.split(":"))
        if not (0 <= start < stop and stride > 0):
            raise ValueError
        return range(start, stop, stride)
    except ValueError as exc:
        raise ArgumentTypeError("Expected START:STOP:STRIDE in solver steps") from exc


def record(args):
    directory = args.directory.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    job = directory / "job.gcode"
    if args.gcode.resolve() != job:
        shutil.copyfile(args.gcode, job)
    fixed_machine(
        directory,
        reach=args.reach,
        tool=args.tool,
        rail=args.rail,
        crown=args.crown,
        reserve=args.reserve,
        mass=args.mass,
        preload=args.preload,
    )
    can = directory / "job.can"
    config = directory / "config.g"
    compile_job(job, config, can)
    capture(directory / "machine.usda", config, job, can, directory / "take.rrd")


def edit(args):
    directory = args.directory.resolve()
    steps = np.concatenate([np.array(x) for x in args.shot])
    cuts = np.cumsum([0] + [len(x) for x in args.shot]).tolist()

    def sound(meta, data, world, state, report, tracks, layout):
        rates, force = drives(meta, data)
        y, frame_rates = synthesize(rates, force, steps, cuts, fps=args.fps)
        y *= 0.65 / max(abs(y).max(), 1.0e-9)
        write(directory / "motors.wav", RATE, y.astype("f"))
        layout.update(cuts=cuts, fps=args.fps)
        with (directory / "frames.csv").open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                ["frame", "sim_step", "recording_s", "audio_sample"] + [k + "_rev_s" for k in DRUMS]
            )
            for i, k in enumerate(steps):
                writer.writerow([i + 1, k, k * meta["dt"], i * (RATE // args.fps), *frame_rates[i]])

    model = String(density=args.density, drag=args.drag, quadratic_drag=args.quadratic_drag)
    bake(args.recording, steps, directory, model, extra=sound)
    if args.blender:
        here = Path(__file__).parent
        blender = [args.blender, "-b", "--factory-startup", "--disable-autoexec"]

        def run(script, *inputs):
            subprocess.run(
                [
                    *blender,
                    *inputs,
                    "--python-exit-code",
                    "1",
                    "-P",
                    here / script,
                    "--",
                    directory,
                ],
                check=True,
            )

        run("preview.py")
        run("audit.py", directory / "Inspection.blend")


def main():
    parser = ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(required=True)
    command = sub.add_parser(
        "record", help="generate a matching scene and config, then run RRF and hp-sim-3d"
    )
    command.add_argument("gcode", type=Path)
    command.add_argument("directory", type=Path, help="dedicated output directory")
    for key, help_text in [
        ("reach", "lateral home span, m"),
        ("tool", "tip to upper carriage eye, m"),
        ("rail", "fixed upper lateral eye Z relative to home tip, m"),
        ("crown", "height of upper return wheel relative to home tip, m"),
    ]:
        command.add_argument("--" + key, type=float, required=True, help=help_text)
    command.add_argument("--mass", type=float, default=1.28, help="moving mass, kg")
    command.add_argument(
        "--preload", type=float, default=2.5, help="home side preload per strand, N"
    )
    command.add_argument(
        "--reserve", type=float, default=8.0, help="initial drum storage per cord, m"
    )
    command.set_defaults(run=record)
    command = sub.add_parser(
        "bake",
        help="export native-frame meshes, figures, motor stem and optional Blender inspection scene",
    )
    command.add_argument("recording", type=Path)
    command.add_argument("directory", type=Path)
    command.add_argument(
        "--shot",
        action="append",
        type=shot,
        required=True,
        metavar="START:STOP:STRIDE",
        help="zero-based solver steps with exclusive stop. Repeat for each shot.",
    )
    command.add_argument("--fps", type=int, default=25)
    command.add_argument("--density", type=float, default=String.density)
    command.add_argument("--drag", type=float, default=String.drag)
    command.add_argument("--quadratic-drag", type=float, default=String.quadratic_drag)
    command.add_argument("--blender", help="Blender executable for the packed inspection scene")
    command.set_defaults(run=edit)
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
