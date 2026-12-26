"""Turn G-code into a print file that hp-sim-3d's Upload File button plays.

The simulator plays what firmware sends to the motors, so G-code first goes
through a real firmware planner running on this computer:

  ReprapFirmware writes CAN motion packets (.can):
    python3 scripts/compile_gcode.py ~/Downloads/benchy.gcode --firmware rrf

  Klipper writes MCU serial traffic (.serial):
    .venv/bin/python scripts/compile_gcode.py ~/Downloads/benchy.gcode --firmware klipper

The default machine, hp4_w_line_layers, is what hp-sim-3d starts with: Hangprinter
version 4 with Line Layering on. Pass --machine for any other; --list shows them.
The output lands next to the G-code unless -o is given.
"""
import argparse
import importlib.util
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import machines  # noqa: E402

RRF_SIMULATOR = ROOT / 'RRF/build/rrf_simulator'
KLIPPY = ROOT / 'klipper/klippy/klippy.py'
KLIPPER_DICT = ROOT / 'public/klipper/linux_mcu/klipper.dict'
SUFFIX = {'rrf': '.can', 'klipper': '.serial'}
# hp-sim-3d's start-up state: the HP4 scene with Line Layering on.
DEFAULT_MACHINE = 'hp4_w_line_layers'


def compile_rrf(gcode, rrf_config, target):
    """Plan gcode with the host build of ReprapFirmware and write its CAN packets to target."""
    with tempfile.TemporaryDirectory(prefix='compile-gcode-') as temporary:
        work = Path(temporary)
        shutil.copytree(ROOT / 'RRF/run/vsd/sys', work / 'sys')
        # Many jobs, including the example prints, assume an already hot tool,
        # and RRF silently skips cold extrusion. Warm the virtual heater in this
        # temporary VSD only, never in the printer config. A job's own
        # M104/M109 still sets its temperature afterwards.
        with (work / 'sys' / Path(rrf_config).name).open('a') as config:
            config.write('\nM109 S200\n')
        (work / 'gcodes').mkdir()
        shutil.copyfile(gcode, work / 'gcodes/job.gcode')
        capture = work / 'job.csv'
        subprocess.run([str(RRF_SIMULATOR), '--vsd', str(work), '--gcode', 'gcodes/job.gcode',
            '-c', 'sys/' + Path(rrf_config).name, '--can-log', str(capture)], cwd=ROOT, check=True)
        subprocess.run([sys.executable, str(ROOT / 'RRF/csv2can.py'), str(capture)], check=True)
        target.parent.mkdir(parents=True, exist_ok=True)
        packets = capture.with_suffix('.can')
        if not packets.stat().st_size:
            raise ValueError('The firmware sent no motor commands. Check that the job contains motion.')
        # Stage on the destination filesystem so readers only see complete jobs.
        with tempfile.TemporaryDirectory(dir=target.parent) as staging:
            staged = Path(staging) / 'job.can'
            shutil.copyfile(packets, staged)
            staged.replace(target)


def compile_klipper(gcode, klipper_config, target):
    """Plan gcode with Klipper's batch mode and write its MCU serial traffic to target."""
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        timing, packets = Path(tmp) / 'timing', Path(tmp) / 'packets'
        config = ROOT / klipper_config
        # Slideprinter reserves a GPIO bank for live Linux MCU use. Batch
        # output only needs a valid pin name in the simulated MCU dictionary.
        source = config.read_text()
        placeholder = 'gpiochipREPLACE_ME_WITH_FAKE_GPIO_CHIP_NUMBER/'
        if placeholder in source:
            config = Path(tmp) / 'printer.cfg'
            config.write_text(source.replace(placeholder, 'gpiochip1/'))
        subprocess.run([sys.executable, str(ROOT / 'scripts/klipper_file.py'), str(timing),
                        str(config), '-i', str(Path(gcode).resolve()),
                        '-o', str(packets), '-d', str(KLIPPER_DICT)], cwd=ROOT, check=True)
        if timing.stat().st_size:
            with timing.open('ab') as output, packets.open('rb') as source:
                shutil.copyfileobj(source, output)
            timing.replace(target)
        else:
            packets.replace(target)


def missing_prerequisite(firmware):
    """Return how to fix a missing build or dependency, or None when everything is in place."""
    if firmware == 'rrf':
        if not (ROOT / 'RRF/ReprapFirmware/src').is_dir():
            return ('ReprapFirmware source is missing. Fetch it with:\n'
                    '  git submodule update --init --depth 1 RRF/ReprapFirmware RRF/RRFLibraries RRF/CANlib')
        if not RRF_SIMULATOR.is_file():
            return ('ReprapFirmware is not built yet. Build it once with:\n'
                    '  cmake -S RRF -B RRF/build\n'
                    '  cmake --build RRF/build --target rrf_simulator -j4')
        return None
    if not KLIPPY.is_file():
        return 'Klipper source is missing. Fetch it with:\n  git submodule update --init --depth 1 klipper'
    if not all(importlib.util.find_spec(name) for name in ('cffi', 'greenlet', 'jinja2', 'msgspec', 'serial')):
        return ("Klipper's Python packages are not installed for this Python. Install them once with:\n"
                '  python3 -m venv .venv\n'
                '  .venv/bin/pip install -r klipper/scripts/klippy-requirements.txt\n'
                'then run this script with .venv/bin/python.')
    return None


def list_machines():
    for entry in machines.CATALOG['machines']:
        print(f"{entry['nicknames'][0]:<45} {entry['name']}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('gcode', nargs='?', type=Path, help='G-code file to compile')
    parser.add_argument('--machine', default=DEFAULT_MACHINE,
                        help=f'machine name or nickname, see --list (default: {DEFAULT_MACHINE}, '
                             "hp-sim-3d's start-up machine)")
    parser.add_argument('--firmware', choices=sorted(SUFFIX), default='rrf', help='firmware to plan with (default: rrf)')
    parser.add_argument('-o', '--output', type=Path, help='output file (default: next to the G-code)')
    parser.add_argument('--list', action='store_true', help='list machine nicknames and exit')
    args = parser.parse_args(argv)
    if args.list:
        list_machines()
        return 0
    if args.gcode is None:
        parser.error('give a G-code file, or --list')
    if not args.gcode.is_file():
        parser.error(f'{args.gcode} is not a file')
    try:
        machine = machines.machine(args.machine)
    except ValueError as error:
        parser.error(f'{error}. Run with --list to see the machines.')
    suffix = SUFFIX[args.firmware]
    target = args.output or args.gcode.with_suffix(suffix)
    if target.suffix.lower() != suffix:
        parser.error(f'{target} must end in {suffix}: hp-sim-3d picks the {args.firmware} player by extension.')
    if target.resolve() == args.gcode.resolve() or (target.exists() and target.samefile(args.gcode)):
        parser.error(f'{target} is the G-code file itself. Give another output path with -o.')
    problem = missing_prerequisite(args.firmware)
    if problem:
        print(problem, file=sys.stderr)
        return 1
    if args.firmware == 'rrf':
        try:
            compile_rrf(args.gcode, machine['rrf_config'], target)
        except (ValueError, OSError) as error:
            print(error, file=sys.stderr)
            return 1
        except subprocess.CalledProcessError as error:
            print(f'RRF compilation failed (exit {error.returncode}). See diagnostics above.', file=sys.stderr)
            return 1
    else:
        try:
            compile_klipper(args.gcode, machine['klipper_config'], target)
        except subprocess.CalledProcessError as error:
            print(f'Klipper compilation failed (exit {error.returncode}). See diagnostics above.', file=sys.stderr)
            return 1
    if target.stat().st_size == 0:
        target.unlink()
        print('The firmware sent no motor commands. Check that the job contains motion.',
              file=sys.stderr)
        return 1
    scene = machines.CATALOG['scenes'].get(machine['scene'], {}).get('name', machine['name'])
    print(f'\nWrote {target}\nIn hp-sim-3d, keep {scene} selected under Machines and Line Layering '
          f'{"on" if machine["line_layering"] else "off"} in Settings, then press Upload File and pick it.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
