"""Test plumbing only: compile G-code with scripts/compile_gcode.py and schedule it with scripts/headless_commands.mjs."""
import json, subprocess, sys, tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(ROOT / 'scripts'))
import compile_gcode  # noqa: E402

DT = 0.002


def schedule(gcode, firmware):
    """Return [(time_s, {axis: angle_rad, 'E': mm})] and the job duration in seconds for the HP4."""
    with tempfile.TemporaryDirectory(prefix='fwhunt-') as tmp:
        job = Path(tmp) / 'job.gcode'
        job.write_text(gcode)
        target = job.with_suffix(compile_gcode.SUFFIX[firmware])
        log = subprocess.run([sys.executable, 'scripts/compile_gcode.py', str(job), '--machine', 'hp4',
                              '--firmware', firmware, '-o', str(target)], cwd=ROOT, capture_output=True, text=True)
        if log.returncode:
            raise RuntimeError(log.stdout[-600:] + log.stderr[-600:])
        config = ['RRF/run/vsd/sys/config_hp4.g'] if firmware == 'rrf' else []
        subprocess.run(['node', 'scripts/headless_commands.mjs', str(target), f'{tmp}/c.json', str(DT), *config],
                       cwd=ROOT, check=True, stdout=subprocess.DEVNULL)
        commands = json.loads(Path(f'{tmp}/c.json').read_text())
    step, moves = 0, []
    for command in commands:
        if command['type'] == 'Idle':
            step += command['steps']
            continue
        moves += [(step * DT, c) for c in command.get('commands', [command]) if c['type'] == 'Move']
        step += 1
    return moves, step * DT


failed = False


def check(name, measured, expected, tolerance, unit):
    global failed
    ok = abs(measured - expected) <= tolerance
    failed |= not ok
    print(f"{'PASS' if ok else 'FAIL'}  {name}: measured {measured:.3f} {unit}, expected {expected:.3f} ± {tolerance} {unit}")
