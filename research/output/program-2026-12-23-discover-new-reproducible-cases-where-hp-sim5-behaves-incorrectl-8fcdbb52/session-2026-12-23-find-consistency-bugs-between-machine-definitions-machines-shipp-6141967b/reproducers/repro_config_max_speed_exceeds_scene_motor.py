#!/usr/bin/env python3
"""F2: the shipped HP4 / HP5-pulley-reduced firmware configs allow 300 mm/s (RRF `M203 ... Z18000`,
Klipper `max_velocity: 300`), but the shipped scenes' motors on the 4:1 axis (D on HP4, I on HP5r)
cannot turn that fast under load. One vertical move at the configured maximum speed makes the
simulated top motor slip hundreds of steps and the effector drop ~600 mm below the commanded height.

Path (production code, read-only): scripts/compile_gcode.py -> scripts/headless_commands.mjs ->
production headless world (Wasm solver, catalogue scene, catalogue layering state, default stepper model).

Run:  .venv/bin/python reproducers/repro_config_max_speed_exceeds_scene_motor.py [--machine hp4] [--firmware rrf|klipper]
Exit 1 (FAIL) if the move at the config's own speed limit ends >1 mm from the commanded height.
"""
import argparse
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path('/home/torbjorn/repos/hp-sim5')
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(REPO))
import machines  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--machine', default='hp4')
ap.add_argument('--firmware', choices=['rrf', 'klipper'], default='rrf')
ap.add_argument('--height', type=float, default=400.0)
args = ap.parse_args()
m = machines.machine(args.machine)
cfg = (REPO / m['rrf_config']).read_text()
zmax = float(re.search(r'^M203 .*Z(\d+)', cfg, re.M).group(1))  # mm/min
kcfg = (REPO / m['klipper_config']).read_text()
kmax = float(re.search(r'^max_velocity:\s*([\d.]+)', kcfg, re.M).group(1))
print(f'{args.machine}: RRF M203 Z{zmax:g} mm/min ({zmax / 60:g} mm/s), Klipper max_velocity {kmax:g} mm/s; '
      f'scene {m["scene"]}, layering {m["line_layering"]}')


def run(feed):
    with tempfile.TemporaryDirectory(prefix='f2-') as tmp:
        tmp = Path(tmp)
        g = tmp / 'job.gcode'
        g.write_text(f'G28\nG1 X0 Y0 Z{args.height:g} F{feed:g}\nG4 P300\n')
        out = tmp / ('job.can' if args.firmware == 'rrf' else 'job.serial')
        subprocess.run([sys.executable, str(REPO / 'scripts/compile_gcode.py'), str(g), '--machine', args.machine,
                        '--firmware', args.firmware, '-o', str(out)], check=True, capture_output=True, cwd=REPO)
        cmds = tmp / 'cmds.json'
        extra = [str(REPO / m['rrf_config'])] if args.firmware == 'rrf' else []
        subprocess.run(['node', str(REPO / 'scripts/headless_commands.mjs'), str(out), str(cmds), '0.002', *extra],
                       check=True, capture_output=True, cwd=REPO)
        res = subprocess.run(['node', str(HERE / 'play_commands.mjs'), m['scene'], '1' if m['line_layering'] else '0',
                              str(cmds), '1000'], check=True, capture_output=True, text=True, cwd=REPO)
        return json.loads(res.stdout.strip().splitlines()[-1])


fail = False
for feed in (0.9 * zmax, zmax):
    r = run(feed)
    z = r['final_rel_mm'][2]
    err = z - args.height
    print(f'G1 Z{args.height:g} F{feed:g} ({feed / 60:g} mm/s): final Z {z:+.3f} mm (error {err:+.1f} mm); '
          f'missed steps per spool entity {r["missed_steps"]}')
    if feed == zmax and abs(err) > 1.0:
        fail = True
print('FAIL: a move at the firmware config speed limit loses steps in the shipped scene' if fail else 'PASS')
sys.exit(1 if fail else 0)
