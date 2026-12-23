#!/usr/bin/env python3
"""F1: `scripts/compile_gcode.py` defaults to (and its docstring recommends) `--machine hp4`, the
catalogue machine WITHOUT line layering, while hp-sim-3d starts on the HP4 scene WITH Line Layering on.
A print file made with the CLI default and uploaded to the app in its start-up state moves the
simulated machine ~1.5-1.6x too far.

Path exercised (all production code, read-only):
  1. scripts/compile_gcode.py <job.gcode> --firmware rrf|klipper   (no --machine -> default)
  2. scripts/headless_commands.mjs (the browser's firmware players) -> per-2 ms Move commands
  3. production headless world (hp-sim-3d/app/headlessWorld.js, Wasm solver) on the app's default
     scene, with the app's default Line Layering state read from hp-sim-3d/index.html.

Run:  .venv/bin/python reproducers/repro_cli_default_machine_vs_app_layering.py [--firmware klipper]
Exit 1 (FAIL) while a 100 mm X move lands more than 1 mm from 100 mm in the app's default state.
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
ap.add_argument('--firmware', choices=['rrf', 'klipper'], default='rrf')
args = ap.parse_args()

# The CLI's default machine, as argparse declares it.
cli_src = (REPO / 'scripts/compile_gcode.py').read_text()
cli_default = re.search(r"'--machine', default='([^']+)'", cli_src).group(1)
cli_machine = machines.machine(cli_default)
# The app's start-up state: default scene key and the Line Layering checkbox.
boot = (REPO / 'hp-sim-3d/app/appBootstrap.js').read_text()
assert 'defaultSourceKey: HP4_USDA_KEY' in boot, 'default scene changed; re-check'
html = (REPO / 'hp-sim-3d/index.html').read_text()
app_layering = bool(re.search(r'<input id="lineLayeringToggle"[^>]*\bchecked\b', html))
app_scene = 'public/usd_scenes/hp4.usda'
print(f'CLI default --machine {cli_default!r}: line_layering={cli_machine["line_layering"]}, '
      f'rrf_config={cli_machine["rrf_config"]}')
print(f'App start-up: scene {app_scene}, Line Layering checkbox checked={app_layering}')

with tempfile.TemporaryDirectory(prefix='f1-') as tmp:
    tmp = Path(tmp)
    gcode = tmp / 'job.gcode'
    gcode.write_text('G28\nG1 X100 Y0 Z0 F3000\nG4 P300\n')
    out = tmp / ('job.can' if args.firmware == 'rrf' else 'job.serial')
    subprocess.run([sys.executable, str(REPO / 'scripts/compile_gcode.py'), str(gcode), '--firmware', args.firmware,
                    '-o', str(out)], check=True, capture_output=True, text=True, cwd=REPO)
    cmds = tmp / 'cmds.json'
    extra = [str(REPO / cli_machine['rrf_config'])] if args.firmware == 'rrf' else []
    subprocess.run(['node', str(REPO / 'scripts/headless_commands.mjs'), str(out), str(cmds), '0.002', *extra],
                   check=True, capture_output=True, text=True, cwd=REPO)
    results = {}
    for layering in (app_layering, cli_machine['line_layering']):
        res = subprocess.run(['node', str(HERE / 'play_commands.mjs'), app_scene, '1' if layering else '0', str(cmds), '1000'],
                             check=True, capture_output=True, text=True, cwd=REPO)
        results[layering] = json.loads(res.stdout.strip().splitlines()[-1])['final_rel_mm']

expected = [100.0, 0.0, 0.0]
matched = results[cli_machine['line_layering']]
app = results[app_layering]
print(f'Commanded displacement: {expected} mm')
print(f'  played as the CLI machine intends (layering={cli_machine["line_layering"]}): {matched} mm')
print(f'  played in the app start-up state  (layering={app_layering}): {app} mm  '
      f'-> X ratio {app[0] / 100.0:.3f}, error {max(abs(a - e) for a, e in zip(app, expected)):.1f} mm')
bad = max(abs(a - e) for a, e in zip(app, expected)) > 1.0
print('FAIL: CLI default output does not match the app default state' if bad else 'PASS')
sys.exit(1 if bad else 0)
