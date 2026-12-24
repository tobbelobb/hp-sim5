"""F1: scripts/compile_gcode.py (the documented user path) silently drops all extrusion
from G-code that does not heat the tool, including the repository's own example
public/gcode/Hangprinter_logo6.gcode. The catalogue compiler (compile_machine_commands.py)
preheats for the very same file, so the two paths disagree.

Run:  .venv/bin/python <this file>        (from anywhere; ~5 s)
Exit 1 while the defect is present.
"""
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from rrf_capture import ROOT, can_step_totals  # noqa: E402

E_STEPS_PER_MM = 95.922          # M92 E95.922 in RRF/run/vsd/sys/config_hp4.g
HP4_EXTRUDER = (44, 0)           # M584 E44.0 in config_hp4.g


def compile_user_path(gcode_path, out):
    proc = subprocess.run([sys.executable, str(ROOT / 'scripts/compile_gcode.py'), str(gcode_path),
                           '--machine', 'hp4', '-o', str(out)], capture_output=True, text=True)
    return proc


failed = False
with tempfile.TemporaryDirectory() as tmp:
    tmp = Path(tmp)
    # Case A: minimal hand-written job (G28, two extruding moves, 4 mm of filament).
    minimal = tmp / 'minimal.gcode'
    minimal.write_text('G28\nG90\nM83\nG1 X10 Y0 E2 F1200\nG1 X10 Y10 E2\n')
    proc = compile_user_path(minimal, tmp / 'minimal.can')
    warned = 'not driven' in proc.stdout + proc.stderr or 'cold' in (proc.stdout + proc.stderr).lower()
    e_mm = can_step_totals((tmp / 'minimal.can').read_bytes()).get(HP4_EXTRUDER, 0.0) / E_STEPS_PER_MM
    print(f'A minimal job: exit={proc.returncode}, extruded {e_mm:.3f} mm (G-code asks 4.000 mm), '
          f'firmware warning printed: {warned}')
    failed |= proc.returncode == 0 and e_mm < 1.0

    # Same file through the Klipper choice of the same CLI: Klipper's config allows cold
    # extrusion (min_extrude_temp: 0), so the two firmware paths disagree on one input.
    proc_k = subprocess.run([sys.executable, str(ROOT / 'scripts/compile_gcode.py'), str(minimal),
                             '--machine', 'hp4', '--firmware', 'klipper', '-o', str(tmp / 'minimal.serial')],
                            capture_output=True, text=True)
    subprocess.run(['node', str(ROOT / 'scripts/headless_commands.mjs'), str(tmp / 'minimal.serial'),
                    str(tmp / 'k.json'), '0.002'], check=True, capture_output=True)
    import json
    k_e = sum(c.get('E', 0) for c in json.loads((tmp / 'k.json').read_text()) if isinstance(c.get('E'), (int, float)))
    print(f'  same file, --firmware klipper: exit={proc_k.returncode}, extruded {k_e:.3f} mm')

    # Case B: the repository's own example job, compiled exactly as the README shows.
    logo = ROOT / 'public/gcode/Hangprinter_logo6.gcode'
    proc = compile_user_path(logo, tmp / 'logo.can')
    user_e = can_step_totals((tmp / 'logo.can').read_bytes()).get(HP4_EXTRUDER, 0.0) / E_STEPS_PER_MM
    shipped = ROOT / 'public/RRF_CAN_commands/Hangprinter_logo6_hp4_no_buildup.can'
    shipped_e = can_step_totals(shipped.read_bytes()).get(HP4_EXTRUDER, 0.0) / E_STEPS_PER_MM
    print(f'B Hangprinter_logo6.gcode via compile_gcode.py: exit={proc.returncode}, extruded {user_e:.1f} mm; '
          f'catalogue preset (compile_machine_commands.py, preheat=True) extrudes {shipped_e:.1f} mm')
    n_warn = (proc.stdout + proc.stderr).count('was not driven because its heater')
    print(f'  firmware "Tool 0 was not driven ..." warnings buried in the output: {n_warn}; '
          f'last stdout line: {proc.stdout.strip().splitlines()[-1]!r}')
    failed |= proc.returncode == 0 and user_e < 0.01 * shipped_e

print('FAIL: compile_gcode.py reported success but the job carries no extrusion' if failed else 'PASS')
sys.exit(1 if failed else 0)
