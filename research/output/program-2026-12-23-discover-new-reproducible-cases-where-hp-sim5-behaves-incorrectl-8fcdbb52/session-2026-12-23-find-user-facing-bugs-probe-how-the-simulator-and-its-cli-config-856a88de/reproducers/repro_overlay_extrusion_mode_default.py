"""F3: for G-code that never says M82/M83, the app's reference path (parseGcodeText) assumes
absolute E, but every shipped RRF config ends with M83 and RRF carries that into the job, so the
compiled print extrudes relatively. Reference and print then disagree on how much filament each
segment gets (and the quality progress cursor runs past 100 %).

Run: .venv/bin/python <this file>   (~2 s). Exit 1 while the defect is present.
"""
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from rrf_capture import ROOT, capture, step_totals  # noqa: E402

E_STEPS_PER_MM = 95.922
# Absolute-E style job (E is a running total) without an M82/M83 line.
moves = '\n'.join(f'G1 X{10 * i} Y0 E{i:.1f}' for i in range(1, 11))
job = 'G28\nG90\nG92 E0\n' + moves.replace('G1 X10 Y0 E1.0', 'G1 X10 Y0 E1.0 F1200', 1) + '\n'

csv, out, rc = capture('M109 S200\n' + job)  # heat so the cold-nozzle issue (F1) is not involved
rrf_e = step_totals(csv).get((44, 0), 0.0) / E_STEPS_PER_MM

overlay = subprocess.run(['node', '--input-type=module', '-e', f'''
import {{ parseGcodeText }} from {json.dumps(str(ROOT / 'hp-sim-3d/app/inspectionToolsController.js'))};
const segs = parseGcodeText({json.dumps(job)}).segments;
console.log(JSON.stringify({{ e: segs.reduce((s, x) => s + x.extrusion, 0), n: segs.length }}));
'''], capture_output=True, text=True, check=True)
ref = json.loads(overlay.stdout)

print('job (no M82/M83):', job.replace('\n', ' | ')[:120], '...')
print(f'RRF (config_hp4.g line 4 sets M83) extrudes {rrf_e:.3f} mm '
      f'(relative reading of E1..E10 = 55 mm; absolute = 10 mm)')
print(f'reference path / quality reference: {ref["n"]} segments carrying {ref["e"]:.3f} mm')
bad = abs(rrf_e - ref['e']) > 0.1
print(f'FAIL: reference and firmware disagree by {rrf_e / ref["e"]:.2f}x' if bad else 'PASS')
sys.exit(1 if bad else 0)
