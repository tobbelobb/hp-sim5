"""What error does paying out older rope leave behind? G28, settle at Z 20, go out to Y 280 (line A lets out older rope),
come back and settle at Z 20 again. The change in the true nozzle position between the two stops is the error the older
rope left. With prewind 0 N the old rope matches the firmware's assumption (M666 Z0), so that row is the control."""
import json, os, subprocess, sys, itertools
from concurrent.futures import ThreadPoolExecutor
TRACE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'trace.mjs')
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
GCODE = 'G28\nG1 Z20 F6000\nG4 P600\nG1 X0 Y280 Z20 F6000\nG1 X0 Y0 Z20\nG4 P600\n'

def run(firmware, machine, prewind):
    opts = {'firmware': firmware, 'machine': machine, 'prewindN': prewind, 'config': [],
            'start': {'shiftMm': [150, -100, 0], 'slackMm': [30, 12, 40, 8, 55]}, 'gcode': GCODE, 'traceEvery': 10}
    out = subprocess.run(['node', TRACE, json.dumps(opts)], cwd=ROOT, capture_output=True, text=True, timeout=900)
    key = {'fw': firmware, 'machine': machine, 'prewind': prewind}
    if out.returncode:
        return {**key, 'error': out.stderr[-400:]}
    tr = json.loads(out.stdout.splitlines()[-1])['trace']
    # First stop: the last sample at Z 20 before the nozzle heads out
    hand = max(i for i, s in enumerate(tr) if 1 in s['modes'])  # the last sample in torque mode
    out_at = next(i for i, s in enumerate(tr) if i > hand and s['tip'][1] > 20)
    before = tr[out_at - 15]['tip']
    after = tr[-1]['tip']
    return {**key, 'before': [round(v, 3) for v in before], 'after': [round(v, 3) for v in after],
            'change': [round(a - b, 3) for a, b in zip(after, before)], 'farthestY': round(max(s['tip'][1] for s in tr), 1)}

if __name__ == '__main__':
    jobs = list(itertools.product(sys.argv[1].split(','), sys.argv[2].split(','), [float(p) for p in sys.argv[3].split(',')]))
    with ThreadPoolExecutor(int(os.environ.get('JOBS', 8))) as pool:
        for r in pool.map(lambda j: run(*j), jobs):
            print(json.dumps(r), flush=True)
