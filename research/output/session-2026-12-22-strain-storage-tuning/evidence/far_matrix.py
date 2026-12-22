"""After G28, does the tuned history compensate better than the S6 prior far from the origin?"""
import json, os, subprocess, sys, itertools
from concurrent.futures import ThreadPoolExecutor
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
TARGETS = {'up': (0, 0, 400), 'side': (-250, 150, 60), 'low': (200, 200, 5)}

def run(machine, mode, prewind, target):
    x, y, z = TARGETS[target]
    opts = {'firmware': 'klipper', 'machine': machine, 'prewindN': prewind, 'config': [],
            'start': {'shiftMm': [150, -100, 0], 'slackMm': [30, 12, 40, 8, 55]},
            'gcode': f'G28\nG1 Z20 F6000\nG1 X{x} Y{y} Z{z} F6000\nG4 P800\n', 'traceEvery': 50}
    env = dict(os.environ)
    if mode == 'off':
        env['HP_TUNING_OFF'] = '1'
    out = subprocess.run(['node', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'trace.mjs'), json.dumps(opts)],
                         cwd=ROOT, capture_output=True, text=True, timeout=900, env=env)
    key = {'machine': machine, 'mode': mode, 'prewind': prewind, 'target': target}
    if out.returncode:
        return {**key, 'error': out.stderr[-500:]}
    tip = json.loads(out.stdout.splitlines()[-1])['end']['tip']
    return {**key, 'err': [round(a - b, 2) for a, b in zip(tip, (x, y, z))]}

if __name__ == '__main__':
    jobs = list(itertools.product(sys.argv[1].split(','), ['off', 'tuned'], [float(p) for p in sys.argv[2].split(',')], sys.argv[3].split(',')))
    with ThreadPoolExecutor(int(os.environ.get('JOBS', 8))) as pool:
        for r in pool.map(lambda j: run(*j), jobs):
            print(json.dumps(r), flush=True)
