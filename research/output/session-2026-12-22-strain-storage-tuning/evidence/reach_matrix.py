"""Homing loop size against time, coverage and accuracy. Uses the HPH_REACH_SCALE experiment hook."""
import json, os, subprocess, sys, math, itertools
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
UP = 'G1 Z20 F6000\n'
EDGE = 'G1 X{x} Y{y} Z20 F6000\nG4 P300\n'


def run(machine, scale, prewind, firmware='klipper', shift=(150, -100, 0)):
    opts = {'firmware': firmware, 'machine': machine, 'prewindN': prewind,
            'start': {'shiftMm': list(shift), 'slackMm': [30, 12, 40, 8, 55]}, 'gcode': 'G28\n' + UP, 'traceEvery': 10}
    env = {**os.environ, 'HPH_REACH_SCALE': str(scale)} if ',' not in str(scale) else {**os.environ, 'TWO_PASS': scale}
    out = subprocess.run(['node', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'trace.mjs'), json.dumps(opts)],
                         cwd=ROOT, env=env, capture_output=True, text=True, timeout=600)
    if out.returncode:
        return {'machine': machine, 'scale': scale, 'prewind': prewind, 'error': out.stderr[-500:]}
    r = json.loads(out.stdout.splitlines()[-1])
    tr = r['trace']
    torque = [s['t'] for s in tr if 1 in s['modes']]
    n = len(r['end']['axes'])
    depth = []
    for i in range(n):
        st = [s['axes'][i]['storedMm'] for s in tr]
        depth.append(r['end']['axes'][i]['storedMm'] - min(st))
    import re
    found = re.findall(r'after ([\d.]+) s, to about ([\d.]+) mm', r['output'])
    tip = r['end']['tip']
    return {'machine': machine, 'scale': scale, 'prewind': prewind, 'torqueS': torque[-1] if torque else None,
            'found': found, 'err': [round(tip[0], 2), round(tip[1], 2), round(tip[2] - 20, 2)],
            'highest': round(max(s['tip'][2] for s in tr), 0), 'drumDepthMm': [round(d) for d in depth]}


if __name__ == '__main__':
    machines = sys.argv[1].split(',')
    scales = [s.replace('+', ',') for s in sys.argv[2].split(';')]
    prewinds = [float(p) for p in sys.argv[3].split(',')]
    jobs = list(itertools.product(machines, scales, prewinds))
    with ThreadPoolExecutor(8) as pool:
        for result in pool.map(lambda job: run(*job), jobs):
            print(json.dumps(result), flush=True)
