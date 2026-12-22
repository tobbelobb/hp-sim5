"""Strain storage tuning: homing accuracy and time against lift height, unknown prewind and start offset."""
import json, os, re, subprocess, sys, itertools
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
UP = 'G1 Z20 F6000\n'


def run(machine, lift, prewind, shift, firmware='klipper'):
    config = [] if lift is None else ([f'strain_tuning_height: {lift}'] if firmware == 'klipper' else [f'M666.2 H{lift}'])
    opts = {'firmware': firmware, 'machine': machine, 'prewindN': prewind, 'config': config,
            'start': {'shiftMm': list(shift), 'slackMm': [30, 12, 40, 8, 55]}, 'gcode': 'G28\n' + UP, 'traceEvery': 10}
    env = dict(os.environ)
    if lift == 'off':
        env['HP_TUNING_OFF'] = '1'
        opts['config'] = []
    out = subprocess.run(['node', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'trace.mjs'), json.dumps(opts)],
                         cwd=ROOT, capture_output=True, text=True, timeout=900, env=env)
    key = {'fw': firmware, 'machine': machine, 'lift': lift, 'prewind': prewind, 'shift': shift}
    if out.returncode:
        return {**key, 'error': out.stderr[-800:]}
    r = json.loads(out.stdout.splitlines()[-1])
    tr = r['trace']
    torque = [s['t'] for s in tr if 1 in s['modes']]
    found = re.findall(r'after ([\d.]+) s, to about ([\d.]+) mm', r['output'])
    fails = re.findall(r'(Homing failed[^\n]*)', r['output'])
    tip = r['end']['tip']
    at = re.findall(r'Found the nozzle at X([-\d.]+) Y([-\d.]+) Z([-\d.]+)', r['output'])
    search = None
    if at and torque:
        # Where the nozzle really was when the motors took over in position mode
        truth = next(s['tip'] for s in tr if s['t'] > torque[-1])
        search = [round(float(v) - t, 2) for v, t in zip(at[0], truth)]
    return {**key, 'torqueS': round(torque[-1], 2) if torque else None, 'found': found, 'fail': fails[:1],
            'search': search, 'err': [round(tip[0], 2), round(tip[1], 2), round(tip[2] - 20, 2)],
            'highest': round(max(s['tip'][2] for s in tr), 0)}


if __name__ == '__main__':
    machines = sys.argv[1].split(',')
    lifts = [None if l == 'none' else l for l in sys.argv[2].split(',')]
    prewinds = [float(p) for p in sys.argv[3].split(',')]
    shifts = [tuple(float(v) for v in s.split(':')) for s in sys.argv[4].split(',')]
    firmware = sys.argv[5] if len(sys.argv) > 5 else 'klipper'
    jobs = list(itertools.product(machines, lifts, prewinds, shifts))
    with ThreadPoolExecutor(int(os.environ.get('JOBS', 8))) as pool:
        for result in pool.map(lambda job: run(*job, firmware=firmware), jobs):
            print(json.dumps(result), flush=True)
