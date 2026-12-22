"""How far from the origin can the nozzle go after G28 before rope of unknown history pays out?"""
import json, os, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
MACRO = '[gcode_macro FLAG]\ngcode:\n  {action_respond_info("FLAG %s" % printer.toolhead.spool_history.uncertain)}'

def run(firmware, machine, shift, lift, move):
    show = 'M666 A1\nFLAG\n' if firmware == 'klipper' else 'M400\nM409 K"move.kinematics.spoolUncertain"\n'
    config = [f'strain_tuning_height: {lift}', MACRO] if firmware == 'klipper' else [f'M666.2 H{lift}']
    opts = {'firmware': firmware, 'machine': machine, 'prewindN': 20, 'config': config,
            'start': {'shiftMm': shift, 'slackMm': [30, 12, 40, 8, 55]},
            'gcode': f'G28\nG1 Z5 F6000\nG1 {move} F6000\n{show}', 'traceEvery': 100}
    out = subprocess.run(['node', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'trace.mjs'), json.dumps(opts)],
                         cwd=ROOT, capture_output=True, text=True, timeout=900)
    key = {'fw': firmware, 'machine': machine, 'shift': shift, 'lift': lift, 'move': move}
    if out.returncode:
        return {**key, 'error': out.stderr[-400:]}
    o = json.loads(out.stdout.splitlines()[-1])['output']
    return {**key, 'flag': (re.findall(r'FLAG (\w+)', o) or re.findall(r'"result":(true|false)', o) or ['?'])[-1]}

if __name__ == '__main__':
    jobs = [('klipper', 'hp4', [0, 0, 0], 0, f'X{r} Z0.3') for r in (40, 80, 120, 160)]
    jobs += [('klipper', 'hp4', [0, 0, 0], 0, f'Y{r} Z0.3') for r in (-80, -160, 120, 240)]
    jobs += [('klipper', 'hp4', [0, 0, 0], 0, f'Z{z}') for z in (500, 700, 900)]
    jobs += [('klipper', 'hp4', [0, 0, 0], 900, f'Z{z}') for z in (700, 900)]
    jobs += [('rrf', 'hp4', [0, 0, 0], 0, f'X{r} Z0.3') for r in (40, 80, 120)]
    with ThreadPoolExecutor(8) as pool:
        for r in pool.map(lambda j: run(*j), jobs):
            print(json.dumps(r), flush=True)
