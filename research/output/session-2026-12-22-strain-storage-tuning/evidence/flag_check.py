"""Uncertainty flag after G28 with and without the post-search lift, then after moves inside and beyond the lifted floor."""
import json, os, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
STEPS = ['G1 Z250 F6000\nG1 Z20 F6000', 'G1 Z450 F6000\nG1 Z20 F6000']
MACRO = ('[gcode_macro FLAG]\ngcode:\n  {action_respond_info("FLAG %s %s" % (printer.toolhead.spool_history.uncertain, '
         'printer.toolhead.spool_history.axes|map(attribute="coils")|list))}')

def run(firmware, machine, lift):
    if firmware == 'klipper':
        show, config = 'M666 A1\nFLAG\n', [f'strain_tuning_height: {lift}', MACRO]
    else:
        show, config = 'M400\nM409 K"move.kinematics.spoolUncertain"\n', [f'M666.2 H{lift}']
    gcode = 'G28\n' + show + ''.join(f'{s}\n{show}' for s in STEPS)
    opts = {'firmware': firmware, 'machine': machine, 'prewindN': 20, 'config': config,
            'start': {'shiftMm': [150, -100, 0], 'slackMm': [30, 12, 40, 8, 55]}, 'gcode': gcode, 'traceEvery': 50}
    out = subprocess.run(['node', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'trace.mjs'), json.dumps(opts)],
                         cwd=ROOT, capture_output=True, text=True, timeout=900)
    if out.returncode:
        return {'fw': firmware, 'machine': machine, 'lift': lift, 'error': out.stderr[-600:]}
    r = json.loads(out.stdout.splitlines()[-1])
    flags = re.findall(r'FLAG (\w+)', r['output']) or re.findall(r'"result":(true|false)', r['output'])
    return {'fw': firmware, 'machine': machine, 'lift': lift, 'flags': flags,
            'highest': round(max(s['tip'][2] for s in r['trace']), 0), 'tip': [round(v, 2) for v in r['end']['tip']],
            'errors': re.findall(r'(?:Error|error)[^\n]{0,160}', r['output'])[:2]}

if __name__ == '__main__':
    jobs = [(fw, m, lift) for fw in sys.argv[1].split(',') for m in sys.argv[2].split(',') for lift in (0, 300)]
    with ThreadPoolExecutor(8) as pool:
        for r in pool.map(lambda j: run(*j), jobs):
            print(json.dumps(r), flush=True)
