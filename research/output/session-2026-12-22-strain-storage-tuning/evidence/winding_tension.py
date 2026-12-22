"""EX4 evidence: the pull at which each drum winds rope during G28, commanded (statics) against simulator truth.

Runs one traced Klipper G28 and integrates, over rope that goes onto a drum, the strain-storage deficit
(T / EA per strand) that the firmware records from the commanded force, against the deficit from the true
proximal strand tension. Prints per-axis totals in mm.
"""
import json, math, os, subprocess, sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
MACHINES = {  # rotation_distance (effector mm per motor turn), mechanical advantage, lines per axis, EA
    'hp4': ([94.24778] * 3 + [47.12389], [2, 2, 2, 4], [2, 2, 2, 3], 20000.),
    'hp3': ([94.24778] * 3 + [47.12389], [1, 1, 1, 1], [2, 2, 2, 3], 20000.),
}


def main(machine='hp4', every=1):
    rd, ma, lines, ea = MACHINES[machine]
    opts = {'firmware': 'klipper', 'machine': machine, 'start': {'shiftMm': [150, -100, 0], 'slackMm': [30, 12, 40, 8, 55]},
            'gcode': 'G28\n', 'traceEvery': every}
    out = subprocess.run(['node', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'trace.mjs'), json.dumps(opts)], cwd=ROOT,
                         capture_output=True, text=True, timeout=900)
    r = json.loads(out.stdout.splitlines()[-1])
    tr = [s for s in r['trace'] if 1 in s['modes']]
    n = len(tr[0]['axes'])
    rows = []
    for i in range(n):
        wound = d_static = d_true = d_absdiff = 0.
        ratio = []
        stacks = {'static': [], 'true': []}  # LIFO of [rope mm, deficit mm]; payout pops
        def move(stack, dg, omr):
            if dg > 0:
                stack.append([dg, dg * omr])
                return
            rem = -dg
            while rem > 0 and stack:
                g, d = stack[-1]
                if g > rem:
                    stack[-1] = [g - rem, d * (g - rem) / g]
                    rem = 0
                else:
                    rem -= g
                    stack.pop()
        for a, b in zip(tr, tr[1:]):
            A, B = a['axes'][i], b['axes'][i]
            if A['cmdNm'] is None:
                continue
            f_cmd = abs(A['cmdNm']) * 2 * math.pi / (rd[i] * 1e-3)       # axis force the firmware commands
            t_cmd = f_cmd / (ma[i] * lines[i])                            # strand tension it assumes
            t_true = 0.5 * (A['drumN'] + B['drumN']) / max(1, A['nProx'])  # true proximal strand tension
            if t_cmd > 1:
                ratio.append(t_true / t_cmd)
            dg = B['storedMm'] - A['storedMm']
            move(stacks['static'], dg, t_cmd / ea)
            move(stacks['true'], dg, t_true / ea)
            if dg > 0:  # rope goes onto the drum
                wound += dg
                d_static += dg * t_cmd / ea
                d_true += dg * t_true / ea
                d_absdiff += dg * abs(t_true - t_cmd) / ea
        ratio.sort()
        rows.append({'axis': 'ABCDI'[i], 'woundMm': round(wound, 1), 'deficitStaticMm': round(d_static, 4),
                     'deficitTrueMm': round(d_true, 4), 'netErrMm': round(d_static - d_true, 4),
                     'absErrMm': round(d_absdiff, 4),
                     'finalStackMm': round(sum(g for g, d in stacks['true']), 1),
                     'finalDeficitTrueMm': round(sum(d for g, d in stacks['true']), 4),
                     'finalDeficitErrMm': round(sum(d for g, d in stacks['static']) - sum(d for g, d in stacks['true']), 4),
                     'medianTrueOverCmd': round(ratio[len(ratio) // 2], 3) if ratio else None})
    print(json.dumps({'machine': machine, 'steps': len(tr), 'axes': rows}, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:2])
