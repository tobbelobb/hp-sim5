"""Control for F2: the RRF compile path executes G3 like the equivalent polyline and unlike
the chord, so the arc is real motion in every compiled print.
Run: .venv/bin/python <this file>   (~1 s). Exit 0 when RRF follows the arc (expected)."""
import math
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from rrf_capture import capture  # noqa: E402


def abs_steps(csv_text):
    t = defaultdict(float)
    for line in csv_text.splitlines():
        f = line.split(',')
        if len(f) < 7 or not f[0].isdigit():
            continue
        for value in f[6:max(7, len(f) - 2)]:
            if value.strip():
                t[int(f[1])] += abs(float(value))
    return {k: round(v) for k, v in sorted(t.items())}


base = 'M109 S200\nG28\nG90\nM83\nG1 X0 Y0 F1200\nG1 X10 Y0 E1\n'
poly = ''.join('G1 X%.5f Y%.5f E%.6f\n' % (10 + 10 * math.sin(t / 50 * math.pi / 2),
                                          10 - 10 * math.cos(t / 50 * math.pi / 2), 1 / 50) for t in range(1, 51))
runs = {name: abs_steps(capture(g)[0]) for name, g in
        [('G3 arc', base + 'G3 X20 Y10 I0 J10 E1\n'), ('polyline', base + poly), ('chord', base + 'G1 X20 Y10 E1\n')]}
for name, totals in runs.items():
    print(f'{name:9s} sum |steps| per CAN address: {totals}')
ok = runs['G3 arc'] == runs['polyline'] and runs['G3 arc'] != runs['chord']
print('RRF follows the arc' if ok else 'RRF does not follow the arc')
sys.exit(0 if ok else 1)
