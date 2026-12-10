#!/usr/bin/env python
"""Markdown table of closed-loop autocal results written by compare_autocal_solvers.py.

    .venv/bin/python scripts/summarize_autocal_comparison.py output/experiments/nedo/autocal/run1 [...]

`wall/sim` (wall-clock seconds per simulated second) normalises for runs that stop after a
different amount of simulated time, which happens because different but equally valid numerics
lead autocalibration down different measurement sequences.
"""
import json
import sys
from pathlib import Path

rows = []
for directory in sys.argv[1:]:
    for path in sorted(Path(directory).glob('*/result.json')):
        rows.append(json.loads(path.read_text()))
rows.sort(key=lambda r: (r['machine'], r['repeat'], r['variant']))
print('| machine | variant | status | wall s | sim s | wall/sim | sweeps | points | accuracy mm | precision mm | stop | worst anchor err mm | stiffness err % |')
print('|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|')
for r in rows:
    if r.get('status') != 'ok':
        print(f"| {r['machine']} | {r['variant']} | {r.get('status')} {r.get('reason', '')[:60]} | | | | | | | | | | |")
        continue
    worst = max(abs(x) for v in r['anchor_errors_mm'].values() for x in v)
    stiff = (r.get('line_stiffness') or {}).get('error_pct')
    print(f"| {r['machine']} | {r['variant']} | ok | {r['wall_s']:.0f} | {r['total_sim_s']:.0f} | {r['wall_s'] / r['total_sim_s']:.4f} | "
          f"{r['sweeps']} | {r['measurement_points']} | {r['accuracy_mm']:.2f} | {r['precision_mm'] if r['precision_mm'] is None else round(r['precision_mm'], 2)} | "
          f"{r['stop_reason']} | {worst:.2f} | {'' if stiff is None else stiff} |")
