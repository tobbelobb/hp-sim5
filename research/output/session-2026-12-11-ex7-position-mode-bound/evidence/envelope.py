"""Envelope tables for the EX7 report from the position-mode sweep (sweep.jsonl).

Each record holds both runs of a case, with and without the losses. Their
`fate` comes from the engine's counters, not from the final angle alone:
open loop from the slip counters (`MISSED_STEPS`, `CURRENT_MISSED_STEPS`), so
a detent skipped and recovered mid-move still counts; closed loop from the
steps spent at the current limit and the error left at the end of the hold.
"""
import collections
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from bound import bound, margin, R  # noqa: E402

CYCLE = 2 * math.pi / 50
NAMES = ['catalog', 'stress', '10x']
rows = [json.loads(line) for line in open(sys.argv[1])]
um = lambda x: x * R * 1e6
for r in rows:
    r['m'] = margin(r)
    r['b'], r['bh'] = bound(r, True), bound(r, False)
    # The Rust bench and its Python mirror must agree on the bound.
    for mine, theirs in ((r['b'], r['bound_moving']), (r['bh'], r['bound_held'])):
        assert (mine is None) == (theirs is None) and (mine is None or math.isclose(mine, theirs, rel_tol=1e-5)), r
inside = [r for r in rows if r['m'] >= 0]
outside = [r for r in rows if r['m'] < 0]

print('## Inside authority, by loss set and holding torque (all speeds, loads with margin ≥ 0)\n')
print('| Mode | Losses | Holding torque (N·m) | Cases | Runs that slipped or saturated | Largest held error (µm) | Held bound there (µm) | Largest moving error (µm) | Largest moving error / bound |')
print('|---|---|---:|---:|---:|---:|---:|---:|---:|')
g = collections.defaultdict(list)
for r in inside:
    g[(r['closed'], NAMES.index(r['losses']), r['holding'])].append(r)
for (c, li, h), rs in sorted(g.items()):
    held = max(rs, key=lambda r: r['held'])
    upset = sum((r['with']['fate'] != 'Held') + (r['without']['fate'] != 'Held') for r in rs)
    print(f"| {'closed' if c else 'open'} | {NAMES[li]} | {h} | {len(rs)} | {upset} | "
          f"{um(held['held']):.1f} | {um(held['bh']):.1f} | {max(um(r['moving']) for r in rs):.1f} | {max(r['moving'] / r['b'] for r in rs):.2f} |")

print('\n## Outside authority (margin < 0): what became of each run\n')
print('| Mode | Without losses | With losses | Cases | Largest lag behind the command (mm) | Largest final error with losses (mm) |')
print('|---|---|---|---:|---:|---:|')
g = collections.defaultdict(list)
for r in outside:
    g[(r['closed'], r['without']['fate'], r['with']['fate'])].append(r)
for (c, a, b), rs in sorted(g.items(), key=lambda kv: (kv[0][0], -len(kv[1]))):
    print(f"| {'closed' if c else 'open'} | {a} | {b} | {len(rs)} | {max(um(r['with']['max_lag']) for r in rs) / 1e3:.2f} | "
          f"{max(abs(um(r['final_error'])) for r in rs) / 1e3:.2f} |")

print('\nInside-authority cases: %d; runs that slipped or saturated: %d' % (
    len(inside), sum((r['with']['fate'] != 'Held') + (r['without']['fate'] != 'Held') for r in inside)))
print('Open-loop runs that skipped a detent and came back (SlippedBack): %d' % sum(
    t['fate'] == 'SlippedBack' for r in rows for t in (r['with'], r['without'])))
print('Max held/held-bound open %.2f closed %.2f; max moving/bound %.2f' % (
    max(r['held'] / r['bh'] for r in inside if not r['closed']),
    max(r['held'] / r['bh'] for r in inside if r['closed']),
    max(r['moving'] / r['b'] for r in inside)))
