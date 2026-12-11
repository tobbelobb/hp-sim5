"""Envelope tables for the EX7 report from the position-mode sweep."""
import json, math, sys, collections
sys.path.insert(0, __import__('os').path.dirname(__file__))
from bound import bound, margin, R
CYCLE = 2 * math.pi / 50
rows = [json.loads(l) for l in open(sys.argv[1])]
um = lambda x: x * R * 1e6
for r in rows:
    r['slip'] = abs(r['final_error']) > 0.5 * CYCLE or abs(r['final_error'] - r['base_final_error']) > 0.5 * CYCLE
    r['base_slip'] = abs(r['base_final_error']) > 0.5 * CYCLE
    r['m'] = margin(r); r['b'] = bound(r, True); r['bh'] = bound(r, False)

print('## Inside authority, by loss set and holding torque (all speeds, loads with margin ≥ 0)\n')
print('| Mode | Losses | Holding torque (N·m) | Cases | Slips | Largest held error (µm) | Held bound there (µm) | Largest moving error (µm) | Largest moving error / bound |')
print('|---|---|---:|---:|---:|---:|---:|---:|---:|')
g = collections.defaultdict(list)
for r in rows:
    if r['m'] >= 0:
        g[(r['closed'], ['catalog', 'stress', '10x'].index(r['losses']), r['holding'])].append(r)
for (c, li, h), rs in sorted(g.items()):
    held = max(rs, key=lambda r: r['held'])
    print(f"| {'closed' if c else 'open'} | {['catalog','stress','10x'][li]} | {h} | {len(rs)} | {sum(r['slip'] or r['base_slip'] for r in rs)} | "
          f"{um(held['held']):.1f} | {um(held['bh']):.1f} | {max(um(r['moving']) for r in rs):.1f} | {max(r['moving']/r['b'] for r in rs):.2f} |")

print('\n## Outside authority (margin < 0)\n')
print('| Mode | Cases | Lossless run also ends off target | Losses alone put it off target | Largest final error with losses (mm) |')
print('|---|---:|---:|---:|---:|')
for c in (False, True):
    rs = [r for r in rows if r['closed'] == c and r['m'] < 0]
    print(f"| {'closed' if c else 'open'} | {len(rs)} | {sum(r['base_slip'] for r in rs)} | {sum(r['slip'] and not r['base_slip'] for r in rs)} | {max(abs(um(r['final_error'])) for r in rs)/1e3:.1f} |")
print('\nAll inside-authority cases: %d, slipped: %d' % (sum(r['m'] >= 0 for r in rows), sum((r['slip'] or r['base_slip']) and r['m'] >= 0 for r in rows)))
print('Max held/held-bound open %.2f closed %.2f; max moving/bound %.2f' % (
    max(r['held']/r['bh'] for r in rows if r['m'] >= 0 and not r['closed']),
    max(r['held']/r['bh'] for r in rows if r['m'] >= 0 and r['closed']),
    max(r['moving']/r['b'] for r in rows if r['m'] >= 0)))
