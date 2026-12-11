"""Tabulate HP3/HP4 logo prints across motor-loss settings (logo_accuracy.mjs output)."""
import json, sys
print('| Machine | Mode | Losses | Peak drive / holding (A, B, C, D) | Shape RMS (µm) | Contour max (µm) | Tracking RMS (µm) | Missed steps | Score |')
print('|---|---|---|---|---:|---:|---:|---:|---:|')
for l in open(sys.argv[1]):
    r = json.loads(l)
    if r.get('failed'):
        print(f"| {r['machine']} | {r['mode']} | {r['losses']} | failed | | | | | |"); continue
    m = r['metrics']
    print(f"| {r['machine']} | {'closed' if r['closedLoop'] else 'open'} | {r['losses']} | {', '.join(f'{x:.2f}' for x in r['peakDriveFraction'])} | "
          f"{m['shapeRms']*1e6:.1f} | {m['contourMax']*1e6:.1f} | {m['trackingRms']*1e6:.1f} | {r['motors']['totalMissedSteps']} | {m['score']:.2f} |")
