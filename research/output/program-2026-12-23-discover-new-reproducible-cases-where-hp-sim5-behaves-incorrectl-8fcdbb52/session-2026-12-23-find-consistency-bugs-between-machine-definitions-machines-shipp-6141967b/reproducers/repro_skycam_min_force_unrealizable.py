#!/usr/bin/env python3
"""F3: Four High Anchors (skycam) has every anchor above the mover, so its only line tension is the
mover's weight (M666 W0.108 -> 1.06 N over 4 axes). Its RRF config (and Klipper winch_min_force) still
asks for >= 3 N per axis (M666 I3.0). With flex compensation on (the shipped M666 F1), the firmware
reels in stretch for tensions the plant cannot hold, and the simulated mover ends ~0.35 mm above
every commanded position. Flex off, or a realizable minimum force (I0.3), lands within 0.04 mm.

Path: host RRF (RRF/build/rrf_simulator) plans G28 + one G1; the final step totals drive the catalogue
scene in the production headless world (Wasm solver, motors pinned to the command: KINEMATIC=1).
Run:  .venv/bin/python reproducers/repro_skycam_min_force_unrealizable.py      Exit 1 = FAIL.
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from _common import REPO, rrf, sim  # noqa: E402

SCENE = 'public/usd_scenes/four_high_anchors.usda'
base = (REPO / 'RRF/run/vsd/sys/config_skycam.g').read_text()
assert 'M666 I3.0:3.0:3.0:3.0' in base and 'M666 V1 F1' in base
variants = {
    'shipped (I3, flex on)': base,
    'flex off (M666 F0 in job)': None,
    'realizable min force (I0.3)': base.replace('M666 I3.0:3.0:3.0:3.0', 'M666 I0.3:0.3:0.3:0.3'),
}
worst = {}
for name, text in variants.items():
    worst[name] = 0.0
    for t in [(300, 0, 0), (0, -300, 300), (0, 0, 600)]:
        pre = 'M666 F0\n' if text is None else ''
        out, recs = rrf(f'G28\n{pre}M564 S0\nG1 X{t[0]} Y{t[1]} Z{t[2]} F3000\nM400\nM114\n', 'config_skycam.g',
                        config_text=text if text is not None else base)
        steps = dict(zip('ABCD', recs[-1][1][:4].tolist()))
        d = sim(SCENE, False, steps, {'KINEMATIC': '1'})['displacement_mm']
        err = [round(d[i] - t[i], 3) for i in range(3)]
        worst[name] = max(worst[name], max(abs(e) for e in err))
        print(f'{name:30s} target {t}: steps {steps} -> error {err} mm', flush=True)
print({k: round(v, 3) for k, v in worst.items()})
bad = worst['shipped (I3, flex on)'] > 0.1
print('FAIL: shipped skycam flex compensation misplaces the mover' if bad else 'PASS')
sys.exit(1 if bad else 0)
