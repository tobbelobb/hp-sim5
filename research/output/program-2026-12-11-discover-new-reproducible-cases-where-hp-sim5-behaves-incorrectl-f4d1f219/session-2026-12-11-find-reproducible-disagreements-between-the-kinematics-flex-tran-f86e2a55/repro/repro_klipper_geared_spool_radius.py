"""Klipper derives the drum radius as rotation_distance*MA/(2*pi). Its config reference defines
rotation_distance per full rotation of the *stepper motor*. On a geared winch (RRF M666 L20 H255,
config_hangprinter.g) a rotation_distance given that way yields the right steps/mm but a radius
12.75x too small, so the buildup (Q) and flattening (K) models diverge from RRF.
With Klipper's separate gear_ratio option the two firmwares agree (control).

Oracle: same machine, same pose -> same motor position in RRF and Klipper (cross-implementation
parity), with the Klipper parameter defined as its own documentation states.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import rrf, klipper_api

ANCH = np.array([[0.0, -1610.98, -131.53], [1314.22, 1268.14, -121.28], [-1415.73, 707.61, -121.82], [0, 0.01, 2299.83]])
R = np.array([75.546, 75.659, 76.128, 75.192]); MA = np.array([2, 2, 2, 4]); GEAR = 255 / 20
poses = [(0, 0, 500), (300, -200, 100), (-400, 300, 800), (100, 600, 1200), (0, 0, -100)]
ffi, lib, d = klipper_api()


def compare(rrf_pre, q, k, v, flex):
    g = rrf_pre + 'G28\nM564 S0\n' + (f'M666 F1\n' if flex else '') + ''.join(
        f'G1 X{p[0]} Y{p[1]} Z{p[2]} F6000\nM400\nM114\n' for p in poses)
    out, recs, _ = rrf(g, 'config_hangprinter.g')
    assert len(recs) == len(poses), out[-1500:]
    res = {}
    for label, rd, spr in [('gear_ratio: 255:20', 2 * np.pi * R / MA, 25 * 16 * GEAR),
                           ('rotation_distance per motor turn', 2 * np.pi * R / (GEAR * MA), 25 * 16.)]:
        wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
        lib.winch_flex_configure(wf, 4, d(ANCH), d(np.zeros((4, 3))), q, 0.006, 20000., d([3] * 4), d([170] * 4),
                                 d([528.3] * 4), 1, 0, 0, ffi.new('int[]', MA.tolist()), ffi.new('int[]', [1] * 4), k, v)
        for i in range(4):
            lib.winch_flex_set_spool_params(wf, i, rd[i], spr)
        lib.winch_flex_set_enabled(wf, int(flex))
        sks = [lib.winch_stepper_alloc(wf, i) for i in range(4)]
        spmm = spr / rd
        worst = 0.
        tq = ffi.gc(lib.trapq_alloc(), lib.trapq_free); t = 1.; prev = [0., 0., 0.]
        for p, (_, c) in zip(poses, recs):
            dx = np.subtract(p, prev); L = float(np.linalg.norm(dx))
            lib.trapq_append(tq, t, 0., L / 100., 0., *prev, *(dx / L), 100., 100., 0.); t += L / 100.
            lib.winch_flex_prepare_flush(wf, tq, t + .01, 0.); t += .02; prev = list(map(float, p))
            km = np.array([lib.itersolve_calc_position_from_coord(sk, *p) for sk in sks]) * spmm
            worst = max(worst, float(np.max(abs(c[:4] - km))))
        res[label] = (spmm.round(3), worst)
    return res

fail = False
for name, pre, q, k, v, flex in [('buildup Q0.08 (config_hangprinter.g)', '', 0.08, 0., 0, False),
                                 ('flattening K0.015 V1, flex on', 'M666 Q0 K0.015 V1\n', 0., 0.015, 1, True)]:
    res = compare(pre, q, k, v, flex)
    print(name)
    for label, (spmm, worst) in res.items():
        print(f'   Klipper {label:34s} steps/mm {spmm}  worst |RRF-Klipper| = {worst:.2f} steps')
    fail |= res['rotation_distance per motor turn'][1] > 1.0
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
