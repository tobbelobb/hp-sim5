import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import rrf, klipper_api

ANCH = np.array([[0, -1900, -280], [1645.44826719, 950, -280], [-1645.44826719, 950, -280], [0, 0, 1900.]])
MA = [2, 2, 2, 4]; LPA = [2, 2, 2, 3]; GUY = [528.3, 528.3, 528.3, 398.9]
EA = 20000.; W = float(sys.argv[4]) if len(sys.argv) > 4 else 0.081
mode = sys.argv[1] if len(sys.argv) > 1 else 'qp'
fmin = float(sys.argv[2]) if len(sys.argv) > 2 else 10.
fmax = float(sys.argv[3]) if len(sys.argv) > 3 else 40.
algo_rrf = {'qp': 1, 'tikhonov': 2}[mode]; algo_k = {'qp': 1, 'tikhonov': 0}[mode]
rng = np.random.default_rng(1)
poses = [tuple(np.round(p, 1)) for p in rng.uniform([-900, -900, -200], [900, 900, 1200], (40, 3))]
ffi, lib, d = klipper_api()
wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
lib.winch_flex_configure(wf, 4, d(ANCH), d(np.zeros((4, 3))), 0., W, EA, d([fmin]*4), d([fmax]*4), d(GUY), algo_k, 0, 0,
                         ffi.new('int[]', MA), ffi.new('int[]', LPA), 0., 0)
lib.winch_flex_set_anchor_mode(wf, 1)
poses = [p for p in poses if lib.winch_flex_is_reachable(wf, *p)]
print('reachable poses', len(poses))
g = f'M666 K0 V0 W{W}\nM666 I{fmin}:{fmin}:{fmin}:{fmin} X{fmax}:{fmax}:{fmax}:{fmax}\nG28\nM666 F{algo_rrf}\nM564 S0\n'
for p in poses:
    g += f'G1 X{p[0]} Y{p[1]} Z{p[2]} F6000\nM400\nM114\n'
out, recs, _ = rrf(g)
assert len(recs) == len(poses), out[-2000:]
rd = [94.247780, 94.247780, 94.247780, 47.123890]
for i in range(4):
    lib.winch_flex_set_spool_params(wf, i, rd[i], 3200)
lib.winch_flex_set_enabled(wf, 1)
sks = [lib.winch_stepper_alloc(wf, i) for i in range(4)]
spmm = 3200 / np.array(rd)
worst = 0
rows = []
for p, (xyz, counts) in zip(poses, recs):
    km = np.array([lib.itersolve_calc_position_from_coord(sk, *p) for sk in sks]) * spmm
    diff = counts - km
    rows.append((p, counts.tolist(), km.round(2).tolist(), diff.round(2).tolist()))
    worst = max(worst, np.max(abs(diff)))
    if np.max(abs(diff)) > 0.6:
        print('MISMATCH', p, counts, km.round(2), diff.round(2), 'xyz', xyz)
print('worst |RRF-Klipper| steps', worst)
