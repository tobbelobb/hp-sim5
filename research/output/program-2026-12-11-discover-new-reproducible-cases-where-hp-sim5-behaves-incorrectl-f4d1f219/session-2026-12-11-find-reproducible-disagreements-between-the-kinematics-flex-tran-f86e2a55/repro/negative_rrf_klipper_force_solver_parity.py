"""RRF M114 counts vs Klipper itersolve motor coordinates for one machine and a random pose set."""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import rrf, klipper_api

MACHINES = {
 'hp5': dict(config='config_hp5.g', anchors=[[0,-1900,-280],[1900,0,-280],[0,1900,-280],[-1900,0,-280],[0,0,1900]],
             ma=[1]*5, lpa=[2,2,2,2,4], guy=[429.1]*4+[352.3], W=0.081, fmin=3, fmax=170, mode=1, att=None, R=30.),
 'hp5r': dict(config='config_hp5_pulley_reduced.g', anchors=[[0,-1900,-280],[1900,0,-280],[0,1900,-280],[-1900,0,-280],[0,0,1900]],
             ma=[2,2,2,2,4], lpa=[2,2,2,2,4], guy=[429.1]*4+[352.3], W=0.081, fmin=10, fmax=40, mode=1, att=None, R=30.),
 'cube': dict(config='config_cubecorners.g', anchors=None, ma=[1]*8, lpa=[1]*8, guy=[117.2]*8, W=0.216, fmin=3, fmax=170, mode=3,
             att=[200.0,-200.0,200.0,200.0,200.0,200.0,-200.0,200.0,200.0,-200.0,-200.0,200.0,200.0,-200.0,-200.0,200.0,200.0,-200.0,-200.0,200.0,-200.0,-200.0,-200.0,-200.0], R=30.),
}
name = sys.argv[1]; algo = sys.argv[2] if len(sys.argv) > 2 else 'qp'
kv = sys.argv[3] if len(sys.argv) > 3 else 'K0 V0'
m = MACHINES[name]
if m['anchors'] is None:
    c = 1284.9
    m['anchors'] = [[c,-c,1900],[c,c,1900],[-c,c,1900],[-c,-c,1900],[c,-c,-280],[c,c,-280],[-c,c,-280],[-c,-c,-280]]
n = len(m['anchors'])
anch = np.array(m['anchors'], float)
att = np.zeros((n, 3)) if m['att'] is None else np.array(m['att'], float).reshape(n, 3)
ffi, lib, d = klipper_api()
wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
K = float(kv.split()[0][1:]); V = int(kv.split()[1][1:])
lib.winch_flex_configure(wf, n, d(anch), d(att), 0., m['W'], 20000., d([m['fmin']]*n), d([m['fmax']]*n), d(m['guy']),
                         {'qp': 1, 'tikhonov': 0}[algo], 0, 0, ffi.new('int[]', m['ma']), ffi.new('int[]', m['lpa']), K, V)
lib.winch_flex_set_anchor_mode(wf, m['mode'])
rd = [2*np.pi*m['R']/u for u in m['ma']]
for i in range(n):
    lib.winch_flex_set_spool_params(wf, i, rd[i], 3200)
lib.winch_flex_set_enabled(wf, 1)
sks = [lib.winch_stepper_alloc(wf, i) for i in range(n)]
spmm = 3200/np.array(rd)
rng = np.random.default_rng(int(sys.argv[4]) if len(sys.argv) > 4 else 2)
cand = [tuple(np.round(p, 1)) for p in rng.uniform([-1000,-1000,-250],[1000,1000,1500],(80,3))]
poses = [p for p in cand if lib.winch_flex_is_reachable(wf, *p)][:25]
g = f'M666 {kv}\nG28\nM666 F{ {"qp":1,"tikhonov":2}[algo] }\nM564 S0\n'
for p in poses:
    g += f'G1 X{p[0]} Y{p[1]} Z{p[2]} F6000\nM400\nM114\n'
out, recs, _ = rrf(g, m['config'])
if 'Error' in out: print([l for l in out.splitlines() if 'Error' in l][:5])
worst = 0; res = []
tq = ffi.gc(lib.trapq_alloc(), lib.trapq_free); t = 1.0; prev = [0.,0.,0.]
for p, (xyz, counts) in zip(poses, recs):
    pre = np.array([lib.itersolve_calc_position_from_coord(sk, *p) for sk in sks]) * spmm
    dx = np.subtract(p, prev); L = float(np.linalg.norm(dx))
    if L > 0:
        lib.trapq_append(tq, t, 0., L/100., 0., *prev, *(dx/L), 100., 100., 0.)
        t += L/100.
    lib.winch_flex_prepare_flush(wf, tq, t + 0.01, 0.)
    t += 0.02
    prev = list(map(float, p))
    km = np.array([lib.itersolve_calc_position_from_coord(sk, *p) for sk in sks]) * spmm
    diff = counts[:n] - km
    res.append(dict(pose=list(map(float, p)), rrf=counts[:n].tolist(), klipper=km.round(3).tolist(), klipper_pre=pre.round(3).tolist()))
    worst = max(worst, float(np.max(abs(diff))))
    if np.max(abs(diff)) > 0.6:
        print('MISMATCH', p, 'diff', diff.round(2), 'pre-commit diff', (counts[:n]-pre).round(2))
print(name, algo, kv, 'poses', len(recs), 'of', len(poses), 'worst |RRF-Klipper| steps', round(worst, 3))
