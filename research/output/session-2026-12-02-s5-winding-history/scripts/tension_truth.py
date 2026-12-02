"""Compare autocal's spool-side tension estimate with the replayed simulator tension.

usage: tension_truth.py dataset.json trace.json replay.jsonl
"""
import json, sys
import numpy as np
from autocal.pose_fit import trace_spool_tensions, _config_anchors
from autocal.swivel_pulley import swivel_geometry_from_m669

dataset, trace, replay = (json.load(open(sys.argv[1])), json.load(open(sys.argv[2])), sys.argv[3])
cfg = dataset['config']; n = int(dataset['num_anchors'])
mmpd = np.asarray(cfg['mm_per_degree'], float)
t = np.array([r[0] for r in trace]); lengths = np.array([r[1] for r in trace], float) * mmpd
forces = np.array([[np.nan if f is None else f for f in (r[2] or [None] * n)] for r in trace], float)
m666 = cfg['m666_before_data_collection']
weight = float(m666.get('W', 0.0)) * 9.81
est = trace_spool_tensions(lengths, forces, _config_anchors(cfg, n), swivel_geometry_from_m669(cfg.get('m669'), n), weight)
un = np.asarray(m666['U'], float)
nn = np.asarray(m666['N'], float)
est_s = est / (un * nn)

steps, snaps = [], []
with open(replay) as f:
    header = json.loads(f.readline())
    groups = [[i for i, p in enumerate(header['paths']) if p[len('CablePath')] == letter] for letter in 'ABCDI']
    for line in f:
        if line.startswith('{"s":') and '"p":' in line:
            r = json.loads(line); steps.append(r['s'])
            snaps.append([np.mean([r['p'][i][1] for i in g]) for g in groups])
steps = np.asarray(steps); snaps = np.asarray(snaps)
idx = np.clip(np.searchsorted(steps * 2.0, t), 0, len(steps) - 1)
true_s = snaps[idx]
position = ~np.isfinite(forces)
for name, mask in (('position-mode', position), ('torque-mode', ~position)):
    for axis in range(n):
        m = mask[:, axis]
        if not m.any():
            continue
        err = est_s[m, axis] - true_s[m, axis]
        print(f'{name:13s} axis {axis}: rows {m.sum():5d} true mean {true_s[m, axis].mean():6.2f} N  '
              f'err mean {err.mean():+6.2f} rms {np.sqrt((err**2).mean()):5.2f} p95|err| {np.percentile(abs(err), 95):5.2f}')
