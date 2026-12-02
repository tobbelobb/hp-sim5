"""At true anchors/EA: fit free per-leg additive force offsets on sensor and extra (torque-mode) lines.
Compare with B1 prediction  -s*Delta*count = -1.23 N on lower axes."""
import json, sys
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, '.')
from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.pose_fit import dataset_line_lengths, dataset_stretch, consistency_residuals, line_motion_directions
from autocal.swivel_pulley import swivel_geometry_from_m669

exp = sys.argv[1]
data = json.load(open(f'{exp}/sweeps.json')); truth_doc = json.load(open(f'{exp}/truth.json'))
truth = np.asarray(list(truth_doc['truth_anchors_mm'].values()), float)
_annotate_dataset_noise_model(data, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False)
L = dataset_line_lengths(data)['lengths_mm']
st = dataset_stretch(data, spring_k_multiplier=float(truth_doc['stiffness_scale']))
sw = swivel_geometry_from_m669(data['config'].get('m669'), 5)
legs = []
for si, s in enumerate(data['sweeps']):
    for p in s['data_points']:
        legs.append((si, int(p.get('source_sensor_anchor', s['sensor_anchor']))))
keys = sorted(set(legs), key=legs.index); leg_idx = np.array([keys.index(k) for k in legs]); nl = len(keys)
P = len(L); sens = st['sensors']
extra_mask = np.isfinite(st['known'])
def model(x):
    off = x[2:]
    s2 = dict(st)
    s2['forces'] = st['forces'] + off[leg_idx]
    s2['known'] = np.where(extra_mask, st['known'] + off[nl + leg_idx][:, None], np.nan)
    return s2
def res(x):
    return consistency_residuals(truth, L, np.r_[0, 0, 0, x[:2]], stretch=model(x), swivel=sw).ravel()[np.isfinite(L).ravel()]
r0 = least_squares(lambda o: res(np.r_[o, np.zeros(2 * nl)]), np.zeros(2))
r = least_squares(res, np.zeros(2 + 2 * nl), x_scale=np.r_[0.1, 0.1, np.ones(2 * nl)])
rms = lambda v: float(np.sqrt(np.mean(v ** 2)))
print(f'{exp}: rms truth no-offsets {rms(r0.fun):.4f} -> per-leg force offsets {rms(r.fun):.4f}; home offsets {r.x[:2].round(3)}')
dirs = line_motion_directions(data)
for k, (si, sa) in enumerate(keys):
    rows = leg_idx == k
    ext = sorted(set(np.flatnonzero(extra_mask[rows].any(axis=0))))
    print(f'  sweep {si} sensor {sa} drive {data["sweeps"][si]["drive_anchor"] if sa==data["sweeps"][si]["sensor_anchor"] else data["sweeps"][si]["sensor_anchor"]}: dF_sensor {r.x[2+k]:+.2f} N  dF_extra(line {ext}) {r.x[2+nl+k]:+.2f} N   s_sensor {np.unique(dirs[rows, sa])}  s_extra {[np.unique(dirs[rows, e]).tolist() for e in ext]}')
