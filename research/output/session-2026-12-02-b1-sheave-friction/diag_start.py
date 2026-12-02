"""At true anchors/EA: B1 fit with different leg-start direction rules."""
import json, sys
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, '.')
from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.pose_fit import dataset_line_lengths, dataset_stretch, consistency_residuals, line_motion_directions, with_sheave_friction, sheave_loss_counts
from autocal.swivel_pulley import swivel_geometry_from_m669

exp = sys.argv[1]
data = json.load(open(f'{exp}/sweeps.json')); truth_doc = json.load(open(f'{exp}/truth.json'))
truth = np.asarray(list(truth_doc['truth_anchors_mm'].values()), float)
_annotate_dataset_noise_model(data, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False)
L = dataset_line_lengths(data)['lengths_mm']
st = dataset_stretch(data, spring_k_multiplier=float(truth_doc['stiffness_scale']))
sw = swivel_geometry_from_m669(data['config'].get('m669'), 5)
mpd = np.asarray(data['config']['mm_per_degree'])
raw = np.asarray([p['raw_angles_deg'] for s in data['sweeps'] for p in s['data_points']], float) * mpd
first = []; leg = None
for s in data['sweeps']:
    for p in s['data_points']:
        l = (id(s), p.get('source_sensor_anchor', s['sensor_anchor'])); first.append(l != leg); leg = l
first = np.asarray(first)
dirs = line_motion_directions(data)
counts = sheave_loss_counts(data)
rms = lambda v: float(np.sqrt(np.mean(v ** 2)))
def fit(d, label):
    base = {**st, 'sheave_basis': d * counts[None, :]}
    def res(x):
        return consistency_residuals(truth, L, np.r_[0, 0, 0, x[:2]], stretch=with_sheave_friction(base, x[2]), swivel=sw).ravel()[np.isfinite(L).ravel()]
    r0 = least_squares(lambda x: res(np.r_[x, 0.0]), np.zeros(2))
    r = least_squares(res, np.r_[0, 0, 0.3], bounds=([-np.inf, -np.inf, 0], [np.inf, np.inf, 2]))
    rt = least_squares(lambda x: res(np.r_[x, 0.3077]), np.zeros(2))
    print(f'  {label:42s} rms Δ=0 {rms(r0.fun):.4f}  Δ=0.308 {rms(rt.fun):.4f}  Δfit={r.x[2]:.3f} -> {rms(r.fun):.4f}')
idx = np.flatnonzero(first)
nxt = dirs.copy(); rep = dirs.copy()
for k in idx:
    nxt[k] = dirs[min(k + 1, len(L) - 1)]
    if k > 0:
        step = raw[k] - raw[k - 1]
        rep[k] = np.where(np.abs(step) > 0.5, -np.sign(step), 0.0)
print(exp, 'leg starts:', len(idx))
fit(dirs, 'starts s=0 (current)')
fit(nxt, 'starts take the leg direction (non-causal)')
fit(rep, 'starts take repositioning direction')
