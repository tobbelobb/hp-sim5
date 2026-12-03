"""At true anchors and true EA: residual rms vs Delta (home offsets fitted)."""
import json, sys
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, '.')
from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.pose_fit import dataset_line_lengths, dataset_stretch, consistency_residuals, with_sheave_friction, line_motion_directions, sheave_loss_counts
from autocal.swivel_pulley import swivel_geometry_from_m669

exp = sys.argv[1]
data = json.load(open(f'{exp}/sweeps.json')); truth_doc = json.load(open(f'{exp}/truth.json'))
truth = np.asarray(list(truth_doc['truth_anchors_mm'].values()), float)
_annotate_dataset_noise_model(data, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False)
L = dataset_line_lengths(data)['lengths_mm']
st = dataset_stretch(data, spring_k_multiplier=float(truth_doc['stiffness_scale']))
sw = swivel_geometry_from_m669(data['config'].get('m669'), 5)
dirs = line_motion_directions(data)
print('counts', sheave_loss_counts(data))
print('dir summary per line (frac +1, -1, 0):', [(np.mean(dirs[:, a] > 0).round(2), np.mean(dirs[:, a] < 0).round(2), np.mean(dirs[:, a] == 0).round(2)) for a in range(5)])
sens = st['sensors']
print('sensor dir:', np.unique(dirs[np.arange(len(sens)), sens], return_counts=True))
def rms_at(delta, anchors=truth):
    s2 = with_sheave_friction(st, delta)
    f = lambda o: consistency_residuals(anchors, L, np.r_[0, 0, 0, o], stretch=s2, swivel=sw).ravel()
    r = least_squares(f, np.zeros(2))
    return float(np.sqrt(np.mean(r.fun[np.isfinite(L).ravel()] ** 2))), r.x
for d in [-0.6, -0.3, -0.15, 0.0, 0.15, 0.3077, 0.6]:
    rms, off = rms_at(d)
    print(f'delta {d:+.3f}  rms {rms:.4f}  offsets {off.round(3)}')
