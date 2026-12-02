import json, sys, numpy as np
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[3]))
from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.pose_fit import dataset_line_lengths, dataset_stretch, consistency_residuals, line_motion_directions, matched_pairs
ds, tr, delta = sys.argv[1], sys.argv[2], float(sys.argv[3])
truth = np.asarray(list(json.load(open(tr))["truth_anchors_mm"].values()), float)
d = json.load(open(ds))
_annotate_dataset_noise_model(d, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False)
L = dataset_line_lengths(d)['lengths_mm']
st = dataset_stretch(d, spring_k_multiplier=0.9, sheave_friction_n=delta)
r = consistency_residuals(truth, L, np.zeros(5), stretch=st)
s = line_motion_directions(d)
sw = np.concatenate([[i] * len(x['data_points']) for i, x in enumerate(d['sweeps'])])
rev = np.array([('approach_angles_deg' in p) for x in d['sweeps'] for p in x['data_points']])
np.set_printoptions(precision=3, suppress=True, linewidth=200)
print('residual shape', r.shape)
for i in range(len(d['sweeps'])):
    for name, m in (('fwd', (sw == i) & ~rev), ('rev', (sw == i) & rev)):
        print(i, name, 'mean r', np.nanmean(r[m], axis=0), ' s mean', s[m].mean(axis=0), 'zero-s frac', (s[m] == 0).mean(axis=0))
