import json, sys, copy, itertools, numpy as np
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[3])); sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
from pilot_pairs import summary
from autocal._autocal_common import _annotate_dataset_noise_model
import autocal.pose_fit as pf
ds, tr, subset = sys.argv[1], sys.argv[2], sys.argv[3]
truth = np.asarray(list(json.load(open(tr))["truth_anchors_mm"].values()), float)
d = json.load(open(ds))
_annotate_dataset_noise_model(d, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False)
if subset != 'all':
    for s in d['sweeps']:
        s['data_points'] = [p for p in s['data_points'] if ('approach_angles_deg' in p) == (subset == 'revisit')]
orig = pf.line_motion_directions
base = pf.dataset_stretch(d)
P, N = base['known'].shape
sensor_mask = np.zeros((P, N), bool); sensor_mask[np.arange(P), base['sensors']] = True
extra_mask = np.isfinite(base['known'])
s0 = orig(d)
print('torque-line s: sensor', np.unique(s0[sensor_mask], return_counts=True), 'extra', np.unique(s0[extra_mask], return_counts=True))
opts = dict(fit_home_offsets=True, home_offset_prior_sigma_mm=pf.HOME_OFFSET_PRIOR_SIGMA_MM, spring_k_multiplier=0.9)
for cs, ce in itertools.product((-1, 0, 1, 2), repeat=2):
    s = s0 * np.where(sensor_mask, cs, 1) * np.where(extra_mask, ce, 1)
    pf.line_motion_directions = lambda _d, s=s: s
    f = pf.fit_pose_least_squares(d, truth, sheave_friction_n=0.3077, **opts)
    sm = summary(f['anchors'], truth)
    print(f"sensor x{cs:+d} extra x{ce:+d}: top {sm['top_dz_mm']:+.2f} worst {sm['worst_mm']:.2f} rms {f['rms_mm']:.4f}")
