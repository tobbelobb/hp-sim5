import json, sys, copy, numpy as np
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[3])); sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
from pilot_pairs import summary
from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.pose_fit import HOME_OFFSET_PRIOR_SIGMA_MM, fit_pose_least_squares
ds, tr = sys.argv[1], sys.argv[2]
td = json.load(open(tr)); truth = np.asarray(list(td["truth_anchors_mm"].values()), float)
full = json.load(open(ds))
_annotate_dataset_noise_model(full, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False)
opts = dict(fit_home_offsets=True, home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, spring_k_multiplier=float(sys.argv[3]) if len(sys.argv) > 3 else 0.9)
for name, keep in (('forward', lambda p: 'approach_angles_deg' not in p), ('revisit', lambda p: 'approach_angles_deg' in p)):
    d = copy.deepcopy(full)
    for s in d['sweeps']:
        s['data_points'] = [p for p in s['data_points'] if keep(p)]
    for delta in (0.0, 0.3077, 0.6154):
        f = fit_pose_least_squares(d, truth, sheave_friction_n=delta, **opts)
        sm = summary(f['anchors'], truth)
        print(name, f"D={delta:.2f}: top {sm['top_dz_mm']:+.2f} worst {sm['worst_mm']:.2f} per {sm['per_anchor_mm']} rms {f['rms_mm']:.3f}")
