import json, sys, copy, numpy as np
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[3])); sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
from pilot_pairs import summary
from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.pose_fit import HOME_OFFSET_PRIOR_SIGMA_MM, fit_pose_least_squares, line_motion_directions
ds, tr = sys.argv[1], sys.argv[2]
truth = np.asarray(list(json.load(open(tr))["truth_anchors_mm"].values()), float)
full = json.load(open(ds))
_annotate_dataset_noise_model(full, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False)
for i, s in enumerate(full['sweeps']):
    pts = s['data_points']
    print(i, 'fixed', s['fixed_anchors'], 'drive', s['drive_anchor'], 'sensor', s['sensor_anchor'], 'n', len(pts),
          'sensors', sorted({str(p.get('source_sensor_anchor')) for p in pts}), 'meta', {k: v for k, v in (s.get('metadata') or {}).items() if not isinstance(v, (dict, list))})
opts = dict(fit_home_offsets=True, home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, spring_k_multiplier=0.9)
sel = [list(range(n)) for n in range(2, len(full['sweeps']) + 1)] + [[i for i in range(len(full['sweeps'])) if i != j] for j in range(len(full['sweeps']))]
for idx in sel:
    d = copy.deepcopy(full); d['sweeps'] = [full['sweeps'][i] for i in idx]
    out = []
    for delta in (0.0, 0.3077):
        f = fit_pose_least_squares(d, truth, sheave_friction_n=delta, **opts)
        sm = summary(f['anchors'], truth); out.append(f"D={delta:.2f}: top {sm['top_dz_mm']:+.2f} worst {sm['worst_mm']:.2f} rms {f['rms_mm']:.3f}")
    print(idx, ' | '.join(out))
