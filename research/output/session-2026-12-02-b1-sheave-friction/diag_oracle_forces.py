"""Pose fit (oracle EA, home offsets) with torque-line forces corrected by per-leg offsets fitted at the
true anchors. Bounds what any point-force model (B1 or otherwise) can do for the anchor bias."""
import json, sys, re
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, '.')
import autocal.pose_fit as pf
from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.pose_fit import dataset_line_lengths, consistency_residuals, HOME_OFFSET_PRIOR_SIGMA_MM
from autocal.swivel_pulley import swivel_geometry_from_m669
from autocal.tools.anchor_errors import anchor_errors
from autocal.tools.imperfect_machine import convention_frame

exp = sys.argv[1]
data = json.load(open(f'{exp}/sweeps.json')); truth_doc = json.load(open(f'{exp}/truth.json'))
manifest = json.load(open(f'{exp}/sweeps.headless/manifest.json'))
truth = np.asarray(list(truth_doc['truth_anchors_mm'].values()), float)
seed = np.asarray(anchor_errors(manifest["firmware_initial"]["M669"], manifest["firmware_final"]["M669"])["fitted_mm"], float)
_annotate_dataset_noise_model(data, line_width_mm=0.0, sigma_floor_mm=None, find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False)
k = float(truth_doc['stiffness_scale'])
L = dataset_line_lengths(data)['lengths_mm']
orig = pf.dataset_stretch
st = orig(data, spring_k_multiplier=k)
sw = swivel_geometry_from_m669(data['config'].get('m669'), 5)
legs = [(si, int(p.get('source_sensor_anchor', s['sensor_anchor']))) for si, s in enumerate(data['sweeps']) for p in s['data_points']]
keys = sorted(set(legs), key=legs.index); leg_idx = np.array([keys.index(x) for x in legs]); nl = len(keys)
extra = np.isfinite(st['known'])
def shifted(s, off, mode):
    if mode == 'leg':
        fs, fe = off[leg_idx], off[nl + leg_idx]
    else:
        fs, fe = off[0], off[1]
    return {**s, 'forces': s['forces'] + fs, 'known': np.where(extra, s['known'] + np.reshape(fe, (-1, 1)) if np.ndim(fe) else s['known'] + fe, np.nan)}
def summary(a):
    d = convention_frame(np.asarray(a, float))[0] - convention_frame(truth)[0]
    return f'worst {np.linalg.norm(d, axis=1).max():.3f}  top dz {d[-1, 2]:+.3f}'
for mode, n in (('none', 0), ('shared', 2), ('leg', 2 * nl)):
    def res(x):
        s2 = st if mode == 'none' else shifted(st, x[2:], mode)
        return consistency_residuals(truth, L, np.r_[0, 0, 0, x[:2]], stretch=s2, swivel=sw).ravel()[np.isfinite(L).ravel()]
    r = least_squares(res, np.zeros(2 + n))
    off = r.x[2:]
    pf.dataset_stretch = (lambda d, **kw: orig(d, **kw)) if mode == 'none' else (lambda d, off=off, mode=mode, **kw: shifted(orig(d, **kw), off, mode))
    fit = pf.fit_pose_least_squares(data, seed, fit_home_offsets=True, home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM, use_noise_mean=True, spring_k_multiplier=k)
    print(f'{exp.split("/")[-1]:20s} forces {mode:6s} truth-rms {np.sqrt(np.mean(r.fun**2)):.4f}  fit rms {fit["rms_mm"]:.4f}  {summary(fit["anchors"])}', flush=True)
