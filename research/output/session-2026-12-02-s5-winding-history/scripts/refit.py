"""Offline refit of an archived dataset with and without the collector trace."""
import json, sys
import numpy as np
sys.path.insert(0, __import__('os').path.dirname(__file__))
from with_trace import attach
import autocal.pose_fit as pf
from autocal.tools.imperfect_machine import convention_frame

def refit(data, truth, k, delta):
    a = np.asarray(list(truth['truth_anchors_mm'].values()))
    fit = pf.fit_pose_least_squares(data, a, fit_home_offsets=True, home_offset_prior_sigma_mm=pf.HOME_OFFSET_PRIOR_SIGMA_MM,
                                    spring_k_multiplier=k, sheave_friction_n=delta)
    err = convention_frame(fit['anchors'])[0] - convention_frame(a)[0]
    return err[-1, -1], np.linalg.norm(err, axis=1), fit['rms_mm']

if __name__ == '__main__':
    inputs, trace = sys.argv[1], sys.argv[2]
    truth = json.load(open(f'{inputs}/truth.json'))
    plain = json.load(open(f'{inputs}/sweeps.json'))
    traced = attach(f'{inputs}/sweeps.json', trace)
    for label, k, delta in [('true EA, true Delta', truth['stiffness_scale'], .002/.0065), ('live k, live Delta', float(sys.argv[3]), float(sys.argv[4]))]:
        for name, data in [('points-only', plain), ('trace', traced)]:
            dz, per, rms = refit(data, truth, k, delta)
            print(f'{label:20s} {name:12s} top_z {dz:+.3f} worst {per.max():.3f} per {np.round(per,2)} rms {rms:.4f}', flush=True)
