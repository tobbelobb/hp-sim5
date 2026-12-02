"""Refit an archived dataset from true anchors with the autocal in sys.path[0]."""
import json, sys
import numpy as np
import autocal.pose_fit as pf
from autocal.tools.imperfect_machine import convention_frame
run, k, delta = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
truth = json.load(open(f'{run}/truth.json'))
data = json.load(open(f'{run}/sweeps.json'))
a = np.asarray(list(truth['truth_anchors_mm'].values()))
fit = pf.fit_pose_least_squares(data, a, fit_home_offsets=True, home_offset_prior_sigma_mm=pf.HOME_OFFSET_PRIOR_SIGMA_MM,
                                spring_k_multiplier=k, sheave_friction_n=delta)
err = convention_frame(fit['anchors'])[0] - convention_frame(a)[0]
print(f"top_z {err[-1,-1]:+.3f} worst {np.linalg.norm(err,axis=1).max():.3f} rms {fit['rms_mm']:.4f}")
