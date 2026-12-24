"""Where do the logo print's red dots come from?

    analyze.py RUN_DIR [RUN_DIR ...]

RUN_DIR holds steps.f32 (per 2 ms step: effector xyz, servoError x4,
driveTorque x4, commandedAngle x4) and extrusions.f64 (per extrusion event:
step, xyz, contour distance, intended xyz, reference entry index), written by
logo_red_dots.mjs --dump.
"""
import json, sys
import numpy as np

TAU = 2 * np.pi
for d in sys.argv[1:]:
    st = np.fromfile(f'{d}/steps.f32', dtype='<f4').reshape(-1, 15)
    ex = np.fromfile(f'{d}/extrusions.f64', dtype='<f8').reshape(-1, 9)
    step = ex[:, 0].astype(int)
    cd = ex[:, 4] * 1e3  # mm
    ang = st[np.clip(step, 0, len(st) - 1), 11:15].astype(np.float64)
    red = cd > 0.5
    out = {'run': d, 'extrusions': len(ex), 'red_fraction': float(red.mean()),
           'contour_rms_mm': float(np.sqrt(np.mean(cd ** 2))), 'contour_p95_mm': float(np.percentile(cd, 95)),
           'servo_error_max_rad': [float(x) for x in np.abs(st[:, 3:7]).max(0)]}
    # Phase dependence: mean contour distance in 36 bins of each spool's angle mod 2*pi.
    # A once-per-revolution cause shows a large swing between bins; others stay flat.
    phase = {}
    for m in range(4):
        ph = np.mod(ang[:, m], TAU)
        b = np.minimum((ph / TAU * 36).astype(int), 35)
        means = np.array([cd[b == k].mean() if np.any(b == k) else np.nan for k in range(36)])
        redf = np.array([red[b == k].mean() if np.any(b == k) else np.nan for k in range(36)])
        phase['ABCD'[m]] = {'mean_mm_min': float(np.nanmin(means)), 'mean_mm_max': float(np.nanmax(means)),
                            'red_frac_min': float(np.nanmin(redf)), 'red_frac_max': float(np.nanmax(redf)),
                            'red_frac_by_bin': [round(float(x), 3) for x in redf]}
    out['phase'] = phase
    # Same test against a control period that has no physical meaning (spool angle * 1.37).
    ph = np.mod(ang[:, 0] * 1.37, TAU); b = np.minimum((ph / TAU * 36).astype(int), 35)
    redf = np.array([red[b == k].mean() for k in range(36)])
    out['control_red_frac_range'] = [float(redf.min()), float(redf.max())]
    print(json.dumps(out))
