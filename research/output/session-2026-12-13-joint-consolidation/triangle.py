"""Diagnostic only. Probe whether a shared range intercept fixes planar radius fits."""
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from autocal.observations import load_observations
from autocal.spool_fit import _motor_angles
from autocal.spool_model import payout_mm
from autocal.tools.regress_calibration_logs import DATASETS


def fit(data, buildup):
    theta = np.deg2rad(_motor_angles(data, True))

    def residual(x):
        anchors = np.r_[0, x[:5]].reshape(3, 2)
        radius = x[5]
        home = np.linalg.norm(anchors, axis=1)
        lengths = home + payout_mm(theta * radius, buildup / (4 * radius**2)) + x[6]
        # Eliminate position by differencing squared ranges. Normalize the
        # remaining constraint by its range gradient and the trial radius.
        inverse = np.linalg.inv(2 * (anchors[0] - anchors[1:]))
        rel = lengths**2 - home**2
        position = (rel[:, 1:] - rel[:, :1]) @ inverse.T
        v = position - anchors[0]
        w = 2 * v @ inverse
        grad = np.c_[-1 - w.sum(axis=1), w] * 2 * lengths
        return (np.sum(v*v, axis=1) - lengths[:, 0]**2) / np.linalg.norm(grad, axis=1) * 30 / radius

    x = [-1400., 1200., 700., -1200., 700., 32., 0.]
    for scale in [2., .3, .1]:
        x = least_squares(residual, x, loss="soft_l1", f_scale=scale, x_scale="jac").x
    return np.r_[0, x[:5]].reshape(3, 2), x[5]


if __name__ == "__main__":
    for case in DATASETS[:6]:
        data = load_observations(Path("autocal/data") / f"{case.name}.json")
        anchors, radius = fit(data, float(case.buildup_factor))
        error = np.linalg.norm(anchors - np.array(case.true_anchors)[:, :2], axis=1).sum()
        print(case.name, round(error + 2 * np.pi * np.abs(radius - np.array(case.true_radii)).sum(), 2))
