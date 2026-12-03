"""Sensitivity of the drum-storage corrections, and of the refit, to wrong configured anchors.

Position-mode tensions in the winding replay come from static equilibrium at the configured
(M669) anchors. Move those anchors by +-5 and +-20 mm, radially and in random directions, and
report the change in the per-point correction and in the refit's top Z and worst anchor error,
both with the moved configuration and with only the winding corrections taken from it.

usage: anchor_sensitivity.py RUN_DIR SPRING_K_MULTIPLIER DELTA_N
"""
import copy
import json
import sys

import numpy as np

import autocal.pose_fit as pf
from autocal.flex import FlexModel
from autocal.tools.imperfect_machine import convention_frame

LETTERS = "ABCDI"


def perturbed(dataset, shift):
    data = copy.deepcopy(dataset)
    m669 = data["config"]["m669"]
    for letter, step in zip(LETTERS, shift):
        m669[letter] = (np.asarray(m669[letter], dtype=float) + step).tolist()
    return data


def refit(data, truth, k, delta):
    fit = pf.fit_pose_least_squares(data, truth, fit_home_offsets=True,
                                    home_offset_prior_sigma_mm=pf.HOME_OFFSET_PRIOR_SIGMA_MM,
                                    spring_k_multiplier=k, sheave_friction_n=delta)
    err = convention_frame(fit["anchors"])[0] - convention_frame(truth)[0]
    return err[-1, -1], np.linalg.norm(err, axis=1).max()


def main(run, k, delta):
    dataset = json.load(open(f"{run}/sweeps.json"))
    truth = np.asarray(list(json.load(open(f"{run}/truth.json"))["truth_anchors_mm"].values()))
    model = FlexModel.from_m666(dataset["config"]["m666_before_data_collection"], num_axes=5, spring_k_multiplier=k)
    configured = np.asarray([dataset["config"]["m669"][letter] for letter in LETTERS], dtype=float)
    base = pf.dataset_spool_corrections(dataset, model)
    z0, worst0 = refit(dataset, truth, k, delta)
    print(f"configured anchors: |correction| max {np.nanmax(np.abs(base)):.3f} mm; refit top Z {z0:+.3f} worst {worst0:.3f}")
    radial = configured / np.linalg.norm(configured, axis=1)[:, None]
    rng = np.random.default_rng(0)
    random = rng.normal(size=configured.shape)
    random /= np.linalg.norm(random, axis=1)[:, None]
    for name, unit in (("radial", radial), ("random", random)):
        for size in (-20.0, -5.0, 5.0, 20.0):
            data = perturbed(dataset, size * unit)
            change = pf.dataset_spool_corrections(data, model) - base
            z, worst = refit(data, truth, k, delta)
            replay = pf.dataset_spool_corrections
            pf.dataset_spool_corrections = lambda *_: base + change
            try:
                z_winding, _ = refit(dataset, truth, k, delta)
            finally:
                pf.dataset_spool_corrections = replay
            print(f"{name:6s} {size:+5.0f} mm: correction change rms {np.sqrt(np.nanmean(change ** 2)):.4f} "
                  f"max {np.nanmax(np.abs(change)):.4f} mm; top Z {z:+.3f} ({z - z0:+.3f}, winding only "
                  f"{z_winding - z0:+.4f}), worst {worst:.3f}")


if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]))
