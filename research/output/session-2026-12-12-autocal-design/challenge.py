"""Independent static equilibrium truth, including errors the estimator cannot identify.

This tests the solver and acceptance checks on fixed paths. The headless trials
exercise the real acquisition loop and the winding model separately.
"""
from pathlib import Path
import json
import sys
import time

import numpy as np

from autocal.active_learning import SweepConfig
from autocal.design import joint_fit
from autocal.pose_planning import predict_sweep_positions
from autocal.rough_bootstrap import assess_rough_geometry


def taut_arc(anchors, fixed, targets, mass, drive, sensor):
    """Fixture construction only. Choose six physically taut positions per arc.

    Some machines cannot traverse the unmodified schedule. Vary only the
    prescribed fixed lengths to make a static fixture. Never use fitted error
    or solver acceptance when selecting fixture poses.
    """
    for radial, height in ((1., 1.), (1.3, .8), (.8, .8), (1.15, .55), (.65, .5), (.7, .2)):
        requested = targets * [radial, height]
        cfg = SweepConfig((fixed, 3), tuple(requested), drive, sensor)
        poses = predict_sweep_positions(anchors, cfg, 18, .22)
        if not len(poses):
            continue
        lines = anchors - poses[:, None]
        direction = lines / np.linalg.norm(lines, axis=2, keepdims=True)
        keep = np.ones(len(poses), bool)
        for sense in (drive, sensor):
            held = [i for i in range(4) if i != sense]
            rhs = np.array([0., 0., 9.81 * mass]) - direction[:, sense]
            balanced = np.linalg.solve(direction[:, held].transpose(0, 2, 1), rhs[:, :, None])
            keep &= np.min(balanced[:, :, 0], axis=1) > .05
        if keep.sum() >= 6:
            return requested, poses[keep][np.rint(np.linspace(0, keep.sum() - 1, 6)).astype(int)]
    raise ValueError("unreachable")


def generate(seed, fault, adapted):
    rng = np.random.default_rng(seed)
    size = rng.uniform(1450, 2650)
    angle = np.deg2rad([-90., 30. + rng.uniform(-12, 12), 150. + rng.uniform(-12, 12)])
    xy = np.column_stack((np.cos(angle), np.sin(angle))) * rng.uniform(.86, 1.14, size=(3, 1))
    anchors = size * np.vstack((np.column_stack((xy, rng.uniform(-.24, -.09, 3))),
                                [0., 0., rng.uniform(.87, 1.2)]))
    mass = rng.uniform(.06, .16)
    ea = 20_000 * rng.uniform(.76, 1.24)
    gain = rng.uniform(.93, 1.07, 4)
    advantage = np.full(4, 1 + seed % 2)
    strands = np.array([2, 2, 2, 3])
    guy = rng.uniform(260, 730, 4)
    radius = rng.uniform(19, 34)
    enc = np.pi * radius / 180 / advantage
    scale = 1.01 if fault == "scale" else 1.
    sweeps = []
    levels = [(0, .23, 0), (1, .23, 0), (2, .23, 0), (0, .25, -.24), (1, .25, -.24),
              (2, .3, -.36), (1, .34, -.12), (0, .3, -.33), (2, .27, -.07)]
    for index, (fixed, radial, upper) in enumerate(levels):
        drive, sensor = [i for i in range(3) if i != fixed]
        targets = np.array([radial, upper]) * size
        if adapted:
            targets, poses = taut_arc(anchors, fixed, targets, mass, drive, sensor)
        else:
            cfg = SweepConfig((fixed, 3), tuple(targets), drive, sensor)
            poses = predict_sweep_positions(anchors, cfg, 6, .22)
        if len(poses) != 6:
            raise ValueError("unreachable")
        points = []
        for j, pose in enumerate(poses):
            sense = sensor if j < 3 else drive
            delta = anchors - pose
            distance = np.linalg.norm(delta, axis=1)
            direction = delta / distance[:, None]
            command = 2.4 if index < 5 else 1.5 + .55 * (j % 3)
            actual = command * gain[sense] + rng.normal(0, .08)
            held = [i for i in range(4) if i != sense]
            tension = np.zeros(4)
            tension[sense] = actual
            rhs = np.array([0., 0., 9.81 * mass]) - actual * direction[sense]
            tension[held] = np.linalg.solve(direction[held].T, rhs)
            if np.min(tension) < 0:
                raise ValueError("slack")
            stretch = tension * (distance * advantage + guy) / (ea * advantage**2 * strands)
            line = distance - np.linalg.norm(anchors, axis=1) - stretch + rng.normal(0, .01, 4)
            if (fault == "early+" and index >= 5) or (fault == "late+" and index >= 7):
                line[sense] += .5
            if (fault == "early-" and index >= 5) or (fault == "late-" and index >= 7):
                line[sense] -= .5
            if fault == "glitch" and (index, j) == (7, 2):
                line[sense] += 3.
            line *= scale
            error = line / (enc * scale)
            error[[fixed, 3]] -= targets / enc[[fixed, 3]]
            points.append(dict(l_drive=line[drive], l_sensor=line[sensor], sensor_force_n=command,
                               source_sensor_anchor=sense, source_drive_anchor=drive if sense == sensor else sensor,
                               raw_angles_deg=(line / (enc * scale)).tolist(), fixed_error_angles_deg=error.tolist()))
        sweeps.append(dict(fixed_anchors=[fixed, 3], drive_anchor=drive, sensor_anchor=sensor,
                           fixed_lengths=(targets * scale).tolist(), data_points=points,
                           metadata=dict(sensor_force_profile=index >= 5)))
    configured = dict(W=mass, S=20_000, U=advantage.tolist(), N=strands.tolist(), Y=guy.tolist(),
                      R=[radius * scale] * 4)
    config = dict(mm_per_degree=(enc * scale).tolist(), m666_before_data_collection=configured,
                  force_tuning=dict(force_low_n=.01, force_mid_n=.4, force_max_n=8.))
    common = dict(machine_type='hangprinter_3', num_anchors=4, dimensions=3, config=config)
    return dict(common, sweeps=sweeps[:5]), dict(common, sweeps=sweeps[5:]), anchors


def run(seed, fault, adapted):
    result = dict(seed=seed, fault=fault, accepted=False)
    try:
        rough, profiles, truth = generate(seed, fault, adapted)
        start = time.process_time()
        fit, report = assess_rough_geometry(rough, joint=True)
        if not report["ready"]:
            return dict(result, failure="rough")
        plan, checks = joint_fit(rough, profiles, fit["anchors"], use_noise_mean=True, precision_mm=1.,
                                 log=lambda _: None, dataset_path="static")
        elapsed = time.process_time() - start
        return dict(result, accepted=checks["accepted"], max_mm=float(np.max(np.abs(plan["anchors"] - truth))),
                    cpu_s=elapsed, path_mm=checks["max_path_error_mm"], shift_mm=checks["max_shift_mm"])
    except (ValueError, np.linalg.LinAlgError) as error:
        return dict(result, failure=str(error))


if __name__ == "__main__":
    with Path(sys.argv[1]).open('w') as stream:
        adapted = "--taut" in sys.argv
        for i in (range(12000, 12032) if adapted else range(9600, 9632)):
            for fault in ("none", "glitch", "early+", "early-", "late+", "late-", "scale"):
                print(json.dumps(run(i, fault, adapted)), file=stream, flush=True)
