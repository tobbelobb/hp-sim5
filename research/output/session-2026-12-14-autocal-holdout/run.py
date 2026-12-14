"""Fixed holdout for 3dfd3a86. Only the test harness reads the scene."""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'session-2026-12-12-autocal-design'))
import trial

SEED = 0x3DFD3A86
CASES = {}
for index, machine in enumerate(trial.MACHINES[:4]):
    for stressed in (False, True):
        case = ('stress' if stressed else 'geometry') + str(index)
        seed = SEED + 2 * index + int(stressed)
        scenario = dict(base_machine=machine, seed=seed)
        if stressed:
            scenario.update(friction_scale=2.5, cogging_scale=1.3, stiction_speed=.2,
                            hysteresis_fraction=.22, hysteresis_recovery_s=75.,
                            bearing_friction=.001 if index in (1, 3) else 0.)
        else:
            scenario.update(stiffness_scale=1.)
        CASES[case] = scenario

prepare = trial.prepare_benchmark_scene


def prepare_holdout(case, folder, repo):
    """Also vary the horizontal footprint and upper height independently of firmware."""
    machine, scene, truth = prepare(case, folder, repo)
    rng = np.random.default_rng(CASES[case]['seed'] + 100)
    shifts = {key: [*rng.uniform(-150, 150, 2).tolist(), 0.] for key in list(truth)[:-1]}
    shifts[list(truth)[-1]] = [0., 0., float(rng.uniform(-180, 180))]
    scene.write_text(trial.perturbed_scene(scene.read_text(), shifts, 1.)[0])
    return machine, scene, {k: np.add(v, shifts[k]).tolist() for k, v in truth.items()}


if __name__ == '__main__':
    trial.BENCHMARK_SCENARIOS.update(CASES)
    if sys.argv[2] in CASES:
        trial.prepare_benchmark_scene = prepare_holdout
    trial.trial(*sys.argv[1:])
