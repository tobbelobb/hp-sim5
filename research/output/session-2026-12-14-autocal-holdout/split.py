"""Report signed errors for both halves of the benchmark's alternating-point split."""
import json
from pathlib import Path
import sys

import numpy as np
from autocal.design import fit_joint_model
from autocal.tools.anchor_errors import parse_anchor_coordinates
from autocal.tools.autocal_benchmark import scoring_recording
from autocal.tools.imperfect_machine import convention_frame


def split_errors(path):
    data, options = scoring_recording(path / 'sweeps.json')
    command = json.loads((path / 'sweeps.headless/manifest.json').read_text())['firmware_final']['M669']
    seed = np.array(list(parse_anchor_coordinates(command).values()))
    truth = json.loads((path / 'truth.json').read_text())
    reference = convention_frame(list(truth.values()))[0]
    for parity in (0, 1):
        sweeps = [dict(s, data_points=[p for p in s['data_points'] if p['step_index'] % 2 == parity])
                  for s in data['sweeps']]
        fit, _ = fit_joint_model(dict(data, sweeps=sweeps), seed, **options)
        yield (convention_frame(fit['anchors'])[0] - reference).tolist()


if __name__ == '__main__':
    for folder in sys.argv[1:]:
        print(json.dumps(dict(path=folder, errors_mm=list(split_errors(Path(folder))))), flush=True)
