"""Count and refit resolved primary loading increments in the Dec 1 HP5r ablations."""
import copy
import hashlib
import json
from pathlib import Path
import numpy as np
from autocal.compliance import estimate_compliance_scale


def estimate(dataset, index):
    subset = copy.deepcopy(dataset)
    count = 0
    for sweep in subset['sweeps']:
        probes = []
        for probe in sweep['metadata'].get('compliance_probes', []):
            steps = np.diff([level['force_n'] for level in probe['levels']])
            if len(steps) <= index or not np.all(steps[:index + 1] > 0.05):
                continue
            probes.append(probe)
            count += probe.get('phase_role') == 'primary'
        sweep['metadata']['compliance_probes'] = probes
    m669 = dataset['config']['m669']
    anchors = np.array([m669[k] for k in 'ABCDI'])
    fit = estimate_compliance_scale(subset, anchors, pairs=[(index, index + 1)], estimator='settled')
    return {'primary_cycles': count, 'ea_n': fit['stiffness_n'] if fit else None}


results = {}
for path in sorted(Path('output/experiments').glob('hp5r-ts-20261201-abl-*/sweeps.json')):
    raw = path.read_bytes()
    dataset = json.loads(raw)
    results[path.parent.name] = {'sweeps_sha256': hashlib.sha256(raw).hexdigest(),
                                 'first': estimate(dataset, 0), 'second': estimate(dataset, 1),
                                 'third': estimate(dataset, 2)}
print(json.dumps(results, indent=2))
