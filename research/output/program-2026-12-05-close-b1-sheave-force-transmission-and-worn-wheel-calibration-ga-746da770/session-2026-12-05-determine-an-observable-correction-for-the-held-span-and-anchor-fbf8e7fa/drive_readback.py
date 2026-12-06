"""Score quiet held axes using simulated drive torque as a current-readback proxy."""
from analyze import HERE, config, predict
import gzip
import json
import numpy as np

with gzip.open(HERE / 'evidence/partial.jsonl.gz', 'rt') as stream:
    rows = [json.loads(line) for line in stream]
points = []
for row in rows:
    p = row['point']
    points.append((row['config'], dict(angles=p['raw_angles_deg'], approach=p.get('approach_angles_deg'),
                  session=p['spool_trace_session'], force=p['sensor_force_n'],
                  extras=[(e['anchor'], e['force_n']) for e in p['extra_sensor_ranges']])))
predictions = predict(points, .3)
settings = config['m666_before_data_collection']
print('axis drive source proximal_MAE_N gap_MAE_N')
for axis in [0, 4]:
    u = settings['U'][axis]
    radius_m = settings['R'][axis] / 1000
    for drive in [1, 3]:
        errors = {'equilibrium': [], 'current_proxy': []}
        for row, prediction in zip(rows, predictions):
            if row['config']['driveAnchor'] != drive:
                continue
            assert axis in row['config']['fixedAnchors']
            motor = row['point']['force_observation']['motors'][axis]
            strands = motor['strands']
            observed_prox = u * sum(s['tension_n'] for s in strands if s['proximal'])
            observed_dist = sum(s['tension_n'] for s in strands if s['distal'])
            # Both held axes have zero resolved motion throughout this prefix.
            assert prediction['motion'][0][axis] == 0
            distal = prediction['motion'][1][axis]
            # HP5r is direct drive. Negative shaft torque takes up line.
            current_proxy = -motor['realized_motor_torque_nm'] * u / radius_m
            for source, proximal in [('equilibrium', distal), ('current_proxy', current_proxy)]:
                errors[source].append([abs(proximal - observed_prox),
                                       abs((proximal - distal) - (observed_prox - observed_dist))])
        for source, values in errors.items():
            print('ABCDI'[axis], 'ABCDI'[drive], source, *np.mean(values, axis=0).round(3))
