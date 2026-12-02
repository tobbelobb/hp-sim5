"""Convert an archived run's v1 trace into one collector session.

TRACE is a list of [t, angles, forces] rows, or - for the v1 `spool_trace` dict in sweeps.json.
"""
import json, sys
import numpy as np
run, trace_path, out = sys.argv[1:4]
d = json.load(open(f'{run}/sweeps.json'))
v1 = d.pop('spool_trace', None)
rows = (list(zip(v1['time_ms'], v1['angles_deg'], v1['forces_n'])) if trace_path == '-'
        else json.load(open(trace_path)))
times = np.array([r[0] for r in rows], dtype=float)
order = np.argsort(times, kind='stable')
rows = [rows[i] for i in order]; times = times[order]
n = int(d['num_anchors'])
d['spool_trace'] = [{'session_id': 'v1', 'mm_per_degree': d['config']['mm_per_degree'], 'encoder_rezeroed': False,
                     'read_count': len(rows), 'read': list(range(len(rows))), 'time_ms': times.tolist(),
                     'angles_deg': [[r[1][a] for r in rows] for a in range(n)],
                     'forces_n': [[r[2][a] for r in rows] for a in range(n)]}]
for s in d['sweeps']:
    for k, p in enumerate(s['data_points']):
        a, b = p.get('noise_clock_start_ms'), p.get('noise_clock_end_ms')
        t = 0.5 * (a + b) if a is not None and b is not None else p['clock_time_ms']
        p['spool_trace_session'] = 'v1'
        p['spool_trace_reads'] = int(np.searchsorted(times, t, side='right'))
json.dump(d, open(out, 'w'))
