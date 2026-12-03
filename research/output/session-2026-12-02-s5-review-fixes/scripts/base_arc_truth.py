"""Storage correction error against simulator truth for a finite vs unlimited prewound base."""
import json, sys
import numpy as np
sys.path.insert(0, str(__import__('pathlib').Path(__file__).parents[2] / 'session-2026-12-02-s5-winding-history/scripts'))
from truth_corr import true_corrections
import autocal.pose_fit as pf
from autocal.flex import FlexModel, spool_trace_corrections
from autocal.swivel_pulley import swivel_geometry_from_m669


def point_times(points):
    """Middle of each point's sample window on the collector clock (v1 traces only)."""
    return np.array([0.5 * (p['noise_clock_start_ms'] + p['noise_clock_end_ms'])
                     if p.get('noise_clock_start_ms') is not None else p['clock_time_ms'] for _, p in points])

run, trace_path, capture = sys.argv[1:4]
d = json.load(open(f'{run}/sweeps.json')); rows = json.load(open(trace_path))
cfg = d['config']; n = 5
times = np.array([r[0] for r in rows], float)
lengths = np.array([r[1] for r in rows], float) * np.array(cfg['mm_per_degree'])
forces = np.array([[np.nan if f is None else f for f in (r[2] or [None]*n)] for r in rows], float)
model = FlexModel.from_m666(cfg['m666_before_data_collection'], num_axes=n)
tens = pf.trace_spool_tensions(lengths, forces, pf._config_anchors(cfg, n), swivel_geometry_from_m669(cfg['m669'], n),
                               float(cfg['m666_before_data_collection'].get('W', 0)) * 9.81)
pts = [(s, p) for s in d['sweeps'] for p in s['data_points']]
ends = np.searchsorted(times, point_times(pts), side='right')
truth = true_corrections(d, capture)
for base in [np.inf, 300.0, 100.0, 30.0, 0.0]:
    c = spool_trace_corrections(model, lengths, tens, ends, base)
    meas = np.isfinite(truth)
    e = (c - truth)[meas]
    print(f'base {base:6}: rms {np.sqrt(np.mean(e**2)):.4f} mean {e.mean():+.4f} max {np.abs(e).max():.4f}')
