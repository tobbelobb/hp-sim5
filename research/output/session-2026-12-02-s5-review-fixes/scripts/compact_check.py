"""Replayed storage correction with a compacted trace against the full trace (archived v1 trace)."""
import json, sys
import numpy as np
import autocal.pose_fit as pf
from autocal.flex import FlexModel, spool_trace_corrections
from autocal.swivel_pulley import swivel_geometry_from_m669


def point_times(points):
    """Middle of each point's sample window on the collector clock (v1 traces only)."""
    return np.array([0.5 * (p['noise_clock_start_ms'] + p['noise_clock_end_ms'])
                     if p.get('noise_clock_start_ms') is not None else p['clock_time_ms'] for _, p in points])

d = json.load(open(sys.argv[1])); t = d['spool_trace']; cfg = d['config']; n = 5
times = np.array(t['time_ms'], float); ang = np.array(t['angles_deg'], float)
forces = np.array([[np.nan if f is None else f for f in r] for r in t['forces_n']], float)
mpd = np.array(cfg['mm_per_degree']); model = FlexModel.from_m666(cfg['m666_before_data_collection'], num_axes=n)
pts = [(s, p) for s in d['sweeps'] for p in s['data_points']]
qt = point_times(pts)
def corr(keep):
    L = ang[keep] * mpd; F = forces[keep]
    T = pf.trace_spool_tensions(L, F, pf._config_anchors(cfg, n), swivel_geometry_from_m669(cfg['m669'], n),
                                float(cfg['m666_before_data_collection'].get('W', 0)) * 9.81)
    return spool_trace_corrections(model, L, T, np.searchsorted(times[keep], qt, side='right'))
full = corr(np.ones(len(times), bool))
for tol in [0.02, 0.05, 0.1, 0.2]:
    keep, last = np.zeros(len(times), bool), None
    for i in range(len(times)):
        same_f = last is not None and np.array_equal(forces[i], forces[last], equal_nan=True)
        if last is None or not same_f or np.any(np.abs(ang[i] - ang[last]) > tol + 1e-9):
            keep[i], last = True, i
    print(f'tol {tol} deg: rows {keep.sum()}/{len(keep)}  max |dcorr| {np.abs(corr(keep) - full).max():.4f} mm')
