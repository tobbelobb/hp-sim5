"""True storage correction (material - encoder length) per point from diagnosis captures."""
import gzip, json, sys
import numpy as np
REEL = np.array([0,0,1,1,2,2,3,3,4,4,4,4]); U = np.array([2,2,2,2,4]); N = U.copy(); SCALE = 1000/U/N

def states(path):
    with gzip.open(path, 'rt') as f:
        meta, zero = json.loads(next(f)), json.loads(next(f))
        out = {}
        for line in f:
            if not line.endswith('\n'): continue
            row = json.loads(line)
            for s, i, tag in row.get('labels', []):
                out[s, i, tag] = row
    return zero, out

def material(row):
    return np.bincount(REEL, weights=[c['lengths']['actual'] for c in row['cables']], minlength=5) * SCALE

def true_corrections(dataset, capture, tag='mid'):
    zero, st = states(capture)
    r0 = material(zero)
    mpd = np.array(dataset['config']['mm_per_degree'])
    rows = []
    for si, s in enumerate(dataset['sweeps']):
        for pi, p in enumerate(s['data_points']):
            row = st.get((si, pi, tag))
            if row is None:
                rows.append(np.full(5, np.nan)); continue
            enc = np.degrees([m['encoder'] for m in row['motors']]) * mpd
            rows.append(material(row) - r0 - enc)
    return np.array(rows)
