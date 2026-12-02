import json, sys
def attach(dataset_path, trace_path):
    d = json.load(open(dataset_path)); tr = json.load(open(trace_path))
    d['spool_trace'] = {'time_ms': [r[0] for r in tr], 'angles_deg': [r[1] for r in tr],
                        'forces_n': [r[2] if r[2] is not None else [None]*5 for r in tr]}
    return d
