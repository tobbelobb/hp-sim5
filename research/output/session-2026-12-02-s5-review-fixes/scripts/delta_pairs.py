"""Δ from matched pairs at true anchors for one dataset, under pair criteria variants."""
import json, sys, warnings
import numpy as np
import autocal.pose_fit as pf
warnings.simplefilter('ignore')
data_path, truth_path = sys.argv[1:3]
d = json.load(open(data_path)); truth = json.load(open(truth_path))
a = np.asarray(list(truth['truth_anchors_mm'].values()))
S = float(d['config']['m666_before_data_collection']['S'])
k_true = 18000. / S
strict = pf.matched_pairs
def sensor_only(dataset):
    dirs = pf.line_motion_directions(dataset); out, row = [], 0
    for s in dataset['sweeps']:
        fw = {}
        for i, p in enumerate(s['data_points']):
            sen = int(p.get('source_sensor_anchor', s['sensor_anchor'])); key = (sen, p.get('drive_setpoint_mm'))
            if p.get('approach_angles_deg') is None: fw[key] = row + i
            elif key in fw:
                f = fw.pop(key)
                if dirs[f, sen] * dirs[row + i, sen] < 0: out.append((f, row + i))
        row += len(s['data_points'])
    return np.asarray(out, int).reshape(-1, 2)
for name, fn in (('strict', strict), ('sensor-only', sensor_only)):
    pf.matched_pairs = fn
    for k in (k_true, float(sys.argv[3]) if len(sys.argv) > 3 else k_true):
        r = pf.fit_sheave_friction_from_pairs(d, a, np.zeros(len(a)), spring_k_multiplier=k)
        print(f"{name:12s} k={k:.4f} pairs={r['num_pairs']} delta={r['sheave_friction_n']:.4f} ±{r['std_n']:.4f} dD/dlnEA={r['d_delta_d_log_ea_n']:+.3f} gap_rms={r['gap_rms_mm']:.4f}")
