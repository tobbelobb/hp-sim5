"""Build a collector-style spool trace from an archived headless events.jsonl."""
import json, re, sys
events, out = sys.argv[1], sys.argv[2]
forces = [None] * 5
rows = []
pending = {}
for line in open(events):
    if '"gcode_send"' in line:
        e = json.loads(line); g = e['line']
        if g.startswith('M569.4'):
            m = re.match(r'M569\.4 P([\d.:]+) T([-\d.:e]+)', g)
            ps = [int(float(p)) - 40 for p in m.group(1).split(':')]
            ts = [float(t) for t in m.group(2).split(':')]
            for p, t in zip(ps, ts):
                forces[p] = None if t == 0.0 else t
        elif g.startswith('M569.3') and not g.endswith(' S'):
            pending[e['command_id']] = forces[:]
    elif '"gcode_reply"' in line and 'M569' not in line[:0]:
        e = json.loads(line)
        f = pending.pop(e['command_id'], None)
        if f is None: continue
        reply = e['result']['reply']
        ang = [float(x) for x in re.findall(r'-?\d+\.\d+', reply)]
        if len(ang) != 5: continue
        rows.append([round(e['sim_time_s'] * 1000, 3), ang, f])
json.dump(rows, open(out, 'w'))
print(len(rows))
