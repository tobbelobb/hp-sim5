"""For every unlayered catalogue machine: RRF (its catalogued config) plans G1 to a few large targets,
the step totals drive its catalogued scene, and the settled effector displacement is compared to the
target. Results are appended to ../evidence/large_move_sweep.jsonl (resumable)."""
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'repro'))
from _common import rrf, REPO  # noqa: E402
sys.path.insert(0, str(REPO))
import machines  # noqa: E402

OUT = HERE.parent / 'evidence/large_move_sweep.jsonl'
done = set()
if OUT.exists():
    for line in OUT.read_text().splitlines():
        r = json.loads(line)
        done.add((r['machine'], tuple(r['target'])))
PLANAR = [(300, 0, 0), (0, 300, 0), (-250, -200, 0)]
SPATIAL = [(300, 0, 0), (0, -300, 300), (-200, 200, 600), (0, 0, 0)]
only = set(sys.argv[1:])
for m in machines.CATALOG['machines']:
    if m['line_layering'] or (only and m['nicknames'][0] not in only):
        continue
    cfg = Path(m['rrf_config']).name
    axes = machines.anchor_axes((REPO / m['rrf_config']).read_text())
    targets = PLANAR if 'slideprinter' in m['scene'] else SPATIAL
    for t in targets:
        if (m['nicknames'][0], t) in done:
            continue
        out, recs, _ = rrf(f'G28\nM564 S0\nG1 X{t[0]} Y{t[1]} Z{t[2]} F3000\nM400\nM114\n', cfg)
        if not recs:
            print(m['nicknames'][0], t, 'RRF gave no position', out[-300:]); continue
        steps = recs[-1][1][:len(axes)].tolist()
        res = subprocess.run(['node', str(HERE.parent / 'repro/sim_pose_from_steps.mjs'), m['scene'], '0',
                              json.dumps(dict(zip(axes, steps)))], capture_output=True, text=True, cwd=REPO, timeout=600)
        try:
            sim = json.loads(res.stdout.strip().splitlines()[-1])
        except Exception:
            print(m['nicknames'][0], t, 'sim failed', res.stderr[-500:]); continue
        d = sim['displacement_mm']
        err = [round(d[i] - t[i], 3) for i in range(3)]
        rec = dict(machine=m['nicknames'][0], scene=m['scene'], rrf=cfg, target=list(t),
                   rrf_reported=recs[-1][0].tolist(), steps=steps, displacement_mm=d, error_mm=err,
                   home_mm=sim['home_mm'])
        print(json.dumps(rec), flush=True)
        with OUT.open('a') as f:
            f.write(json.dumps(rec) + '\n')
