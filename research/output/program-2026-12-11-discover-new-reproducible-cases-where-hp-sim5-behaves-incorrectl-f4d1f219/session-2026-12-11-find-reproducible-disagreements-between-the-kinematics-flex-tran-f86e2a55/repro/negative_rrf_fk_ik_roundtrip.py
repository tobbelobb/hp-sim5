"""RRF forward(inverse(x)): counts from G1 moves, then a fresh instance replays the counts as raw H2 moves."""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import rrf, klipper_api

config = sys.argv[1]; pre = sys.argv[2].replace('\\n', '\n'); n = int(sys.argv[3]); spmm = np.array(json.loads(sys.argv[4]))
poses = json.loads(sys.argv[5])
letters = 'XYZUVWAB'[:n]
g = pre + '\nG28\nM564 S0\n'
for p in poses:
    g += f'G1 X{p[0]} Y{p[1]} Z{p[2]} F6000\nM400\nM114\n'
out, recs, _ = rrf(g, config)
errs = [l for l in out.splitlines() if 'rror' in l]
g2 = pre + '\nG28\nM564 S0\n'
for _, c in recs:
    g2 += 'G1 H2 ' + ' '.join(f'{a}{v:.6f}' for a, v in zip(letters, c[:n] / spmm)) + ' F6000\nM400\nM114\n'
out2, recs2, _ = rrf(g2, config)
errs2 = [l for l in out2.splitlines() if 'rror' in l]
worst = 0
for p, (_, c), (xyz, c2) in zip(poses, recs, recs2):
    e = np.linalg.norm(xyz - np.array(p))
    worst = max(worst, e)
    flag = 'BAD' if e > 0.05 or not np.array_equal(c[:n], c2[:n]) else ''
    print(p, 'fk', xyz, 'err %.4f' % e, 'counts equal', np.array_equal(c[:n], c2[:n]), flag)
print('errors', errs[:3], errs2[:3])
print('n', len(recs), len(recs2), 'worst', worst)
