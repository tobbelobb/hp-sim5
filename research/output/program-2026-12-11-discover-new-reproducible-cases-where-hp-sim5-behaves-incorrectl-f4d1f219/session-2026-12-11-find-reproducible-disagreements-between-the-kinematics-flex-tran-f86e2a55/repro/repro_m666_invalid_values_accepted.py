"""RRF M666 accepts physically invalid per-axis values without an error, while it rejects the
same class of value for other letters (Z<0, K<0) and Klipper rejects some of them at config time
(winch_buildup_factor and winch_mover_weight have minval=0).

Oracle: the semantic registry gives each quantity a physical meaning (radius, gear teeth, steps,
mass, tension >= 0). A value outside that domain must be rejected (like M666 Z<0) rather than
silently change or freeze the motor command.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _common import rrf

MOVE = 'G28\nM666 F1\nG1 X100 Y100 Z100 F1200\nM400\nM114\n'
_, base, _ = rrf(MOVE, 'config_hp4.g')
base = base[-1][1][:4]
print('baseline counts at (100,100,100):', base.tolist())
fail = False
for p, meaning in [('R-30:30:30:30', 'negative drum radius'), ('H0:20:20:20', 'zero spool gear teeth'),
                   ('J0:200:200:200', 'zero full steps per rev'), ('L0:20:20:20', 'zero motor gear teeth'),
                   ('U0:2:2:4', 'zero mechanical advantage'), ('W-1', 'negative mover mass'),
                   ('Q-0.1 K0 V0', 'negative buildup (Klipper minval=0)'), ('T-10:0:0:0', 'negative home tension'),
                   ('Z-1:0:0:0', 'negative storage tension (control: rejected)'), ('X-10:-10:-10:-10', 'negative max force')]:
    out, recs, _ = rrf(f'M666 {p}\n{MOVE}', 'config_hp4.g')
    errs = [l.split('Error:')[-1].strip()[:60] for l in out.splitlines() if 'rror' in l]
    rejected = any(('must' in e or 'cannot' in e) for e in errs)
    c = recs[-1][1][:4] if recs else None
    if rejected:
        status = 'rejected'
    elif c is None:
        status = f'accepted, then movement halted: {errs[:1]}'
    else:
        status = f'accepted silently, counts {c.tolist()}'
    silent = not rejected
    print(f'M666 {p:18s} ({meaning}): {status}')
    if silent and 'control' not in meaning:
        fail = True
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
