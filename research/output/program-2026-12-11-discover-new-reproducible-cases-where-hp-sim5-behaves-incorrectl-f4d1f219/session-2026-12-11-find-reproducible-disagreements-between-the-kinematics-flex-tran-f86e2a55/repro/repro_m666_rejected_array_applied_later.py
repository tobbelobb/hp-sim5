"""RRF M666: an array with the wrong number of values is rejected with an error, but the
values already parsed stay in the live kinematics and take effect at the next unrelated M666.

Oracle: a G-code command that reports an error must leave the configuration unchanged
(M669 already behaves this way, tests/python/test_swivel_pulleys.py::
test_rrf_rejected_swivel_geometry_changes_nothing). The M666 code itself validates Q/K/V
"before changing anything".
"""
import re
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import rrf

MOVE = 'G28\nG1 X100 Y100 Z100 F1200\nM400\nM114\n'
fail = False
for bad in ('R50:50', 'U1:1', 'J100:100:100', 'E0:0:10'):
    out_c, rec_c, _ = rrf(f'{MOVE}M666 W0.08\n{MOVE}', 'config_hp4.g')
    out_b, rec_b, _ = rrf(f'M666 {bad}\nM666\n{MOVE}M666 W0.08\n{MOVE}', 'config_hp4.g')
    err = [l.strip() for l in out_b.splitlines() if 'Error' in l]
    letter = bad[0]
    shown = re.search(rf'^{letter}([-\d.:]+)', out_b, re.M)
    shown_c = rrf(f'M666\n', 'config_hp4.g')[0]
    shown_c = re.search(rf'^{letter}([-\d.:]+)', shown_c, re.M)
    before = rec_b[0][1]; after = rec_b[1][1]; control = rec_c[1][1]
    print(f'M666 {bad}: reply={err[:1]}')
    print(f'   M666 readback {letter}: control {shown_c.group(1) if shown_c else None}  after rejected command {shown.group(1) if shown else None}')
    print(f'   counts at (100,100,100) right after: {before}   after later "M666 W0.08": {after}   control: {control}')
    changed = (shown and shown_c and shown.group(1) != shown_c.group(1)) or not np.array_equal(after, control)
    fail |= bool(err) and bool(changed)
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
