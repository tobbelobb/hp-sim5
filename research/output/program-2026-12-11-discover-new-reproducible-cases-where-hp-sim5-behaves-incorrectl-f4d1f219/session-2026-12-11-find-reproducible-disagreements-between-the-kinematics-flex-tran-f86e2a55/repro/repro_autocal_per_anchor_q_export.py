"""Autocal exports a per-anchor spool buildup as "M666 Q a:b:c:d" (asserted by
autocal/tests/test_filter_pass_spool_fit.py). RRF parses Q as one scalar: it silently applies
`a` to every anchor and reports no error. Autocal's readback check then fails, after the live
firmware has already been changed (no rollback).

Oracle: the parameters Autocal fitted and sends must be the parameters the firmware uses,
or the firmware must reject the command without changing state.
"""
import re
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _common import rrf, REPO
sys.path.insert(0, str(REPO))
import numpy as np
from autocal import _autocal_common as ac

fitted_q = [0.62, 0.65, 0.63, 0.66]
cmd = ac._format_m666_from_length_model({"effective_radii_mm": [46.6045] * 4, "modeled_buildup_factor": fitted_q})
print('Autocal command:', cmd)
pose = 'G1 X300 Y-500 Z200 F3000\nM400\nM114\n'
out, recs, _ = rrf(f'{cmd}\nM666\nG28\n{pose}', 'config_hp4_w_line_layers.g')
reply_err = [l for l in out.splitlines() if 'rror' in l]
readback = out[out.index('M666 A'):]
qline = re.search(r'Q([-\d.]+)', readback).group(1)
print('RRF errors:', reply_err or 'none', '| readback Q =', qline)
try:
    ac._verify_applied_firmware_parameters([cmd], m666_reply=readback)
    verdict = 'accepted'
except RuntimeError as exc:
    verdict = f'RuntimeError: {str(exc)[:80]}...'
print('Autocal verification:', verdict)
# Size of the difference on axis B: firmware applies 0.62, Autocal fitted 0.65
counts = {}
for q in (0.62, 0.65):
    _, r, _ = rrf(f'M666 Q{q} R46.6045:46.6045:46.6045:46.6045\nG28\n{pose}', 'config_hp4_w_line_layers.g')
    counts[q] = r[-1][1][:4]
d = counts[0.65] - counts[0.62]
spmm = 3200 / (2 * np.pi * 46.6045 / np.array([2, 2, 2, 4]))
print(f'Counts at (300,-500,200): Q0.62 {counts[0.62]}, Q0.65 {counts[0.65]} -> a 0.03 Q error moves the lines by '
      f'{d} steps = {np.round(d / spmm, 2)} mm')
# Side effect of the ".4g" radius format in the same command: 46.6045 -> 46.6
_, r1, _ = rrf(f'M666 Q0.62 R46.6045:46.6045:46.6045:46.6045\nG28\n{pose}', 'config_hp4_w_line_layers.g')
_, r2, _ = rrf(f'M666 Q0.62 R46.6:46.6:46.6:46.6\nG28\n{pose}', 'config_hp4_w_line_layers.g')
print(f'Radius rounding 46.6045 -> 46.6 alone changes counts by {r2[-1][1][:4] - r1[-1][1][:4]} steps')
fail = not reply_err and float(qline) == fitted_q[0]
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
