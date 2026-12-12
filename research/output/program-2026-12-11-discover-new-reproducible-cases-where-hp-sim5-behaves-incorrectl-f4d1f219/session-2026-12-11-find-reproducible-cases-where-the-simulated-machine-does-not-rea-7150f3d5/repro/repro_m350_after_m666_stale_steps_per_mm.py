"""RRF Hangprinter: M350 issued after the kinematics was configured updates the M92 steps/mm
readback (and the microstepping the remote driver is told to use) but not the steps/mm the
Hangprinter kinematics actually uses to plan motion (its cached stepsPerMmAtOrigin). Only a later
M666 that changes geometry refreshes it.

Oracle: M92 must report the steps/mm used for motion; on hardware the driver turns
2*pi/(200*microsteps) per step, so line motion per mm must not depend on M350 once consistent.
Here, steps for a fixed move stay at the 16x value while M92 reports the 32x value. A real
32-microstep driver would move the line half as far; the simulator (fixed 1/16 step angle) moves
it the full distance, hiding the hardware error.
"""
import re
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _common import rrf

MOVE = 'G28\nG1 X100 Y0 Z0 F1200\nM400\nM114\nM92\nM350\n'
cases = {
    'baseline (16x)': '',
    'M350 X32.. after config': 'M350 X32 Y32 Z32 U32\n',
    'M350 X32.. then M666 R change': 'M350 X32 Y32 Z32 U32\nM666 R30.0001:30:30:30\nM666 R30:30:30:30\n',
}
res = {}
for name, pre in cases.items():
    out, recs, _ = rrf(pre + MOVE, 'config_hp3.g')
    spm = float(re.search(r'Steps/mm: X: ([\d.]+)', out).group(1))
    micro = int(re.search(r'Microstepping - X:(\d+)', out).group(1))
    counts = recs[-1][1]
    res[name] = (spm, micro, counts)
    print(f'{name:32s} M350 X:{micro:<3d} M92 X:{spm:8.3f} steps/mm   counts after G1 X100: {counts.tolist()}')
base = res['baseline (16x)'][2]
spm, micro, counts = res['M350 X32.. after config']
used_ratio = abs(counts[1]) / abs(base[1])
reported_ratio = spm / res['baseline (16x)'][0]
print(f'reported steps/mm ratio {reported_ratio:.4f}, steps actually emitted ratio {used_ratio:.4f}')
fail = abs(used_ratio - reported_ratio) > 0.01
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
