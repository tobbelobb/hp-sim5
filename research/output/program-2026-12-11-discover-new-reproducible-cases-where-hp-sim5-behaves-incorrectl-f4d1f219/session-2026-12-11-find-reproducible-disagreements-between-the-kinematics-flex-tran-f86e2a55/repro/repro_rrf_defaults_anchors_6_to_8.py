"""RRF HangprinterKinematics::Init fills 8-entry per-anchor arrays from 5-entry default tables.

Anchors 6-8 (J, L, O) default to spool radius 0, U0, O0, L0, H0, J0 and max force 0,
while anchors 1-5 get 75 mm, U2/U4, 20:255 gearing, J25 and 70 N. Klipper's defaults are
uniform per anchor (U1, max force 120 N). Oracles: (1) a symmetric machine at a symmetric
pose must get symmetric line commands; (2) default parameters must give finite steps/mm.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import rrf, SYS_DIR

fail = False
# (1) Eight-anchor machine with no M666 at all: movement halts.
cfg = '\n'.join(['G21', 'G90', 'M83', 'M584 X40.0 Y41.0 Z42.0 U43.0 V44.0 W45.0 A46.0 B47.0 E48.0 P8', 'M669 K6', 'M669 N8',
                 'M669 A1284.9:-1284.9:1900.0 B1284.9:1284.9:1900.0 C-1284.9:1284.9:1900.0 D-1284.9:-1284.9:1900.0 '
                 'I1284.9:-1284.9:-280.0 J1284.9:1284.9:-280.0 L-1284.9:1284.9:-280.0 O-1284.9:-1284.9:-280.0',
                 'M564 S0', 'M563 P0 D0', 'G10 P0 S0 R0', 'T0', ''])
out, recs, _ = rrf('M666\nG28\nG1 X100 Y50 Z100 F1200\nM400\nM114\n', 'config_n8.g', extra_files={'sys/config_n8.g': cfg})
lines = [l for l in out.splitlines() if l[:1] in 'RUXJ' and ':' in l or 'rror' in l]
print('8 anchors, default M666:'); [print('   ', l) for l in lines]
fail |= any('microstep position too large' in l for l in lines)
# (2) Stock cube-corner config without its "M666 X" line, 30 N min force, 5 kg mover, flex on.
text = (SYS_DIR / 'config_cubecorners.g').read_text()
nox = '\n'.join(l for l in text.splitlines() if not l.startswith('M666 X')) + '\n'
g = 'M666 I30:30:30:30:30:30:30:30 W5\nG28\nM666 F1\nG1 X0 Y0 Z300 F1200\nG1 X0 Y0 Z0 F1200\nM400\nM114\n'
_, rc, _ = rrf(g, 'config_cubecorners.g')
_, rn, _ = rrf(g, 'config_cube_nox.g', extra_files={'sys/config_cube_nox.g': nox})
c, nx = rc[-1][1][:8], rn[-1][1][:8]
print(f'cube corners at (0,0,0), flex on: with M666 X170 x8: {c}')
print(f'                                  without M666 X : {nx}  (lower anchors I,J,L,O should be equal)')
asym = int(np.ptp(nx[4:])); dev = int(np.max(abs(nx - c)))
print(f'   asymmetry among lower anchors {asym} steps, deviation from configured-limits case {dev} steps '
      f'({dev / (3200 / (2 * np.pi * 30)):.2f} mm of line)')
fail |= asym > 1
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
