"""RRF HangprinterKinematics: when the forward transform fails, M114 reports raw motor
millimetres as Cartesian X/Y/Z, and the next tiny coordinated move commands a huge motor jump.

Oracle: Kinematics::MotorStepsToCartesian must write Cartesian machine coordinates
(RRF API contract, list 12 in Kinematics_spaces_lists.md). A failed reconstruction must not
silently turn motor-space numbers (list 1/9, mm of line per motor) into XYZ.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import rrf

SPMM = np.array([3200 / (2 * np.pi * 30 / u) for u in (2, 2, 2, 4)])  # config_hp4.g: R30, U2:2:2:4, J200, 1:1, x16
start = 'G28\nM564 S0\nG1 X100 Y100 Z100 F3000\nM400\nM114\n'
fail = False
print('Scan: pay out line A by d mm with a raw motor move (others fixed), then M114')
for d in (1, 5, 8, 8.5, 9, 10, 20):
    out, recs, _ = rrf(start + f'G91\nG1 H2 X{d} F3000\nG90\nM400\nM114\n', 'config_hp4.g')
    (_, c0), (xyz, c1) = recs[:2]
    motor_mm = c1[:3] / SPMM[:3]
    as_motor = np.allclose(xyz, motor_mm, atol=0.05)  # requested (unrounded) motor mm
    print(f'  d={d:5}: reported XYZ={xyz}  motor mm A,B,C={motor_mm.round(3)}  XYZ==motor mm? {as_motor}')
    fail |= as_motor
# Tightening all four lines from home by the same amount (a common pre-homing step)
for d in (2, 5, 10):
    out, recs, _ = rrf(f'G28\nM564 S0\nG91\nG1 H2 X-{d} Y-{d} Z-{d} U-{d} F3000\nG90\nM400\nM114\n', 'config_hp4.g')
    xyz, c = recs[-1]
    print(f'  tighten all lines by {d} mm at home: reported XYZ={xyz}  (motor mm A,B,C = {(c[:3] / SPMM[:3]).round(3)})')
# Consequence: a 0.1 mm coordinated move (relative to the reported position) after the failure.
# Either the firmware refuses it because the position is unknown, or the motors must barely move.
out, recs, _ = rrf(start + 'G91\nG1 H2 X9 F3000\nG90\nM400\nM114\nG91\nG1 Z0.1 F600\nG90\nM400\nM114\n', 'config_hp4.g')
if len(recs) == 2 and 'insufficient axes homed' in out:
    print('After failure: the 0.1 mm Cartesian move was refused (axes no longer homed); no motor moved')
else:
    (_, c0), (xyz1, c1), (xyz2, c2) = recs[:3]
    jump = (c2 - c1)[:4]
    print(f'After failure: commanded Cartesian move {np.linalg.norm(xyz2 - xyz1):.3f} mm -> motor step change {jump} '
          f'= {np.round(jump / SPMM, 1)} mm of line')
    fail |= bool(np.max(abs(jump)) > 100)
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
