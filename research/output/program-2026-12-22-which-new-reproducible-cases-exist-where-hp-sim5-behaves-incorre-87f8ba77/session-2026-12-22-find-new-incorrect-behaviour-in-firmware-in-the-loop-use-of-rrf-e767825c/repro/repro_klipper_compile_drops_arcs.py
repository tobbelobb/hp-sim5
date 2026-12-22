"""compile_gcode.py --firmware klipper reports success for a job whose G2/G3 arcs were all skipped (path and plastic missing).

Oracle: RS-274 arc geometry (half circle of radius 100 mm at 50 mm/s takes 6.28 s) and the RRF file of the same job.
"""
import math, sys
import _files
from _files import check, schedule

HEAD = 'M109 S200\nM83\nG28\nG1 Z50 F6000\nG1 X100 F3000\n'
ARC = 'G2 X-100 Y0 I-100 J0 E10\n'
LINES = ''.join(f'G1 X{100 * math.cos(a):.4f} Y{-100 * math.sin(a):.4f} E{10 / 180:.6f}\n'
                for a in (math.pi * i / 180 for i in range(1, 181)))
for firmware in ('rrf', 'klipper'):
    base = schedule(HEAD, firmware)[1]
    for name, code in (('control, same half circle as 180 G1 lines', LINES), ('G2 half circle', ARC)):
        moves, duration = schedule(HEAD + code, firmware)
        print(f'{firmware}, {name}: compile_gcode.py exit 0')
        check('  added time', duration - base, 2 * math.pi, 0.5, 's')
        check('  filament', sum(c.get('E', 0) for _, c in moves), 10, 0.1, 'mm')
sys.exit(_files.failed)
