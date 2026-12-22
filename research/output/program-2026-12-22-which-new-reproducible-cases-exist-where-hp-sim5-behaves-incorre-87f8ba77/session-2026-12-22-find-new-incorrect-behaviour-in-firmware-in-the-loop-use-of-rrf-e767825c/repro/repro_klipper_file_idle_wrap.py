"""Klipper print files lose 85.9 s (2^32 ticks at 50 MHz) whenever a stepper idles longer than that.

Oracle: the G-code's own dwell and travel times; RRF's file of the same job; Klipper's MCU adds the
32-bit interval to a wrapping clock (klipper/src/stepper.c stepper_load_next), so real steppers do wait.
"""
import sys
import _files
from _files import check, schedule

WRAP = 2**32 / 50e6
HEAD = 'M109 S200\nM83\nG28\nG1 Z50 F6000\nG1 E1 F600\n'
for seconds in (80, 95, 200):
    # A dwell between two moves: every stepper idles.
    dwell = HEAD + f'G1 X100 F6000\nG4 P{seconds * 1000}\nG1 X0\n'
    # Travel without extrusion, then print 100 mm: only the extruder idles.
    travel = HEAD + f'G1 X200 F{200 / seconds * 60:.4f}\nG1 Y100 F3000 E20\n'
    print(f'\nidle {seconds} s ({seconds / WRAP:.2f} wraps)')
    durations = {}
    for firmware in ('rrf', 'klipper'):
        durations[firmware] = schedule(dwell, firmware)[1]
    check('  dwell job duration, Klipper file against RRF file', durations['klipper'], durations['rrf'], 1, 's')
    for firmware in ('rrf', 'klipper'):
        moves, duration = schedule(travel, firmware)
        first = next(t for t, c in moves if t > 3 and c.get('E', 0) > 0)
        # The printed line is the last 2 s of the job.
        check(f'  travel job, {firmware}: extrusion starts before job end by', duration - first, 2, 0.5, 's')
sys.exit(_files.failed)
