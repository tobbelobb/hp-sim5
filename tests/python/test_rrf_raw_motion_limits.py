"""Measure the raw, unhomed moves used by Autocal at the CAN output of RRF."""
import csv
import json
from pathlib import Path
import shutil
import subprocess

import pytest


@pytest.mark.parametrize('config,upper', [('hp3', 'U'), ('hp4', 'U'), ('hp5', 'V'), ('hp5_pulley_reduced', 'V')])
def test_unhomed_single_and_coordinated_moves_respect_drive_limits(tmp_path, firmware_simulator, config, upper):
    shutil.copytree(Path(__file__).resolve().parents[2] / 'RRF/run/vsd/sys', tmp_path / 'sys')
    (tmp_path / 'gcodes').mkdir()
    # The second F is scaled as in returnMotorsToOriginAllAtOnce. The shorter
    # axis has the stricter projected speed AND acceleration on this move.
    (tmp_path / 'gcodes/job.g').write_text(f'''M409 K"move.axes"
G91
M203 X1800 {upper}600
M201 X200 {upper}40
G1 H2 X120 F6000
M400
G1 H2 X120 {upper}-60 F6708.204
M400
''')
    run = subprocess.run([firmware_simulator, '--vsd', tmp_path, '--config', f'sys/config_{config}.g',
                          '--gcode', 'gcodes/job.g', '--can-log', 'moves.csv'],
                         text=True, capture_output=True, timeout=30)
    assert run.returncode == 0 and 'Error:' not in run.stdout, run.stdout + run.stderr
    axes = next(json.loads(line)['result'] for line in run.stdout.splitlines() if line.startswith('{"key":"move.axes"'))
    assert all(not a['homed'] for a in axes)
    by_address = {a['drivers'][0].split('.')[0]: a for a in axes}
    with (tmp_path / 'moves.csv').open() as stream:
        next(stream)  # capture metadata
        moves = [row for row in csv.reader(stream) if row[0] != 'D']
    assert len(moves) == 3
    assert moves[1][2:6] == moves[2][2:6]  # same start, ramp, cruise and brake times

    def profile(row):
        axis = by_address[row[1]]
        ramp, cruise, brake = (int(t) / 750_000 for t in row[3:6])
        # Each isolated trapezoid starts and ends at rest. Recover its peak
        # from the integral, allowing for whole steps and rounded steps/mm.
        distance = int(row[6]) / axis['stepsPerMm']
        peak = distance / (cruise + (ramp + brake) / 2)
        return axis['letter'], (peak, peak / ramp, peak / brake)

    assert profile(moves[0]) == ('X', pytest.approx((30, 200, 200), rel=.002))
    together = dict(map(profile, moves[1:]))
    assert together['X'] == pytest.approx((20, 80, 80), rel=.002)
    assert together[upper] == pytest.approx((-10, -40, -40), rel=.002)
