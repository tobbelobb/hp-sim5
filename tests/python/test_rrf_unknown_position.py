"""A failed Hangprinter forward transform must never give Cartesian motion a position it trusts.

When the motor positions have no Cartesian solution, the firmware unhomes the axes, so a
Cartesian move is refused until the machine is homed again. M37 simulation follows the same
rule for its own (virtual) homing and leaves the real homed state and position alone.
"""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]

# Homed at a known pose (config_hp4.g).
KNOWN = 'G28\nM564 S0\nG1 X100 Y100 Z100 F3000\nM400\nM114\n'
# Paying out 9 mm of line A alone leaves no Cartesian pose that fits the four motors.
LOSE_POSITION = 'G91\nG1 H2 X9 F3000\nG90\nM400\n'
UNHOMED = 'Motor positions do not correspond to a known position, so the axes are no longer homed'
POSITION = re.compile(r'^X:([-\d.]+) Y:([-\d.]+) Z:([-\d.]+) .* Count ([-\d ]+) Machine', re.M)


@pytest.fixture
def job(tmp_path, firmware_simulator):
    shutil.copytree(ROOT / 'RRF/run/vsd/sys', tmp_path / 'sys')
    (tmp_path / 'gcodes').mkdir()

    def run(code, *, status=0):
        (tmp_path / 'gcodes/job.g').write_text(code)
        result = subprocess.run([
            firmware_simulator, '--vsd', tmp_path, '--config', 'sys/config_hp4.g',
            '--gcode', 'gcodes/job.g', '--can-log', 'job.csv',
        ], text=True, capture_output=True, timeout=60)
        output = result.stdout + result.stderr
        assert result.returncode == status, output
        motion = [row for row in (tmp_path / 'job.csv').read_text().splitlines()[1:] if not row.startswith('D,')]
        positions = [(tuple(map(float, match[:3])), tuple(map(int, match[3].split()))) for match in POSITION.findall(output)]
        return output, motion, positions

    return run


def refused_at(output, line):
    return f'line {line}: G1: insufficient axes homed' in output


def test_failed_transform_unhomes_and_refuses_cartesian_motion(job):
    output, motion, _ = job(KNOWN + LOSE_POSITION + 'G1 X101 F600\n', status=1)
    assert UNHOMED in output
    assert refused_at(output, 10)
    _, reference, _ = job(KNOWN + LOSE_POSITION)
    assert motion == reference, 'the refused move must not send motion'


def test_homing_again_restores_cartesian_motion(job):
    output, _, positions = job(KNOWN + LOSE_POSITION + 'G28\nG1 X5 F3000\nM400\nM114\n')
    assert UNHOMED in output
    assert positions[-1][0] == pytest.approx((5, 0, 0), abs=1e-3)


def test_m666_flex_change_does_not_restore_a_lost_position(job):
    output, _, _ = job(KNOWN + LOSE_POSITION + 'M666 F1\nM400\nG1 X101 F600\n', status=1)
    assert refused_at(output, 12)


def test_simulation_refuses_cartesian_motion_after_a_failed_transform(job):
    output, motion, _ = job(KNOWN + 'M37 S1\n' + LOSE_POSITION + 'G1 X101 F600\n', status=1)
    assert UNHOMED in output
    assert refused_at(output, 11)
    _, reference, _ = job(KNOWN)
    assert motion == reference, 'simulated moves send no motion'


def test_ending_simulation_keeps_the_real_homed_state_and_position(job):
    output, _, positions = job(KNOWN + 'M37 S1\n' + LOSE_POSITION + 'M37 S0\nM114\nG1 X110 F3000\nM400\nM114\n')
    (before, counts_before), (after, counts_after), (moved, _) = positions
    assert counts_after == counts_before, 'simulated moves never reach the motors'
    assert after == pytest.approx(before, abs=0.02)
    assert moved == pytest.approx((110, after[1], after[2]), abs=1e-3)


def test_simulated_g92_does_not_home_the_real_machine(job):
    # Simulation may set a position and move from it, but ending it brings back the real,
    # unknown position, so the next real Cartesian move is refused.
    code = KNOWN + LOSE_POSITION + 'M37 S1\nG92 X0 Y0 Z0\nG1 X10 F3000\nM400\nM37 S0\nG1 X20 F3000\n'
    output, _, _ = job(code, status=1)
    assert refused_at(output, 15)
    assert output.count(UNHOMED) == 2, 'once when the position is lost, once when simulation ends'
