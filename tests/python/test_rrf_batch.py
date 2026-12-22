"""Black-box batch contract. Exercise storage, macros, planning and capture together."""
import re
import resource
import signal
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def job(tmp_path, firmware_simulator):
    shutil.copytree(ROOT / 'RRF/run/vsd/sys', tmp_path / 'sys')
    (tmp_path / 'gcodes').mkdir()

    def run(code, *, capture=True, status=0):
        (tmp_path / 'gcodes/job.g').write_bytes(code.encode())
        result = subprocess.run([
            firmware_simulator, '--vsd', tmp_path, '--config', 'sys/config_hp4.g',
            '--gcode', 'gcodes/job.g', '--can-log', 'job.csv' if capture else 'disable',
        ], text=True, capture_output=True, timeout=10)
        output = result.stdout + result.stderr
        assert result.returncode == status, output
        rows = (tmp_path / 'job.csv').read_text().splitlines()[1:] if capture else []
        # Motion rows; the direction rows are checked separately
        return output, [row for row in rows if not row.startswith('D,')]

    return run


def final_x(output):
    return float(re.search(r'Final machine position: X=([^ ]+)', output)[1])


@pytest.mark.parametrize('moves', [1, 2, 7, 12, 64])
def test_relative_moves_run_exactly_once_through_eof(job, moves):
    code = 'G28\nG91\n' + '\n'.join(['G1 X5 F1200'] * moves)
    output, rows = job(code)
    assert final_x(output) == pytest.approx(5 * moves, abs=.05)
    assert rows
    # An explicit barrier must yield the same complete CAN trajectory.
    _, drained = job(code + '\nM400\n')
    assert rows == drained


@pytest.mark.parametrize('size', [127, 128, 129, 254, 255, 256, 257, 511, 512, 513])
def test_resume_at_read_boundaries(job, tmp_path, size):
    (tmp_path / 'sys/outer.g').write_text('M98 P"inner.g"\nG1 X3')
    (tmp_path / 'sys/inner.g').write_text('G1 X2')
    code = 'G28\r\nG91\r\nM98 P"outer.g"\r\nG1 X7'
    padding = size - len(code)
    # Pad with complete comment lines before the macro call, keeping line lengths legal.
    code = ';\n' * (padding // 2) + ('\n' if padding % 2 else '') + code
    assert len(code) == size
    output, _ = job(code, capture=False)
    assert final_x(output) == pytest.approx(12, abs=.05)


@pytest.mark.parametrize('code', ['', '; comment only', 'G28\nG1 X0\n', 'G90\nM400'])
def test_success_without_motion(job, code):
    output, rows = job(code)
    assert 'Completed G-code' in output
    assert not rows


def test_rejected_motion_reports_source_error(job):
    output, rows = job('G1 X5 F600', status=1)
    assert 'insufficient axes homed' in output
    assert 'Completed G-code' not in output
    assert not rows


@pytest.mark.skipif(not Path('/dev/full').is_char_device(), reason='requires Linux ENOSPC device')
def test_capture_write_error_fails_job(tmp_path, firmware_simulator):
    (tmp_path / 'job.csv').symlink_to('/dev/full')
    # The simulator must diagnose the sink before starting the job.
    result = subprocess.run([
        firmware_simulator, '--vsd', tmp_path, '--can-log', 'job.csv',
    ], capture_output=True, text=True, timeout=10)
    assert result.returncode == 1
    assert 'CAN log' in result.stderr


def test_capture_flush_error_fails_job(tmp_path, firmware_simulator):
    shutil.copytree(ROOT / 'RRF/run/vsd/sys', tmp_path / 'sys')
    (tmp_path / 'gcodes').mkdir()
    (tmp_path / 'gcodes/job.g').write_text('G28\nG1 X10 F600')

    def limit_file_size():
        # Permit the header, then force a write error when motion rows are flushed.
        signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
        resource.setrlimit(resource.RLIMIT_FSIZE, (128, 128))

    result = subprocess.run([
        firmware_simulator, '--vsd', tmp_path, '--config', 'sys/config_hp4.g',
        '--gcode', 'gcodes/job.g', '--can-log', 'job.csv',
    ], preexec_fn=limit_file_size, text=True, capture_output=True, timeout=10)
    assert result.returncode == 1
    assert 'Failed to write CAN log' in result.stderr
    assert 'Completed G-code' not in result.stdout


@pytest.mark.parametrize('ending', ['', '\nM400'])
def test_deferred_command_error_fails_motion_job(job, ending):
    output, rows = job('G28\nG1 X100 F600\nM280 P999 S90' + ending, status=1)
    assert rows
    assert "M280: parameter 'P' too high" in output
    assert 'Completed G-code' not in output


def test_successful_deferred_command(job):
    output, _ = job('G28\nG1 X100 F600\nM117 ready\nM400')
    assert final_x(output) == pytest.approx(100, abs=.05)


def direction_rows(tmp_path):
    rows = (tmp_path / 'job.csv').read_text().splitlines()[1:]
    return [row.split(',') for row in rows if row.startswith('D,')]


def splits_motion(rows, when):
    """Every segment of driver 43 ends by `when` or starts at or after it, with segments on both sides."""
    segments = [tuple(map(int, row.split(',')[2:6])) for row in rows if row.split(',')[1] == '43']
    before = [start + a + s + d <= when for start, a, s, d in segments]
    after = [start >= when for start, *_ in segments]
    return any(before) and any(after) and all(b or a for b, a in zip(before, after))


def test_capture_states_driver_directions_and_when_they_change(job, tmp_path):
    # The config's M569 S lines give every remote driver's direction before any motion.
    _, rows = job('G28\nG1 X10 F3000\nM400\nM569 P43.0 S0\nG1 X20 F3000\n')
    directions = direction_rows(tmp_path)
    assert [row[1:3] for row in directions[:5]] == [['40.0', '1'], ['41.0', '1'], ['42.0', '1'], ['43.0', '1'], ['44.0', '1']]
    assert all(row[3] == '0' for row in directions[:5])
    # After M400, the change is stamped after the first move ends and before the next starts.
    change = directions[5:]
    assert [row[1:3] for row in change] == [['43.0', '0']]
    assert splits_motion(rows, int(change[0][3]))


def test_direction_change_in_a_macro_is_stamped_in_order(job, tmp_path):
    (tmp_path / 'sys/flip.g').write_text('G1 X10 F3000\nM400\nM569 P43.0 S0\nG1 X20 F3000\n')
    _, rows = job('G28\nM98 P"flip.g"\n')
    (change,) = direction_rows(tmp_path)[5:]
    assert splits_motion(rows, int(change[3]))


def test_meta_gcode_and_message_box(job):
    output, rows = job('G28\nvar x = 1+2\nif true\n  while iterations < 1\n    G1 X{var.x}\n'
                       'echo "finished", var.x\nM291 P"Done" S1\n')
    assert final_x(output) == pytest.approx(3, abs=.05)
    assert rows
    assert 'finished 3' in output
    assert 'M291: - [no title] - Done' in output


def test_bad_expression_reports_line(job):
    output, _ = job('G28\nG1 X{var.missing}\n', status=1)
    assert 'line 2' in output
    assert "unknown variable 'missing'" in output
