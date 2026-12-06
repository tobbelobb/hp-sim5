"""Exercise the fixed-state C++ API on the configured Linux RRF host."""
import os
import shlex
import signal
import shutil
import subprocess
import tempfile
from pathlib import Path

import pytest

from scripts.build_test_artifacts import local_rrf_build
from .kinematics_reference import FIXTURES


def _run_probe_tool(command, *, cwd=None, timeout=60):
    # Compiler drivers spawn their own tools. Stop the group before unlocking.
    with subprocess.Popen(command, cwd=cwd, start_new_session=True) as process:
        try:
            status = process.wait(timeout=timeout)
        except BaseException:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
            raise
        if status:
            raise subprocess.CalledProcessError(status, command)


@pytest.mark.slow
@pytest.mark.skipif(bool(os.environ.get('HP_SIM5_RRF_BINARY')),
                    reason='Relinking requires objects from the local RRF test build')
def test_rrf_rejects_nonfinite_sheave_evaluations(tmp_path):
    exe = tmp_path / 'probe'
    with local_rrf_build() as build:
        target = build / 'CMakeFiles/rrf_simulator.dir'
        if not (target / 'flags.make').is_file():
            pytest.skip('Host API probe requires local RRF objects built with GNU Makefiles')
        flags = (target / 'flags.make').read_text().splitlines()
        args = [arg for line in flags if line.startswith(('CXX_DEFINES =', 'CXX_INCLUDES ='))
                for arg in shlex.split(line.split('=', 1)[1])]
        obj = tmp_path / 'probe.o'
        _run_probe_tool(['c++', '-std=gnu++20', *args, '-UNDEBUG', '-c', FIXTURES / 'rrf_sheave_numeric.cpp',
                        '-o', obj])
        link = [arg for arg in shlex.split((target / 'link.txt').read_text())
                if not arg.startswith('-Wl,--dependency-file')]
        link[link.index('-o') + 1] = str(exe)
        _run_probe_tool([*link, '-Wl,--wrap=_ZN4Move4ExitEv', obj], cwd=build)

    # The firmware's VSD path buffer requires a short directory name.
    with tempfile.TemporaryDirectory() as vsd_name:
        vsd = Path(vsd_name)
        shutil.copytree(FIXTURES.parents[2] / 'RRF/run/vsd/sys', vsd / 'sys')
        (vsd / 'gcodes').mkdir()
        (vsd / 'logs').mkdir()
        (vsd / 'gcodes/test.gcode').write_text(
            'M666 U1:1:1:1:1:1:1:1 N1:1:1:1:1:1:1:1\n'
            'M666 I5:5:5:5:5:5:5:5 X5:5:5:5:5:5:5:5\nG28\nM666 F1\n')
        result = subprocess.run([exe, '--vsd', vsd, '--gcode', 'gcodes/test.gcode',
                                 '-c', 'sys/config_copacabana.g', '--can-log', 'disable'],
                                text=True, capture_output=True, timeout=60)
        assert result.returncode == 0, result.stderr
        assert 'B1 numerical rejection passed' in result.stdout
