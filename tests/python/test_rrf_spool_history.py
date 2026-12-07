"""Exercise the history-dependent S5/S6 dual-horizon C++ API and G-code lifecycle on RRF."""
import json
import os
import re
import shlex
import shutil
import subprocess
import tempfile
from pathlib import Path

import pytest

from scripts.build_test_artifacts import local_rrf_build
from .kinematics_reference import FIXTURES
from .test_rrf_sheave_numeric import _run_probe_tool


POSITION = re.compile(r'^X:([-\d.]+) Y:([-\d.]+) Z:([-\d.]+).* Count ([-\d ]+) Machine', re.M)


def _run_gcode(binary, code, config='config_hp4.g'):
    with tempfile.TemporaryDirectory(prefix='rrf-s5-') as vsd_name:
        vsd = Path(vsd_name)
        shutil.copytree(FIXTURES.parents[2] / 'RRF/run/vsd/sys', vsd / 'sys')
        (vsd / 'gcodes').mkdir()
        (vsd / 'logs').mkdir()
        (vsd / 'gcodes/test.gcode').write_text(code + '\n')
        res = subprocess.run(
            [str(binary), '--vsd', str(vsd), '--gcode', 'gcodes/test.gcode',
             '-c', f'sys/{config}', '--can-log', 'disable'],
            capture_output=True, text=True, timeout=60,
        )
        assert res.returncode == 0, res.stdout + res.stderr
        positions = [tuple(map(float, m[:3])) for m in POSITION.findall(res.stdout)]
        counts = [tuple(map(int, m[3].split())) for m in POSITION.findall(res.stdout)]
        return positions, counts, res.stdout


@pytest.mark.slow
@pytest.mark.skipif(bool(os.environ.get('HP_SIM5_RRF_BINARY')),
                    reason='Relinking requires objects from the local RRF test build')
def test_rrf_spool_history_state_lifecycle_and_cost(tmp_path):
    exe = tmp_path / 'probe_s5'
    with local_rrf_build() as build:
        target = build / 'CMakeFiles/rrf_simulator.dir'
        if not (target / 'flags.make').is_file():
            pytest.skip('Host API probe requires local RRF objects built with GNU Makefiles')
        flags = (target / 'flags.make').read_text().splitlines()
        args = [arg for line in flags if line.startswith(('CXX_DEFINES =', 'CXX_INCLUDES ='))
                for arg in shlex.split(line.split('=', 1)[1])]
        obj = tmp_path / 'probe_s5.o'
        _run_probe_tool(['c++', '-std=gnu++20', *args, '-UNDEBUG', '-c',
                         FIXTURES / 'rrf_spool_history.cpp', '-o', obj])
        link = [arg for arg in shlex.split((target / 'link.txt').read_text())
                if not arg.startswith('-Wl,--dependency-file')]
        link[link.index('-o') + 1] = str(exe)
        _run_probe_tool([*link, '-Wl,--wrap=_ZN4Move4ExitEv', obj], cwd=build)

    with tempfile.TemporaryDirectory() as vsd_name:
        vsd = Path(vsd_name)
        shutil.copytree(FIXTURES.parents[2] / 'RRF/run/vsd/sys', vsd / 'sys')
        (vsd / 'gcodes').mkdir()
        (vsd / 'logs').mkdir()
        (vsd / 'gcodes/test.gcode').write_text(
            'M666 Q0 K0.05 V1 T10:10:10:10\nG28\nM666 F1\n')
        result = subprocess.run([exe, '--vsd', vsd, '--gcode', 'gcodes/test.gcode',
                                 '-c', 'sys/config_hp4.g', '--can-log', 'disable'],
                                text=True, capture_output=True, timeout=60)
        assert result.returncode == 0, result.stderr
        assert 'RRF spool history probe passed' in result.stdout
        m = re.search(
            r'RRF_METRICS axis=(\d+) physics=(\d+) transition=(\d+) dda=(\d+) kin=(\d+) plan_replay_us=([\d.]+) max_coils=(\d+)',
            result.stdout,
        )
        assert m, result.stdout
        print(m.group(0))
        axis_b, phys_b, tr_b = int(m.group(1)), int(m.group(2)), int(m.group(3))
        assert axis_b <= 560
        assert phys_b <= 4500
        assert tr_b <= 48
        assert float(m.group(6)) < 2000.0


@pytest.mark.slow
def test_rrf_gcode_homing_simulation_and_flex_toggle_preserve_spool_invariants(firmware_simulator):
    binary = firmware_simulator
    # 1. Explicit M666 D1 (+ G28) resets winding history so identical second print matches first bit-for-bit,
    # whereas ordinary G28 alone preserves coils across re-homing.
    print_seq = 'G1 X400 Y-300 Z120 F6000\nG1 X-350 Y380 Z320\nG1 X200 Y200 Z80\nM400\nM114'
    pos, cnt, out = _run_gcode(
        binary,
        f'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n{print_seq}\nM666 D1\nG28\n{print_seq}\n',
    )
    assert len(pos) == 2, out
    assert cnt[0] == cnt[1]
    assert pos[0] == pytest.approx(pos[1], abs=1e-4)

    # 2. M37 simulation (both S1 debug and S2 normal) running moves, G28, and M666 D1 must NOT corrupt executedState!
    ref_test = (
        'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n'
        'G1 X300 Y-250 Z100 F6000\nM400\nM114\n'
        'M400\nM114\nG1 X-200 Y250 Z250 F6000\nM400\nM114\n'
    )
    r_pos, r_cnt, _ = _run_gcode(binary, ref_test)
    for sim_mode in (1, 2):
        sim_test = (
            'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n'
            'G1 X300 Y-250 Z100 F6000\nM400\nM114\n'
            f'M37 S{sim_mode}\nG1 X-400 Y400 Z300 F6000\nM666 D1\nG28\nG1 X100 Y100 Z50\nM37 S0\n'
            'M400\nM114\nG1 X-200 Y250 Z250 F6000\nM400\nM114\n'
        )
        s_pos, s_cnt, _ = _run_gcode(binary, sim_test)
        assert s_cnt == r_cnt
        assert s_pos[0] == r_pos[0]
        # EndSimulation reconstructs user coords from step-quantized endpoints, so allow 1 step (~0.05 mm).
        assert s_pos[1] == pytest.approx(r_pos[1], abs=0.05)
        assert s_pos[2] == r_pos[2]

    # 3. Toggling M666 F0 -> F1 during a print pause preserves wound coils so resumed motion matches uninterrupted F1.
    uninterrupted = (
        'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nG1 X-250 Y320 Z260\nM400\n'
        'G1 X220 Y220 Z90\nG1 X0 Y0 Z0\nM400\nM114\n'
    )
    toggled = (
        'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nG1 X-250 Y320 Z260\nM400\n'
        'M666 F0\nM400\nM666 F1\n'
        'G1 X220 Y220 Z90\nG1 X0 Y0 Z0\nM400\nM114\n'
    )
    u_pos, u_cnt, _ = _run_gcode(binary, uninterrupted)
    t_pos, t_cnt, _ = _run_gcode(binary, toggled)
    assert t_cnt == u_cnt
    assert t_pos == u_pos


def _extract_kinematics_status(stdout):
    statuses = []
    for line in stdout.splitlines():
        line = line.strip()
        if line.startswith('{"key":"move.kinematics"'):
            statuses.append(json.loads(line)['result'])
    return statuses


@pytest.mark.slow
def test_rrf_gcode_f0_tracking_rebase_m666_d1_and_uncertainty_flags(firmware_simulator):
    binary = firmware_simulator
    # 1. Moving under M666 F0 continues tracking physical winding history and exposes OM fields cleanly.
    _, _, out_f0 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nM400\nM409 K"move.kinematics"\n'
        'M666 F0\nG1 X-250 Y320 Z260 F6000\nM400\nM409 K"move.kinematics"\n'
        'M666 F1\nG1 X220 Y220 Z90 F6000\nM400\nM409 K"move.kinematics"\n',
    )
    st_f0 = _extract_kinematics_status(out_f0)
    assert len(st_f0) == 3, out_f0
    assert any(c > 0 for c in st_f0[0]['spoolCoils'])
    assert st_f0[0]['spoolUncertain'] is False
    # During F0 motion, coils stay tracked (nonzero) and spoolCorrection updates rather than wiping to 0.
    assert any(c > 0 for c in st_f0[1]['spoolCoils'])
    assert st_f0[1]['spoolCorrection'] != pytest.approx(st_f0[0]['spoolCorrection'], abs=1e-4)
    assert st_f0[1]['spoolUncertain'] is False
    assert any(c > 0 for c in st_f0[2]['spoolCoils'])
    assert st_f0[2]['spoolUncertain'] is False

    # 2. Standalone G92 and ordinary G28 BOTH rebase coordinates while preserving coils & deficit and causing zero jump;
    # M666 D1 alone resets coils to 0 and clears uncertainty.
    g92_pos, g92_cnt, out_g92 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nG1 X-250 Y320 Z260\nM400\nM409 K"move.kinematics"\n'
        'G92 X10 Y-10 Z5\nM400\nM114\nM409 K"move.kinematics"\n'
        'G1 X10 Y-10 Z5 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
        'G28\nM400\nM409 K"move.kinematics"\n'
        'M666 D1\nM400\nM409 K"move.kinematics"\n',
    )
    st_g92 = _extract_kinematics_status(out_g92)
    assert len(st_g92) == 5, out_g92
    assert any(c > 0 for c in st_g92[0]['spoolCoils'])
    assert st_g92[1]['spoolCoils'] == st_g92[0]['spoolCoils']
    assert st_g92[1]['spoolCorrection'] == pytest.approx(st_g92[0]['spoolCorrection'], abs=1e-4)
    # Zero-motion G1 after G92 leaves coils, corrections, and motor counts unchanged.
    assert st_g92[2]['spoolCoils'] == st_g92[1]['spoolCoils']
    assert st_g92[2]['spoolCorrection'] == pytest.approx(st_g92[1]['spoolCorrection'], abs=1e-4)
    assert g92_cnt[1] == g92_cnt[0]
    assert g92_pos[1] == pytest.approx(g92_pos[0], abs=1e-4)
    # Ordinary G28 (homeall.g) preserves coils & correction; does NOT initialize physical drums.
    assert st_g92[3]['spoolCoils'] == st_g92[2]['spoolCoils']
    assert st_g92[3]['spoolCorrection'] == pytest.approx(st_g92[2]['spoolCorrection'], abs=1e-4)
    # M666 D1 explicitly resets drum storage stacks.
    assert st_g92[4]['spoolCoils'] == [0, 0, 0, 0]
    assert st_g92[4]['spoolUncertain'] is False

    # 3. Unreconstructable G1 H2 raw motor move sets spoolUncertain=true; G28 and parameter resends keep it sticky;
    # ONLY M666 D1 clears spoolCoils and spoolUncertain.
    _, _, out_h2 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nM400\n'
        'G1 H2 X-2500 Y-2500 Z-2500 U-2500 F6000\nM400\nM409 K"move.kinematics"\n'
        'G28\nM400\nM409 K"move.kinematics"\n'
        'M666 S20000 K0.05 V1 T12:12:12:12 W0.081\nM400\nM409 K"move.kinematics"\n'
        'M666 D1\nM400\nM409 K"move.kinematics"\n',
    )
    st_h2 = _extract_kinematics_status(out_h2)
    assert len(st_h2) == 4, out_h2
    assert st_h2[0]['spoolUncertain'] is True
    assert st_h2[1]['spoolUncertain'] is True  # G28 did NOT clear uncertainty!
    assert st_h2[1]['spoolCoils'] == st_h2[0]['spoolCoils']
    assert st_h2[2]['spoolUncertain'] is True  # Identical M666 resend did NOT clear uncertainty or coils!
    assert st_h2[2]['spoolCoils'] == st_h2[0]['spoolCoils']
    assert st_h2[3]['spoolUncertain'] is False
    assert st_h2[3]['spoolCoils'] == [0, 0, 0, 0]


@pytest.mark.slow
def test_rrf_parameter_updates_preserve_and_invalidate_properly(firmware_simulator):
    binary = firmware_simulator
    # Build wound history first, then test:
    # (a) Identical M666/M669 resends preserve coils, correction, and spoolUncertain=False
    # (b) Compatible updates (M666 W, M669 A) preserve coils and keep spoolUncertain=False
    # (c) M666 S with V0 (K > 0) preserves coils and keeps spoolUncertain=False
    # (d) M666 S with V1 (and M666 K / T) preserves coils (no erasure!) and marks spoolUncertain=True
    _, _, out_v0 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V0 T12:12:12:12\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nG1 X-250 Y320 Z260\nM400\nM409 K"move.kinematics"\n'
        'M666 S20000 K0.05 V0 W0.081 T12:12:12:12\nM400\nM409 K"move.kinematics"\n'
        'M666 W0.15 S25000\nM400\nM409 K"move.kinematics"\n'
        'M669 A0.0:-1901.0:-280.0\nG28\nM400\nM409 K"move.kinematics"\n',
    )
    st_v0 = _extract_kinematics_status(out_v0)
    assert len(st_v0) == 4, out_v0
    assert any(c > 0 for c in st_v0[0]['spoolCoils'])
    assert st_v0[0]['spoolUncertain'] is False
    assert st_v0[1]['spoolCoils'] == st_v0[0]['spoolCoils']
    assert st_v0[1]['spoolCorrection'] == pytest.approx(st_v0[0]['spoolCorrection'], abs=1e-4)
    assert st_v0[1]['spoolUncertain'] is False
    assert st_v0[2]['spoolCoils'] == st_v0[0]['spoolCoils']
    assert st_v0[2]['spoolUncertain'] is False  # V0 + W/S update did not affect drum coil omr
    assert st_v0[3]['spoolCoils'] == st_v0[0]['spoolCoils']
    assert st_v0[3]['spoolUncertain'] is False  # M669 anchor update + G28 preserved coils cleanly

    _, _, out_v1 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T12:12:12:12\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nG1 X-250 Y320 Z260\nM400\nM409 K"move.kinematics"\n'
        'M666 W0.20\nM400\nM409 K"move.kinematics"\n'
        'M666 S25000\nM400\nM409 K"move.kinematics"\n'
        'M666 D1\nM400\nM409 K"move.kinematics"\n',
    )
    st_v1 = _extract_kinematics_status(out_v1)
    assert len(st_v1) == 4, out_v1
    assert any(c > 0 for c in st_v1[0]['spoolCoils'])
    assert st_v1[0]['spoolUncertain'] is False
    assert st_v1[1]['spoolCoils'] == st_v1[0]['spoolCoils']
    assert st_v1[1]['spoolUncertain'] is False  # Compatible W change preserved coils & validity
    assert st_v1[2]['spoolCoils'] == st_v1[0]['spoolCoils']
    assert st_v1[2]['spoolUncertain'] is True   # V1 + S change preserved coils AND marked uncertain
    assert st_v1[3]['spoolCoils'] == [0, 0, 0, 0]
    assert st_v1[3]['spoolUncertain'] is False
