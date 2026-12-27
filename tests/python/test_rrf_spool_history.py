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


def _run_gcode(binary, code, config='config_hp4.g', *, expect_error=False):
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
        if expect_error:
            assert res.returncode != 0 or 'Error:' in (res.stdout + res.stderr), res.stdout + res.stderr
        else:
            assert res.returncode == 0, res.stdout + res.stderr
        positions = [tuple(map(float, m[:3])) for m in POSITION.findall(res.stdout)]
        counts = [tuple(map(int, m[3].split())) for m in POSITION.findall(res.stdout)]
        return positions, counts, res.stdout + res.stderr


@pytest.mark.slow
def test_rrf_storage_defaults_follow_the_machine_profile(firmware_simulator):
    binary = firmware_simulator
    bare = 'M669 K0\nM669 K6\nM666\n'
    _, _, output = _run_gcode(binary, bare)
    assert 'Q0.0070 K0.0000 V0' in output
    assert 'F0 B0 P0' in output

    _, _, output = _run_gcode(binary, 'M666 T40:40:40:40\nM666\nM666.1\nM409 K"move.kinematics"\n')
    assert 'Q0.0000 K0.0000 V1' in output
    assert 'T40.00:40.00:40.00:40.00' in output
    assert 'Z0.00:0.00:0.00:0.00' in output
    assert 'M666.1 C0.000000:0.000000:0.000000:0.000000' in output
    assert 'F1 B0 P0' in output
    assert '"spoolUncertain":true' in output

    _, _, output = _run_gcode(binary, 'M666\nM666 V1\n', config='config_hp4_w_line_layers.g',
                              expect_error=True)
    assert 'Q0.6366 K0.0000 V0' in output
    assert 'F1 B0 P0' in output
    assert 'Q cannot be combined' in output


@pytest.mark.slow
def test_rrf_strain_storage_tuning_height_is_set_reported_and_checked(firmware_simulator):
    _, _, output = _run_gcode(firmware_simulator, 'M666.2\nM666.2 H400\nM666.2\n')
    assert output.index('M666.2 H0.0') < output.index('M666.2 H400.0')
    _, _, output = _run_gcode(firmware_simulator, 'M666.2 H-1\n', expect_error=True)
    assert 'Strain storage tuning height H must be finite and >= 0' in output
    _, _, output = _run_gcode(firmware_simulator, 'M666.3\n', expect_error=True)
    assert 'Unsupported M666.3 subcommand' in output


@pytest.mark.slow
def test_rrf_storage_mode_changes_and_rollback_preserve_uncertainty(firmware_simulator):
    _, _, output = _run_gcode(
        firmware_simulator,
        'M666 Q0 K0 V0 F0 D1\n'
        'M409 K"move.kinematics"\n'
        'G1 H2 X5 F600\nM400\n'
        'M666 V1 F1\nM409 K"move.kinematics"\n'
        'M666 V0 F0\nM409 K"move.kinematics"\n',
    )
    states = [json.loads(line)['result'] for line in output.splitlines()
              if line.startswith('{"key":"move.kinematics"')]
    assert [state['spoolUncertain'] for state in states] == [False, True, True]


@pytest.mark.slow
@pytest.mark.skipif(bool(os.environ.get('HP_SIM5_RRF_BINARY')),
                    reason='Relinking requires objects from the local RRF test build')
@pytest.mark.parametrize("algorithm", [1, 2])
def test_rrf_spool_history_state_lifecycle_and_cost(tmp_path, algorithm):
    exe = tmp_path / 'probe_s5'
    with local_rrf_build() as build:
        target = build / 'CMakeFiles/rrf_simulator.dir'
        if not (target / 'flags.make').is_file():
            pytest.skip('Host API probe requires local RRF objects built with GNU Makefiles')
        flags = (target / 'flags.make').read_text().splitlines()
        args = [arg for line in flags if line.startswith(('CXX_DEFINES =', 'CXX_INCLUDES ='))
                for arg in shlex.split(line.split('=', 1)[1])]
        obj = tmp_path / 'probe_s5.o'
        # Inspect the real rings after rollback without exposing test hooks in RRF.
        _run_probe_tool(['c++', '-std=gnu++20', '-fno-access-control', *args, '-UNDEBUG', '-c',
                         FIXTURES / 'rrf_spool_history.cpp', '-o', obj])
        link = [arg for arg in shlex.split((target / 'link.txt').read_text())
                if not arg.startswith('-Wl,--dependency-file')]
        link[link.index('-o') + 1] = str(exe)
        intercept = ['_ZN4Move4ExitEv', '_ZN8HostRTOS18GetCurrentTaskBaseEv',
                     'TryMalloc', '_ZN5Tasks17TryAllocPermanentEmSt11align_val_t']
        _run_probe_tool([*link, *(f'-Wl,--wrap={symbol}' for symbol in intercept), obj], cwd=build)

    with tempfile.TemporaryDirectory() as vsd_name:
        vsd = Path(vsd_name)
        shutil.copytree(FIXTURES.parents[2] / 'RRF/run/vsd/sys', vsd / 'sys')
        (vsd / 'gcodes').mkdir()
        (vsd / 'logs').mkdir()
        (vsd / 'gcodes/test.gcode').write_text(
            'M595 P604\nM595\n'
            f'M666 Q0 K0.05 V1 T40:40:40:40 Z10:10:10:10\nG28\nM666 F{algorithm}\n'
            'G1 X12 F3000\nM400\nM114\nG1 X0\nM400\n')
        result = subprocess.run([exe, '--vsd', vsd, '--gcode', 'gcodes/test.gcode',
                                 '-c', 'sys/config_hp4.g', '--can-log', 'disable'],
                                text=True, capture_output=True, timeout=60)
        assert result.returncode == 0, result.stderr
        assert 'DDAs 604,' in result.stdout
        assert any(abs(float(m[0]) - 12) < .1 for m in POSITION.findall(result.stdout)), result.stdout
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
    # The first move stretches the lines, so make it before the first reset: both prints then start from equal drums.
    print_seq = 'G1 X400 Y-300 Z120 F6000\nG1 X-350 Y380 Z320\nG1 X200 Y200 Z80\nM400\nM114'
    pos, cnt, out = _run_gcode(
        binary,
        f'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12\nM666 F1\nG28\nG1 X10 F6000\nG1 X0\nM666 D1\nG28\n{print_seq}\nM666 D1\nG28\n{print_seq}\n',
    )
    assert len(pos) == 2, out
    assert cnt[0] == cnt[1]
    assert pos[0] == pytest.approx(pos[1], abs=1e-4)

    # 2. M37 simulation (both S1 debug and S2 normal) running moves, G28, and M666 D1 must NOT corrupt executedState!
    ref_test = (
        'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12\nM666 F1\nG28\n'
        'G1 X300 Y-250 Z100 F6000\nM400\nM114\n'
        'M400\nM114\nG1 X-200 Y250 Z250 F6000\nM400\nM114\n'
    )
    r_pos, r_cnt, _ = _run_gcode(binary, ref_test)
    for sim_mode in (1, 2):
        sim_test = (
            'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12\nM666 F1\nG28\n'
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
        'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nG1 X-250 Y320 Z260\nM400\n'
        'G1 X220 Y220 Z90\nG1 X0 Y0 Z0\nM400\nM114\n'
    )
    toggled = (
        'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12\nM666 F1\nG28\n'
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


def _extract_axes_status(stdout):
    statuses = []
    for line in stdout.splitlines():
        line = line.strip()
        if line.startswith('{"key":"move.axes"'):
            statuses.append(json.loads(line)['result'])
    return statuses


@pytest.mark.slow
def test_rrf_gcode_f0_tracking_rebase_m666_d1_and_uncertainty_flags(firmware_simulator):
    binary = firmware_simulator
    # 0. Firmware startup (even with default Z=0) initializes storage history as uncertain;
    # this is strictly advisory and non-blocking across G28, G1, G92, M666 F0/F1, and ONLY M666 D1 clears it.
    boot_pos, _, out_boot = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T40:40:40:40\nM666 F1\nG28\n'
        'M409 K"move.kinematics"\n'
        'G1 X120 Y-90 Z60 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
        'G28\nG92 X0 Y0 Z0\nM666 F0\nM666 F1\nM400\nM409 K"move.kinematics"\n'
        'M666 D1\nM400\nM409 K"move.kinematics"\n',
    )
    assert len(boot_pos) == 1 and boot_pos[0] == pytest.approx((120.0, -90.0, 60.0), abs=0.1)
    st_boot = _extract_kinematics_status(out_boot)
    assert len(st_boot) == 4, out_boot
    assert st_boot[0]['spoolUncertain'] is True
    assert st_boot[1]['spoolUncertain'] is True
    assert any(c > 0 for c in st_boot[1]['spoolCoils'])
    assert st_boot[2]['spoolUncertain'] is True
    assert st_boot[2]['spoolCoils'] == st_boot[1]['spoolCoils']
    assert st_boot[3]['spoolUncertain'] is False
    assert st_boot[3]['spoolCoils'] == [0, 0, 0, 0]

    # 1. Moving under M666 F0 continues tracking physical winding history and exposes OM fields cleanly.
    _, _, out_f0 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12 D1\nM666 F1\nG28\n'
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
        'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12 D1\nM666 F1\nG28\n'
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
    # unknown storage history MUST NOT block G1, G92, G28, or F0/F1; ONLY M666 D1 clears spoolCoils and spoolUncertain.
    h2_pos, _, out_h2 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12 D1\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nM400\n'
        'G1 H2 X-2500 Y-2500 Z-2500 U-2500 F6000\nM400\nM409 K"move.kinematics"\n'
        'G28\nM400\nM409 K"move.kinematics"\n'
        'G1 X100 Y-80 Z60 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
        'G92 X0 Y0 Z0\nM666 F0\nM666 F1\n'
        'M666 S20000 K0.05 V1 T40:40:40:40 Z12:12:12:12 W0.081\nM400\nM409 K"move.kinematics"\n'
        'M666 D1\nM400\nM409 K"move.kinematics"\n',
    )
    assert len(h2_pos) == 1 and h2_pos[0] == pytest.approx((100.0, -80.0, 60.0), abs=0.1)
    st_h2 = _extract_kinematics_status(out_h2)
    assert len(st_h2) == 5, out_h2
    assert st_h2[0]['spoolUncertain'] is True
    assert st_h2[1]['spoolUncertain'] is True  # G28 did NOT clear uncertainty or wipe coils!
    assert st_h2[1]['spoolCoils'] == st_h2[0]['spoolCoils']
    assert st_h2[2]['spoolUncertain'] is True  # G1 executed while uncertain and kept tracking coils!
    assert any(c > 0 for c in st_h2[2]['spoolCoils'])
    assert st_h2[3]['spoolUncertain'] is True  # Identical M666 resend + G92 + F0/F1 did NOT clear uncertainty!
    assert st_h2[3]['spoolCoils'] == st_h2[2]['spoolCoils']
    assert st_h2[4]['spoolUncertain'] is False
    assert st_h2[4]['spoolCoils'] == [0, 0, 0, 0]


@pytest.mark.slow
def test_rrf_parameter_updates_preserve_and_invalidate_properly(firmware_simulator):
    binary = firmware_simulator
    # Build wound history first, then test:
    # (a) Identical M666/M669 resends preserve coils, correction, and spoolUncertain=False
    # (b) Compatible updates (M666 W, M666 T, M669 A) preserve coils, omr_init, and keep spoolUncertain=False
    # (c) M666 S with V0 (K > 0) preserves coils and keeps spoolUncertain=False
    # (d) M666 S with V1, and M666 Z after motion preserve coils AND mark spoolUncertain=True without unhoming!
    _, _, out_v0 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V0 T12:12:12:12 Z5:5:5:5 D1\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nG1 X-250 Y320 Z260\nM400\nM409 K"move.kinematics"\n'
        'M666 S20000 K0.05 V0 W0.081 T12:12:12:12 Z5:5:5:5\nM400\nM409 K"move.kinematics"\n'
        'M666 W0.15 S25000\nM400\nM409 K"move.kinematics"\n'
        'M666 T30:30:30:30\nM400\nM409 K"move.kinematics"\n'
        'M669 A0.0:-1901.0:-280.0\nG28\nM400\nM409 K"move.kinematics"\n',
    )
    st_v0 = _extract_kinematics_status(out_v0)
    assert len(st_v0) == 5, out_v0
    assert any(c > 0 for c in st_v0[0]['spoolCoils'])
    assert st_v0[0]['spoolUncertain'] is False
    assert st_v0[1]['spoolCoils'] == st_v0[0]['spoolCoils']
    assert st_v0[1]['spoolCorrection'] == pytest.approx(st_v0[0]['spoolCorrection'], abs=1e-4)
    assert st_v0[1]['spoolUncertain'] is False
    assert st_v0[2]['spoolCoils'] == st_v0[0]['spoolCoils']
    assert st_v0[2]['spoolUncertain'] is False  # V0 + W/S update did not affect drum coil omr
    assert st_v0[3]['spoolCoils'] == st_v0[0]['spoolCoils']
    assert st_v0[3]['spoolCorrection'] == pytest.approx(st_v0[0]['spoolCorrection'], abs=1e-4)
    assert st_v0[3]['spoolUncertain'] is False  # G5 M666 T update MUST preserve winding history & validity!
    assert st_v0[4]['spoolCoils'] == st_v0[0]['spoolCoils']
    assert st_v0[4]['spoolUncertain'] is False  # M669 anchor update + G28 preserved coils cleanly

    v1_pos, _, out_v1 = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12 D1\nM666 F1\nG28\n'
        'G1 X350 Y-280 Z140 F6000\nG1 X-250 Y320 Z260\nM400\nM409 K"move.kinematics"\n'
        'M666 W0.20\nM400\nM409 K"move.kinematics"\n'
        'M666 T60:60:60:60\nM400\nM409 K"move.kinematics"\n'
        'M666 S25000\nM400\nM409 K"move.kinematics"\n'
        'G28\nM666 Z15:15:15:15 D1\nG1 X120 Y-90 Z50 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
        'M666 Z28:28:28:28\nG1 X0 Y0 Z0 F6000\nM400\nM114\nM409 K"move.kinematics"\n',
    )
    assert len(v1_pos) == 2
    assert v1_pos[0] == pytest.approx((120.0, -90.0, 50.0), abs=0.1)
    assert v1_pos[1] == pytest.approx((0.0, 0.0, 0.0), abs=0.1)
    st_v1 = _extract_kinematics_status(out_v1)
    assert len(st_v1) == 6, out_v1
    assert any(c > 0 for c in st_v1[0]['spoolCoils'])
    assert st_v1[0]['spoolUncertain'] is False
    assert st_v1[1]['spoolCoils'] == st_v1[0]['spoolCoils']
    assert st_v1[1]['spoolUncertain'] is False  # Compatible W change preserved coils & validity
    assert st_v1[2]['spoolCoils'] == st_v1[0]['spoolCoils']
    assert st_v1[2]['spoolUncertain'] is False  # G5 T change under V1 preserved coils & validity!
    assert st_v1[3]['spoolCoils'] == st_v1[0]['spoolCoils']
    assert st_v1[3]['spoolUncertain'] is True   # V1 + S change preserved coils AND marked uncertain
    assert st_v1[4]['spoolUncertain'] is False  # M666 Z... D1 reset baseline and cleared uncertain WITHOUT unhoming!
    assert st_v1[5]['spoolUncertain'] is True   # Changing M666 Z after motion marked uncertain WITHOUT unhoming!

    # Explicit M564 H1 S1 homed-state check: M666 Z and M666 Z... D1 MUST NOT unhome axes (subsequent G1 moves execute),
    # whereas changing G5 M666 T keeps spoolCoils intact and spoolUncertain=False while preserving G5 requiresRehome.
    h_pos, _, out_homed = _run_gcode(
        binary,
        'M208 S1 X-500 Y-500 Z-10\nM208 X500 Y500 Z2000\nM564 H1 S1\n'
        'M666 Q0 K0.05 V1 T40:40:40:40 Z12:12:12:12 D1\nM666 F1\nG28\n'
        'G1 X120 Y-90 Z50 F6000\nM400\nM409 K"move.axes"\nM409 K"move.kinematics"\n'
        'M666 Z18:18:18:18\nM400\nM409 K"move.axes"\nM409 K"move.kinematics"\n'
        'G1 X80 Y-40 Z40 F6000\nM400\nM114\n'
        'M666 Z15:15:15:15 D1\nM400\nM409 K"move.axes"\nM409 K"move.kinematics"\n'
        'G1 X60 Y-30 Z30 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
        'M666 T60:60:60:60\nM400\nM409 K"move.axes"\nM409 K"move.kinematics"\n',
    )
    assert len(h_pos) == 2, out_homed
    assert h_pos[0] == pytest.approx((80.0, -40.0, 40.0), abs=0.1)
    assert h_pos[1] == pytest.approx((60.0, -30.0, 30.0), abs=0.1)
    ax_homed = _extract_axes_status(out_homed)
    kn_homed = _extract_kinematics_status(out_homed)
    assert len(ax_homed) == 4 and len(kn_homed) == 5, out_homed
    assert all(ax['homed'] is True for ax in ax_homed[0][:3])
    assert all(ax['homed'] is True for ax in ax_homed[1][:3])
    assert kn_homed[1]['spoolUncertain'] is True
    assert all(ax['homed'] is True for ax in ax_homed[2][:3])
    assert kn_homed[2]['spoolUncertain'] is False
    assert kn_homed[2]['spoolCoils'] == [0, 0, 0, 0]
    assert kn_homed[3]['spoolCoils'] != [0, 0, 0, 0]
    assert kn_homed[4]['spoolCoils'] == kn_homed[3]['spoolCoils']
    assert kn_homed[4]['spoolUncertain'] is False
    assert any(ax['homed'] is False for ax in ax_homed[3][:3])

    # Default Z=0 even when M666 T=40: pure unwind from origin gives zero storage correction,
    # while explicit Z=60 (5 N/strand on axis 3 with U=4, N=3) shifts unwind storage strictly by Z;
    # bare M666 prints T and Z separately; negative M666 Z is rejected cleanly without mutating state.
    _, _, out_dec = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T40:40:40:40\nM666 F1\nG28\n'
        'G1 X0 Y0 Z-200 F6000\nM400\nM409 K"move.kinematics"\n'
        'G1 X0 Y0 Z0 F6000\nM400\n'
        'M666 Z60:60:60:60 D1\n'
        'G1 X0 Y0 Z-200 F6000\nM400\nM409 K"move.kinematics"\n'
        'M666\n',
    )
    st_dec = _extract_kinematics_status(out_dec)
    assert len(st_dec) == 2, out_dec
    assert st_dec[0]['spoolCoils'][3] == 0
    assert st_dec[0]['spoolCorrection'][3] == pytest.approx(0.0, abs=1e-4)
    assert st_dec[1]['spoolCoils'][3] == 0
    f_strand_z60 = 60.0 / (4.0 * 3.0)
    omr_z60 = (f_strand_z60 / 20000.0 + 0.05 * f_strand_z60 / (30.0 ** 2)) / (1.0 + f_strand_z60 / 20000.0)
    expected_corr_z60 = -200.0 * omr_z60
    assert st_dec[1]['spoolCorrection'][3] == pytest.approx(expected_corr_z60, abs=1e-3)
    assert st_dec[1]['spoolCorrection'][3] < -0.08
    assert 'T40.00:40.00:40.00:40.00' in out_dec
    assert 'Z60.00:60.00:60.00:60.00' in out_dec

    _, _, out_neg_z = _run_gcode(
        binary,
        'M666 Q0 K0.05 V1 T40:40:40:40 Z15:15:15:15 D1\nM666 F1\nG28\n'
        'M666 Z-1:15:15:15\nM400\nM409 K"move.kinematics"\nM666\n',
        expect_error=True,
    )
    assert 'Initial storage tension Z must be finite and >= 0' in out_neg_z
    assert 'Z15.00:15.00:15.00:15.00' in out_neg_z
    st_neg = _extract_kinematics_status(out_neg_z)
    assert st_neg and st_neg[-1]['spoolUncertain'] is False


@pytest.mark.slow
def test_rrf_m666_1_structural_compliance_decoupled_from_s4_spool_storage(firmware_simulator):
    """M666.1 C adds L3 series structural compliance to span flex without entering S4 drum strain or marking spool uncertain."""
    binary = firmware_simulator
    # 1. Default M666.1 query reports zeros; setting M666.1 C after motion preserves spool coils & spoolUncertain=False.
    _, _, out_c = _run_gcode(
        binary,
        'M666.1\n'
        'M666 S1000000 Q0 K0 V1 T40:40:40:40 Z20:20:20:20 D1\nM666 F1\nG28\n'
        'G1 X300 Y-250 Z150 F6000\nM400\nM409 K"move.kinematics"\n'
        'M666.1 C0.25:0.25:0.25:0.25\nM400\nM409 K"move.kinematics"\nM666.1\n',
    )
    assert 'M666.1 C0.000000:0.000000:0.000000:0.000000' in out_c
    assert 'M666.1 C0.250000:0.250000:0.250000:0.250000' in out_c
    st_c = _extract_kinematics_status(out_c)
    assert len(st_c) == 2, out_c
    assert st_c[0]['structuralCompliance'] == pytest.approx([0.0, 0.0, 0.0, 0.0], abs=1e-6)
    assert st_c[1]['structuralCompliance'] == pytest.approx([0.25, 0.25, 0.25, 0.25], abs=1e-6)
    assert any(c > 0 for c in st_c[0]['spoolCoils'])
    assert st_c[1]['spoolCoils'] == st_c[0]['spoolCoils']
    assert st_c[1]['spoolCorrection'] == pytest.approx(st_c[0]['spoolCorrection'], abs=1e-4)
    assert st_c[1]['spoolUncertain'] is False  # L3 structural compliance NEVER invalidates S4/S5/S6 drum history!

    # 2. Flexible anchors (M666.1 C0.25) + nearly inextensible rope (M666 S1000000, K0, V1):
    #    Winding/unwinding keeps spoolCorrection near zero (~1e-4 mm from 1e6 N rope), NOT L3!
    #    Meanwhile motor counts shift visibly from L3 span extension (T_home vs pose tension).
    pos_l3, steps_l3, out_l3 = _run_gcode(
        binary,
        'M666 S1000000 Q0 K0 V1 T40:40:40:40 Z40:40:40:40 D1\n'
        'M666.1 C0.25:0.25:0.25:0.25\nM666 F1\nG28\n'
        'G1 X0 Y0 Z250 F6000\nM400\nM114\nM409 K"move.kinematics"\n',
    )
    pos_0, steps_0, out_0 = _run_gcode(
        binary,
        'M666 S1000000 Q0 K0 V1 T40:40:40:40 Z40:40:40:40 D1\n'
        'M666.1 C0:0:0:0\nM666 F1\nG28\n'
        'G1 X0 Y0 Z250 F6000\nM400\nM114\nM409 K"move.kinematics"\n',
    )
    assert pos_l3[0] == pytest.approx((0.0, 0.0, 250.0), abs=0.1)
    assert pos_0[0] == pytest.approx((0.0, 0.0, 250.0), abs=0.1)
    # Motor steps differ substantially because of L3 span deflection (homeTension 40 N vs static tension at Z=250).
    assert max(abs(a - b) for a, b in zip(steps_l3[0], steps_0[0])) > 100
    st_l3 = _extract_kinematics_status(out_l3)[-1]
    st_0 = _extract_kinematics_status(out_0)[-1]
    # Drum storage correction is nearly zero in BOTH cases and matches closely (structural compliance not wound onto drum!).
    assert max(abs(x) for x in st_l3['spoolCorrection']) < 0.01
    assert st_l3['spoolCorrection'] == pytest.approx(st_0['spoolCorrection'], abs=0.002)

    # 3. Reject negative structural compliance. Unsupported subcommands are covered with M666.2 (strain storage tuning).
    _, _, out_neg = _run_gcode(binary, 'M666.1 C-0.1:0:0:0\n', expect_error=True)
    assert 'Structural compliance C must be finite and >= 0' in out_neg


@pytest.mark.slow
def test_rrf_m666_1_rebase_g92_and_g28_consistent_with_motion(firmware_simulator):
    """G28 and G92 coordinate rebasing under nonzero M666.1 C must use the same L3 rest-payout reference as motion."""
    binary = firmware_simulator
    # Use homeTension=0 N and active tension ~20+ N with C_struct=0.15 mm/N so F_i*C_struct >= 3 mm per axis.
    setup = (
        'M666 S100000 Q0 K0.05 V1 T0:0:0:0 Z0:0:0:0 I20:20:20:20 X80:80:80:80 D1\n'
        'M666.1 C0.15:0.15:0.15:0.15\n'
        'M666 F1\n'
    )
    # 1. G28 followed by stationary move to origin must not induce fictitious material transfer.
    pos_g28, steps_g28, out_g28 = _run_gcode(
        binary,
        setup
        + 'G28\nM400\nM114\nM409 K"move.kinematics"\n'
        + 'G1 X0 Y0 Z0 F3000\nM400\nM114\nM409 K"move.kinematics"\n',
    )
    st_g28 = _extract_kinematics_status(out_g28)
    assert len(st_g28) == 2, out_g28
    assert steps_g28[1] == steps_g28[0]
    assert st_g28[1]['spoolCoils'] == st_g28[0]['spoolCoils']
    assert st_g28[1]['spoolCorrection'] == pytest.approx(st_g28[0]['spoolCorrection'], abs=1e-4)

    # 2. Move to an off-origin pose, rebase with identity G92, issue a stationary command, then move again;
    #    compare against the same trajectory without G92. Any L3 omission in rebasing would inject ~3 mm of
    #    fictitious winding/unwinding and shift spoolCoils/spoolCorrection and motor steps.
    traj_with_g92 = (
        setup
        + 'G28\n'
        + 'G1 X200 Y-150 Z120 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
        + 'G92 X200 Y-150 Z120\nM400\nM409 K"move.kinematics"\n'
        + 'G1 X200 Y-150 Z120 F3000\nM400\nM114\nM409 K"move.kinematics"\n'
        + 'G1 X260 Y-100 Z170 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
    )
    traj_no_g92 = (
        setup
        + 'G28\n'
        + 'G1 X200 Y-150 Z120 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
        + 'G1 X260 Y-100 Z170 F6000\nM400\nM114\nM409 K"move.kinematics"\n'
    )
    _, steps_a, out_a = _run_gcode(binary, traj_with_g92)
    _, steps_b, out_b = _run_gcode(binary, traj_no_g92)
    st_a = _extract_kinematics_status(out_a)
    st_b = _extract_kinematics_status(out_b)
    assert len(st_a) == 4 and len(st_b) == 2
    # Identity G92 + stationary command must not move motors or inject fictitious coils/correction.
    assert steps_a[1] == steps_a[0]
    assert st_a[1]['spoolCoils'] == st_a[0]['spoolCoils']
    assert st_a[2]['spoolCoils'] == st_a[0]['spoolCoils']
    assert st_a[1]['spoolCorrection'] == pytest.approx(st_a[0]['spoolCorrection'], abs=1e-4)
    assert st_a[2]['spoolCorrection'] == pytest.approx(st_a[0]['spoolCorrection'], abs=1e-4)
    # Subsequent move after G92 must match the un-rebased trajectory.
    assert steps_a[2] == steps_b[1]
    assert st_a[3]['spoolCoils'] == st_b[1]['spoolCoils']
    assert st_a[3]['spoolCorrection'] == pytest.approx(st_b[1]['spoolCorrection'], abs=1e-4)


@pytest.mark.slow
def test_rrf_mover_reeving_is_an_independent_elastic_length(firmware_simulator):
    # Uniform strand tension makes an extra free mm on the effector and
    # one on the guy equivalent. A routed contact breaks that symmetry.
    setup = ('M666 S10000 Q0 K0 V0 T80:80:80:80 D1\n'
             'M666 Y500:500:500:400\nM666 F1\n')
    move = 'G28\nG1 X130 Y-90 Z250 F6000\nM400\nM114\n'
    baseline = _run_gcode(firmware_simulator, setup + move)[1][0]
    pos, counts, output = _run_gcode(
        firmware_simulator, setup + 'M666.1 L85.512:85.512:85.512:0\nM666.1\n' + move)
    assert 'L85.512:85.512:85.512:0.000' in output
    assert pos[0] == pytest.approx((130., -90., 250.), abs=.1)
    assert counts[0] != baseline
    equivalent = _run_gcode(
        firmware_simulator, setup + 'M666 Y585.512:585.512:585.512:400\n' + move)[1][0]
    assert counts[0] == pytest.approx(equivalent, abs=1)

    _, _, output = _run_gcode(
        firmware_simulator,
        'M666 S20000 Q0 V1 D1\nM666 F1\nG28\nG1 X300 Y-250 Z150 F6000\nM400\n'
        'M409 K"move.kinematics"\nM666.1 C0.1:0:0:0 L85.512:0:12:0\n'
        'M400\nM409 K"move.kinematics"\n')
    before, after = _extract_kinematics_status(output)
    assert before['effectorReevingLengths'] == [0] * 4
    assert after['effectorReevingLengths'] == pytest.approx([85.512, 0, 12, 0], abs=1e-3)
    assert after['structuralCompliance'] == pytest.approx([.1, 0, 0, 0])
    assert any(before['spoolCoils'])
    for field in ('spoolCoils', 'spoolCorrection', 'spoolUncertain'):
        assert before[field] == after[field]
    _, _, output = _run_gcode(firmware_simulator, 'M666.1 C0:0:0:0 L0:-1:0:0\n', expect_error=True)
    assert 'Effector reeving length L must be finite and >= 0' in output
