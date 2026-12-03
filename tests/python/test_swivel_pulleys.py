"""Swivel pulley anchors in RRF and Klipper against an independent wrap reference.

COPacabana's anchors are swivel pulleys: the line enters each one along a fixed
axis, wraps the wheel and leaves from a tangent point that moves with the mover.
"""
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'flex-compensation-dev/hangprinter-flex-compensation'))
from test_swivel import reference  # noqa: E402

# COPacabana.xml entry points relative to PlaneA P0, and platform attachments (mm)
ENTRIES = np.array([[-2427.578, 1959.987, 2157.96], [2411.243, 1944.128, 2170.735],
                    [2408.63, -1976.237, 2149.285], [-2433.437, -1965.415, 2158.603],
                    [-2298.856, 1609.864, -925.174], [2315.327, 1615.126, -848.102],
                    [2308.631, -1613.281, -925.031], [-2385.985, -1614.363, -846.768]])
ATTACHMENTS = np.array([[-150, 236.5, 22.5], [150, 236.5, 22.5], [150, -236.5, 22.5], [-150, -236.5, 22.5],
                        [-200, 150, 575], [200, 150, 575], [200, -150, 575], [-200, -150, 575]], float)
ANCHORS = ENTRIES - ATTACHMENTS
AXES = np.array([[-1., 0, 0], [1, 0, 0], [1, 0, 0], [-1, 0, 0]] * 2)
RADII = np.array([37.] * 4 + [33.] * 4)
HOME = np.array([90.51, 84.99, 90.51, 84.15, 40.16, 34.93, 35.64, 30.83])
EA, GUY = 118500., 200.


def swivel_lengths(p):
    return np.array([reference(a, u, r, np.asarray(p, float))[0] for a, u, r in zip(ANCHORS, AXES, RADII)])


def test_firmware_copies_of_the_geometry_header_are_identical():
    dev = (ROOT / 'flex-compensation-dev/hangprinter-flex-compensation/swivel_pulley.h').read_bytes()
    assert (ROOT / 'RRF/ReprapFirmware/src/Movement/Kinematics/SwivelPulley.h').read_bytes() == dev
    assert (ROOT / 'klipper/klippy/chelper/swivel_pulley.h').read_bytes() == dev


@pytest.fixture(scope='module')
def klipper():
    sys.path.insert(0, str(ROOT / 'klipper/klippy'))
    import chelper
    ffi, lib = chelper.get_ffi()
    wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    n = len(ANCHORS)
    d = lambda values: ffi.new('double[]', [float(v) for v in np.ravel(values)])
    lib.winch_flex_configure(wf, n, d(ANCHORS), d(ATTACHMENTS), 0., 13.9, EA, d([50.] * n), d([700.] * n),
                             d([GUY] * n), 1, 0, 0, ffi.new('int[]', [1] * n), ffi.new('int[]', [1] * n), 0., 0)
    lib.winch_flex_set_swivels(wf, d(RADII), d(AXES), d(np.zeros(n)))
    lib.winch_flex_set_anchor_mode(wf, 3)

    def arrays(p):
        distances, flex = ffi.new('double[]', n), ffi.new('double[]', n)
        lib.winch_flex_calc_arrays(wf, *p, distances, flex)
        return np.array(list(distances)), np.array(list(flex))
    return ffi, lib, wf, arrays, d


def test_klipper_line_lengths_and_forward_round_trip(klipper):
    ffi, lib, wf, arrays, d = klipper
    rng = np.random.default_rng(4614)
    for p in rng.uniform([-700, -700, -300], [700, 700, 800], (20, 3)):
        np.testing.assert_allclose(arrays(p)[0], swivel_lengths(p), atol=1e-6)
    for enabled in (0, 1):
        lib.winch_flex_set_enabled(wf, enabled)
        origin = arrays((0., 0., 0.))[0]
        for p in rng.uniform([-700, -700, -300], [700, 700, 800], (10, 3)):
            distances, flex = arrays(p)
            out = ffi.new('double[3]')
            assert lib.winch_forward_solve(wf, d(distances - origin + flex), d([0, 0, 0]), 1e-3, 1e-3, 3, 30,
                                           out, ffi.NULL, ffi.NULL)
            np.testing.assert_allclose(list(out), p, atol=1e-3)
    lib.winch_flex_set_enabled(wf, 0)


def test_klipper_home_tension_is_the_stretch_already_in_the_lines(klipper):
    ffi, lib, wf, arrays, d = klipper
    lib.winch_flex_set_enabled(wf, 1)
    p = (300., -200., 100.)
    plain = arrays(p)[1]
    lib.winch_flex_set_swivels(wf, d(RADII), d(AXES), d(HOME))
    homed = arrays(p)[1]
    lib.winch_flex_set_swivels(wf, d(RADII), d(AXES), d(np.zeros(len(HOME))))
    lib.winch_flex_set_enabled(wf, 0)
    np.testing.assert_allclose(homed - plain, HOME * (swivel_lengths((0, 0, 0)) + GUY) / EA, atol=1e-9)


POSITION = re.compile(r'^X:([-\d.]+) Y:([-\d.]+) Z:([-\d.]+).* Count ([-\d ]+) Machine', re.M)


def rrf(code, tmp_path, firmware_simulator, config='config_copacabana.g'):
    if not (tmp_path / 'sys').exists():
        shutil.copytree(ROOT / 'RRF/run/vsd/sys', tmp_path / 'sys')
        (tmp_path / 'gcodes').mkdir()
        (tmp_path / 'logs').mkdir()
    # The host file-input reader needs trailing data to execute short files.
    (tmp_path / 'gcodes/test.gcode').write_text(code + '\n' + '; padding\n' * 1000)
    result = subprocess.run([str(firmware_simulator), '--vsd', str(tmp_path), '--gcode',
                             'gcodes/test.gcode', '-c', f'sys/{config}', '--can-log', 'logs/test.csv'],
                            capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout + result.stderr


def test_rrf_motor_steps_follow_swivel_lengths(tmp_path, firmware_simulator):
    target = np.array([600., 600., 0.])
    output = rrf(f'G28\nG1 X{target[0]} Y{target[1]} Z{target[2]} F1200\nM400\nM114\n', tmp_path, firmware_simulator)
    (*position, counts), = POSITION.findall(output)
    np.testing.assert_allclose(np.array(position, float), target, atol=.05)
    counts = np.array(counts.split(), float)[:8]
    swivel = swivel_lengths(target) - swivel_lengths((0, 0, 0))
    pinhole_exits = np.array([reference(a, u, r, np.zeros(3))[1] for a, u, r in zip(ANCHORS, AXES, RADII)])
    pinhole = np.linalg.norm(pinhole_exits - target, axis=1) - np.linalg.norm(pinhole_exits, axis=1)
    steps_per_mm = 200 * 16 / (2 * np.pi * 49)  # J200, 16 microsteps, 1:1 gears, 49 mm drum
    assert np.max(abs(counts - steps_per_mm * swivel)) <= 1
    # The old fixed tangent points would be several motor steps off.
    assert np.max(abs(counts - steps_per_mm * pinhole)) > 5


@pytest.mark.parametrize('flex_mode', [0, 1])
def test_klipper_recovers_pose_from_rrf_motor_steps(tmp_path, firmware_simulator, klipper, flex_mode):
    """Send real, rounded RRF commands through the Klipper forward transform."""
    ffi, lib, wf, _, d = klipper
    target = np.array([300., -200., 100.])
    # Match the fixture's unloaded home reference and constant-radius drum.
    gcode = ('M666 K0 V0 T0:0:0:0:0:0:0:0\nG28\n'
             f'M666 F{flex_mode}\nG1 X300 Y-200 Z100 F1200\nM400\nM114\n')
    output = rrf(gcode, tmp_path, firmware_simulator)
    assert 'Error:' not in output
    (*_, counts), = POSITION.findall(output)
    steps = np.array(counts.split(), float)[:len(ANCHORS)]
    motor_mm = steps * (2 * np.pi * 49) / (200 * 16)
    lib.winch_flex_set_enabled(wf, flex_mode)
    try:
        pose = ffi.new('double[3]')
        assert lib.winch_forward_solve(wf, d(motor_mm), d([0, 0, 0]), 1e-3, 1e-3,
                                       3, 30, pose, ffi.NULL, ffi.NULL)
        # One motor step pays out 0.0962 mm on the COPacabana drum.
        np.testing.assert_allclose(list(pose), target, atol=.1, rtol=0)
    finally:
        lib.winch_flex_set_enabled(wf, 0)


MOVE = 'M666 F1\nG1 X300 Y-200 Z100 F1200\nM400\nM114\n'


def test_rrf_rejected_swivel_geometry_changes_nothing(tmp_path, firmware_simulator):
    zero_axes = 'M669 N8 A0:0:2000 V' + ':'.join(['0'] * 24)
    output = rrf(f'G28\n{zero_axes}\n{MOVE}', tmp_path, firmware_simulator)
    assert 'Swivel pulley A needs a nonzero V axis' in output
    plain = rrf(f'G28\n{MOVE}', tmp_path, firmware_simulator)
    assert POSITION.findall(output) == POSITION.findall(plain)
    # An array of the wrong length for a new anchor count must not change the count either.
    hp4 = rrf('M669 N5 R37:37:37:37\nM669 N5 P-1\nM500\n', tmp_path, firmware_simulator, 'config_hp4.g')
    assert 'expected 5' in hp4
    assert 'M669 K6 N4\n' in (tmp_path / 'sys/config-override.g').read_text()


@pytest.mark.parametrize('config', ['config_copacabana.g', 'config_hp4.g'])
def test_rrf_saved_parameters_reload(tmp_path, config, firmware_simulator):
    direct = rrf(f'G28\nM500\n{MOVE}', tmp_path, firmware_simulator, config)
    override = (tmp_path / 'sys/config-override.g').read_text()
    assert max(map(len, override.splitlines())) < 256
    # Reload the saved parameters over neutral geometry before the same move.
    scrambled = 'M669 A0:-2000:-100 B2000:1000:-100 C-2000:1000:-100 D0:0:3000'
    if 'copacabana' in config:
        scrambled += '\nM669 R' + ':'.join(['0'] * 8) + '\nM666 T' + ':'.join(['0'] * 8)
    reloaded = rrf(f'{scrambled}\nM98 P"config-override.g"\nG28\n{MOVE}', tmp_path, firmware_simulator, config)
    # GCodes3.cpp writes workplace offsets with %zu, which the host printf lacks.
    assert [l for l in reloaded.splitlines() if 'Error' in l and 'G10' not in l] == []
    # Same motor counts; the forward transform converges to .001 mm from its seed.
    reloaded, direct = POSITION.findall(reloaded), POSITION.findall(direct)
    assert [r[-1] for r in reloaded] == [r[-1] for r in direct] and len(direct) > 0
    assert np.allclose([list(map(float, r[:-1])) for r in reloaded], [list(map(float, r[:-1])) for r in direct], atol=.002)
