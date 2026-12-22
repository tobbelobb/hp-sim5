"""Swivel pulley anchors in RRF and Klipper against an independent wrap reference.

COPacabana's anchors are swivel pulleys: the line enters each one along a fixed
axis, wraps the wheel and leaves from a tangent point that moves with the mover.
"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import pytest

from autocal.pose_fit import dataset_spool_corrections
from autocal.flex import FlexModel, SpoolStack
from autocal.spool_model import WinchSpoolModel

from .kinematics_reference import FIXTURES, MACHINE, POSES, plane_a_targets

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'flex-compensation-dev/hangprinter-flex-compensation'))
from test_swivel import reference  # noqa: E402

# COPacabana.xml entry points relative to PlaneA P0, and platform attachments (mm)
ATTACHMENTS = np.array(MACHINE["attachment_mm"])
ANCHORS = np.array(MACHINE["entry_mm"]) - ATTACHMENTS
AXES = np.array(MACHINE["entry_axis"])
RADII = np.array(MACHINE["pulley_radius_mm"])
HOME = np.array(MACHINE["home_direction_force_n"])
EA, GUY = MACHINE["line_ea_n"], MACHINE["guy_length_mm"]
MOTOR = json.loads((FIXTURES / "motor_cases.json").read_text())


def swivel_lengths(p):
    return np.array([reference(a, u, r, np.asarray(p, float))[0] for a, u, r in zip(ANCHORS, AXES, RADII)])


def test_firmware_copies_of_the_geometry_header_are_identical():
    dev = (ROOT / 'flex-compensation-dev/hangprinter-flex-compensation/swivel_pulley.h').read_bytes()
    assert (ROOT / 'RRF/ReprapFirmware/src/Movement/Kinematics/SwivelPulley.h').read_bytes() == dev
    assert (ROOT / 'klipper/klippy/chelper/swivel_pulley.h').read_bytes() == dev
    for header in ('sheave_route.h', 'spool_history.h', 'physics_state.h'):
        canonical = (ROOT / 'flex-compensation-dev/hangprinter-flex-compensation' / header).read_bytes()
        assert (ROOT / 'RRF/ReprapFirmware/src/Movement/Kinematics' / header).read_bytes() == canonical
        assert (ROOT / 'klipper/klippy/chelper' / header).read_bytes() == canonical
    homing = (ROOT / 'forward-transform-dev/hangprinter-forward-transform/hangprinter_homing.h').read_bytes()
    assert (ROOT / 'RRF/ReprapFirmware/src/Movement/Kinematics/hangprinter_homing.h').read_bytes() == homing
    assert (ROOT / 'klipper/klippy/chelper/hangprinter_homing.h').read_bytes() == homing


@pytest.fixture(scope='module')
def klipper_api():
    sys.path.insert(0, str(ROOT / 'klipper/klippy'))
    import chelper
    ffi, lib = chelper.get_ffi()
    def doubles(values):
        return ffi.new('double[]', np.asarray(values, dtype=float).ravel().tolist())

    return ffi, lib, doubles


@pytest.fixture(scope='module')
def klipper(klipper_api):
    ffi, lib, d = klipper_api
    wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    n = len(ANCHORS)
    lib.winch_flex_configure(wf, n, d(ANCHORS), d(ATTACHMENTS), 0., MACHINE["mover_mass_kg"], EA, d([50.] * n), d([700.] * n),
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


def rrf(code, tmp_path, firmware_simulator, config='config_copacabana.g', *, expect_error=False):
    tmp_path.mkdir(parents=True, exist_ok=True)
    if not (tmp_path / 'sys').exists():
        shutil.copytree(ROOT / 'RRF/run/vsd/sys', tmp_path / 'sys')
        (tmp_path / 'gcodes').mkdir(exist_ok=True)
        (tmp_path / 'logs').mkdir(exist_ok=True)
    if len(str(tmp_path)) > 75:
        with tempfile.TemporaryDirectory(prefix='rrf-') as vsd_dir:
            vsd = Path(vsd_dir)
            shutil.copytree(tmp_path / 'sys', vsd / 'sys')
            (vsd / 'gcodes').mkdir()
            (vsd / 'logs').mkdir()
            (vsd / 'gcodes/test.gcode').write_text(code + '\n')
            result = subprocess.run(
                [str(firmware_simulator), '--vsd', str(vsd), '--gcode',
                 'gcodes/test.gcode', '-c', f'sys/{config}', '--can-log', 'logs/test.csv'],
                capture_output=True, text=True, timeout=60,
            )
            override = vsd / 'sys/config-override.g'
            if override.exists():
                shutil.copy2(override, tmp_path / 'sys/config-override.g')
    else:
        (tmp_path / 'gcodes/test.gcode').write_text(code + '\n')
        result = subprocess.run(
            [str(firmware_simulator), '--vsd', str(tmp_path), '--gcode',
             'gcodes/test.gcode', '-c', f'sys/{config}', '--can-log', 'logs/test.csv'],
            capture_output=True, text=True, timeout=60,
        )
    assert result.returncode == int(expect_error), result.stdout + result.stderr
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


@pytest.mark.parametrize("case", MOTOR["cases"], ids=[c["name"] for c in MOTOR["cases"]])
def test_motor_commands_and_pose(tmp_path, firmware_simulator, klipper_api, case):
    elastic, reeved = case["elastic"], case["reeved"]
    flattening, strained, buildup = case["K"], case["V"], case["Q"]
    ffi, lib, d = klipper_api
    wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    n = len(ANCHORS)
    ma = np.array(MOTOR["reeved_mechanical_advantage"] if reeved else [1] * n)
    lines = np.array(MOTOR["reeved_parallel_lines"] if reeved else [1] * n)
    # Equal tension limits give an analytic oracle independent of either force solver.
    force = np.array(MOTOR["direction_force_n"])
    lib.winch_flex_configure(wf, n, d(ANCHORS), d(ATTACHMENTS), buildup, MACHINE["mover_mass_kg"], EA,
                             d(force), d(force), d([GUY] * n), 1, 0, 0,
                             ffi.new('int[]', ma.tolist()), ffi.new('int[]', lines.tolist()),
                             flattening, strained)
    lib.winch_flex_set_swivels(wf, d(RADII), d(AXES), d(HOME))
    storage_init = np.zeros(n) if case.get("zero_initial_storage") else HOME
    lib.winch_flex_set_initial_storage_tension(wf, d(storage_init))
    lib.winch_flex_set_anchor_mode(wf, 3)
    lib.winch_flex_set_enabled(wf, int(elastic))
    radius, steps_per_rev = MACHINE["drum_radius_mm"], MACHINE["motor_steps_per_revolution"]
    rotation_distance = 2 * np.pi * radius / ma
    drums = [WinchSpoolModel.from_firmware(base_radius=radius, buildup_factor=buildup,
             spool_to_motor_gearing_factor=1, mechanical_advantage=u, lines_per_spool=1) for u in ma]
    model = FlexModel.from_m666({"S": EA, "U": ma.tolist(), "N": lines.tolist(), "Y": GUY,
                                 "R": radius, "T": HOME.tolist(), "Z": storage_init.tolist(),
                                 "Q": buildup, "K": flattening, "V": strained}, num_axes=n)
    for i in range(n):
        lib.winch_flex_set_spool_params(wf, i, rotation_distance[i], steps_per_rev)
    steppers = [ffi.gc(lib.winch_stepper_alloc(wf, i), lib.free) for i in range(n)]

    poses = [sample["xyz_mm"] for sample in POSES]
    def axes(values):
        return ':'.join(map(str, values))

    gcode = (f'M666 K{flattening} V{strained} Q{buildup} Z{axes(storage_init)}\n'
             f'M666 U{axes(ma)} N{axes(lines)} I{axes(force)} X{axes(force)}\n'
             f'G28\nM666 F{int(elastic)}\n')
    # Raw moves do not count as reeling in the stretch, so let a normal move do that first.
    raw_moves = gcode + 'G1 X1 F1200\nG1 X0\n'
    for x, y, z in poses:
        gcode += f'G1 X{x} Y{y} Z{z} F1200\nM400\nM114\n'
    output = rrf(gcode, tmp_path, firmware_simulator)
    assert 'Error:' not in output
    records = POSITION.findall(output)
    assert len(records) == len(poses)
    home = np.array(MACHINE["home_routed_mm"])
    has_history = elastic and (flattening > 0 or strained != 0)
    oracle_stacks = [
        SpoolStack(rho_init=float(r)) for r in model.spool_rho_matrix(storage_init[None, :])[0]
    ]
    tq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
    prev_pose = [0.0, 0.0, 0.0]
    t_cur = 1.0
    step_mm = rotation_distance / steps_per_rev
    for sample, (*_, counts) in zip(POSES, records):
        target = sample["xyz_mm"]
        rest_payout = np.array(sample["relative_payout_mm"], dtype=float)
        routed = home + rest_payout
        rrf_steps = np.array(counts.split(), int)[:n]
        # Causal forward check from pre-move spool state before committing `target`.
        pose = ffi.new('double[3]')
        assert lib.winch_forward_solve(wf, d(rrf_steps * step_mm), d([0, 0, 0]),
                                       1e-3, 1e-3, 3, 30, pose, ffi.NULL, ffi.NULL)
        np.testing.assert_allclose(list(pose), target, atol=.1, rtol=0)

        rho_now = model.spool_rho_matrix(force[None, :])[0]
        if elastic:
            home_extension = HOME * (home * ma + GUY) / (EA * ma**2 * lines)
            extension = force * (routed * ma + GUY) / (EA * ma**2 * lines)
            rest_payout = rest_payout + home_extension - extension

        # Advance Klipper via trapq + winching timeline flush along straight segment prev_pose -> target.
        dx, dy, dz = [target[k] - prev_pose[k] for k in range(3)]
        seg_len = float(np.sqrt(dx * dx + dy * dy + dz * dz))
        dur = max(seg_len / 200.0, 0.05)
        if seg_len > 0.0:
            lib.trapq_append(tq, t_cur, 0.0, dur, 0.0,
                             prev_pose[0], prev_pose[1], prev_pose[2],
                             dx / seg_len, dy / seg_len, dz / seg_len,
                             200.0, 200.0, 0.0)
        t_cur += dur
        lib.winch_flex_prepare_flush(wf, tq, t_cur, 0.0)
        prev_pose = list(target)

        angles = (rrf_steps + np.array([[-.52], [.52]])) * (360 / steps_per_rev)
        decoded = np.array([[drum.theta_deg_to_linepos_mm(angle) for drum, angle in zip(drums, row)]
                            for row in angles])
        if elastic:
            forces = np.broadcast_to(force, decoded.shape)
            if has_history:
                material = home + np.array([
                    [oracle_stacks[ax].preview_rest(float(decoded[row_i, ax]), float(rho_now[ax]))
                     for ax in range(n)]
                    for row_i in range(decoded.shape[0])
                ])
                payout = np.array([
                    st.commit_rest(float(rp), float(rn))
                    for st, rp, rn in zip(oracle_stacks, rest_payout, rho_now)
                ])
            else:
                material = home + decoded
                payout = rest_payout
            bounds = model.corrected_distance_matrix(material, forces, home_distance_mm=home)
        else:
            payout = rest_payout
            bounds = home + decoded

        # Integrate the changing radius and express rotation in origin-equivalent mm.
        expected_motor = 2 * radius * payout / (radius + np.sqrt(radius**2 - buildup * ma * payout))
        klipper_motor = np.array([lib.itersolve_calc_position_from_coord(sk, *target) for sk in steppers])
        np.testing.assert_allclose(klipper_motor, expected_motor, atol=1e-6, rtol=0)
        # Half a step for rounding plus 0.02 step for firmware float arithmetic.
        np.testing.assert_allclose(rrf_steps, expected_motor / step_mm, atol=.52, rtol=0)
        np.testing.assert_allclose(rrf_steps, klipper_motor / step_mm, atol=.52, rtol=0)
        np.testing.assert_array_less(bounds[0], routed)
        np.testing.assert_array_less(routed, bounds[1])
        axes_mm = ' '.join(f'{axis}{mm:.8f}' for axis, mm in zip('XYZUVWAB', klipper_motor))
        raw_moves += f'G1 H2 {axes_mm} F1200\nM400\nM114\n'

    # Start a fresh firmware instance using only Klipper's motor coordinates.
    raw_output = rrf(raw_moves, tmp_path, firmware_simulator)
    assert 'Error:' not in raw_output
    raw_records = POSITION.findall(raw_output)
    assert len(raw_records) == len(poses)
    for target, (x, y, z, _) in zip(poses, raw_records):
        np.testing.assert_allclose(np.array([x, y, z], float), target, atol=.1, rtol=0)


def test_cross_layer_s5_s6_multi_reversal_trajectory(tmp_path, firmware_simulator, klipper_api):
    """Verify RRF, Klipper, Flex, and Autocal agree on varying-tension S5/S6 reversals and differ from instantaneous."""
    ffi, lib, d = klipper_api
    n = len(ANCHORS)
    flattening, strained = 0.05, 1
    ma, lines = [1] * n, [1] * n
    lower, upper = [10.0] * n, [120.0] * n
    radius = float(MACHINE["drum_radius_mm"])
    steps_per_rev = float(MACHINE["motor_steps_per_revolution"])
    rotation_dist = 2.0 * np.pi * radius
    step_mm = rotation_dist / steps_per_rev
    waypoints = [
        [350.0, -280.0, 120.0],
        [-320.0, 340.0, 260.0],
        [220.0, 180.0, 90.0],
        [-200.0, -220.0, 180.0],
        [0.0, 0.0, 0.0],
    ]

    # Deliberately choose S6 initial storage tensions != G5 home tensions across all 4 layers.
    STORAGE_INIT = np.array([0.0, 25.0, 0.0, 40.0, 15.0, 0.0, 10.0, 30.0])

    # 1. RRF execution via rrf_simulator (embedded float64 spool profile)
    rrf_dir = tmp_path / "rrf"
    gcode = (
        f"M666 K{flattening} V{strained} Q0 Z{':'.join(map(str, STORAGE_INIT))}\n"
        f"M666 I{':'.join(map(str, lower))} X{':'.join(map(str, upper))}\n"
        "G28\nM666 F1\n"
    )
    for x, y, z in waypoints:
        gcode += f"G1 X{x} Y{y} Z{z} F2400\nM400\nM114\n"
    rrf_out = rrf(gcode, rrf_dir, firmware_simulator)
    assert "Error:" not in rrf_out
    rrf_records = POSITION.findall(rrf_out)
    assert len(rrf_records) == len(waypoints)
    rrf_steps_seq = np.array([list(map(int, m[3].split()))[:n] for m in rrf_records], dtype=float)

    # 2. Klipper trapq timeline (match single-step waypoint progression as baseline + subdivided)
    wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    lib.winch_flex_configure(
        wf, n, d(ANCHORS), d(ATTACHMENTS), 0.0, MACHINE["mover_mass_kg"], EA,
        d(lower), d(upper), d([GUY] * n), 1, 0, 0,
        ffi.new("int[]", ma), ffi.new("int[]", lines), flattening, strained)
    lib.winch_flex_set_swivels(wf, d(RADII), d(AXES), d(HOME))
    lib.winch_flex_set_initial_storage_tension(wf, d(STORAGE_INIT))
    lib.winch_flex_set_anchor_mode(wf, 3)
    lib.winch_flex_set_enabled(wf, 1)
    for i in range(n):
        lib.winch_flex_set_spool_params(wf, i, rotation_dist, steps_per_rev)
    steppers = [ffi.gc(lib.winch_stepper_alloc(wf, i), lib.free) for i in range(n)]

    tq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
    prev = [0.0, 0.0, 0.0]
    t_cur = 1.0
    klipper_seq = []
    for target in waypoints:
        dx, dy, dz = [target[k] - prev[k] for k in range(3)]
        dist = float(np.sqrt(dx * dx + dy * dy + dz * dz))
        dur = dist / 200.0
        lib.trapq_append(tq, t_cur, 0.0, dur, 0.0,
                         prev[0], prev[1], prev[2],
                         dx / dist, dy / dist, dz / dist, 200.0, 200.0, 0.0)
        t_cur += dur
        lib.winch_flex_prepare_flush(wf, tq, t_cur, 0.0)
        klipper_seq.append([lib.itersolve_calc_position_from_coord(sk, *target) for sk in steppers])
        prev = target
    klipper_seq = np.array(klipper_seq, dtype=float)

    # 3. Flex C++ library compiled with exact COPacabana config (match RRF/Klipper S5/S6)
    flex_dir = ROOT / "flex-compensation-dev/hangprinter-flex-compensation"
    flex_exe = tmp_path / "flex_copa"
    flex_src = tmp_path / "flex_copa.cpp"
    flex_src.write_text(r'''
#include <iostream>
#include <iomanip>
#include "flex.hpp"
int main() {
    int n = 0; std::cin >> n;
    std::vector<std::array<float, 3>> anchors(n);
    FlexConfig c;
    std::cin >> c.moverWeightKg >> c.springKPerUnitLength >> c.spoolFlattening >> c.strainedSpoolStorage;
    for (int i = 0; i < n; ++i) std::cin >> anchors[i][0] >> anchors[i][1] >> anchors[i][2];
    for (int i = 0; i < n; ++i) std::cin >> c.attachments[i][0] >> c.attachments[i][1] >> c.attachments[i][2];
    for (int i = 0; i < n; ++i) std::cin >> c.pulleyRadii[i];
    for (int i = 0; i < n; ++i) std::cin >> c.swivelAxes[i][0] >> c.swivelAxes[i][1] >> c.swivelAxes[i][2];
    for (int i = 0; i < n; ++i) std::cin >> c.homeTension[i];
    for (int i = 0; i < n; ++i) std::cin >> c.initialStorageTension[i];
    for (int i = 0; i < n; ++i) std::cin >> c.minPlannedForce[i];
    for (int i = 0; i < n; ++i) std::cin >> c.maxPlannedForce[i];
    for (int i = 0; i < n; ++i) std::cin >> c.guyWireLengths[i];
    for (int i = 0; i < n; ++i) std::cin >> c.spoolRadii[i];
    c.mechanicalAdvantage.fill(1.0f); c.linesPerAxis.fill(1.0f); c.linesPerSpool.fill(1.0f);
    c.spoolBuildupFactor = 0.0f; c.useTikhonov = false; c.lambdaReg = 1e-3f;
    c.providedAnchors = n; c.stepsPerRevolution = 3200.0f;
    Flex f(anchors); f.ApplyConfig(c, n);
    hp_physics_state st = f.MakeHomePhysicsState();
    int k; std::cin >> k;
    float prev[3] = {0.0f, 0.0f, 0.0f};
    float forces[HANGPRINTER_MAX_ANCHORS]{};
    StaticForcesConfig sc{};
    sc.massKg = c.moverWeightKg; sc.lambda = c.lambdaReg;
    sc.Tmin = c.minPlannedForce.data(); sc.Tmax = c.maxPlannedForce.data();
    StaticForcesResult sr{forces, 0};
    std::cout << std::setprecision(10);
    for (int s = 0; s < k; ++s) {
        float p[3]; std::cin >> p[0] >> p[1] >> p[2];
        float dx = p[0] - prev[0], dy = p[1] - prev[1], dz = p[2] - prev[2];
        float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        int sub = dist > 0.0f ? (int)std::ceil(dist / 5.0f) : 1;
        if (sub < 1) sub = 1;
        ssize_t motors[HANGPRINTER_MAX_ANCHORS]{};
        LineTransformTraces trace{};
        for (int j = 1; j <= sub; ++j) {
            float alpha = (float)j / (float)sub;
            float pk[3] = {prev[0] + alpha * dx, prev[1] + alpha * dy, prev[2] + alpha * dz};
            f.AdvancePhysicsStateToPose(pk, st, false, motors, &trace);
            f.SolveStaticForcesQp(pk, sc, sr);
            std::cout << "SUB";
            for (int i = 0; i < n; ++i)
                std::cout << ' ' << st.spool[i].rest_mm << ' ' << forces[i];
            std::cout << '\n';
        }
        prev[0] = p[0]; prev[1] = p[1]; prev[2] = p[2];
        std::cout << "WAY";
        for (int i = 0; i < n; ++i)
            std::cout << ' ' << trace[i].requestedPayoutMm;
        std::cout << " " << sub << '\n';
    }
    return 0;
}
''')
    subprocess.run([
        "c++", "-O2", "-std=gnu++20", "-I", str(flex_dir),
        str(flex_dir / "flex.cpp"), str(flex_dir / "flex_qp.cpp"),
        str(flex_dir / "flex_tikhonov.cpp"), str(flex_src), "-o", str(flex_exe),
    ], check=True)
    flex_in = [
        str(n),
        f"{MACHINE['mover_mass_kg']} {EA} {flattening} {strained}",
        *[f"{a[0]} {a[1]} {a[2]}" for a in ANCHORS],
        *[f"{a[0]} {a[1]} {a[2]}" for a in ATTACHMENTS],
        " ".join(map(str, RADII)),
        *[f"{a[0]} {a[1]} {a[2]}" for a in AXES],
        " ".join(map(str, HOME)),
        " ".join(map(str, STORAGE_INIT)),
        " ".join(map(str, lower)),
        " ".join(map(str, upper)),
        " ".join([str(GUY)] * n),
        " ".join([str(radius)] * n),
        str(len(waypoints)),
        *[f"{p[0]} {p[1]} {p[2]}" for p in waypoints],
    ]
    flex_res = subprocess.run([str(flex_exe)], input="\n".join(flex_in) + "\n",
                              text=True, check=True, capture_output=True)
    flex_seq = []
    way_sub_counts = []
    sub_rows = []
    for ln in flex_res.stdout.splitlines():
        parts = ln.split()
        if parts[0] == "WAY":
            flex_seq.append([float(v) for v in parts[1:-1]])
            way_sub_counts.append(int(parts[-1]))
        elif parts[0] == "SUB":
            vals = [float(v) for v in parts[1:]]
            sub_rows.append((vals[0::2], vals[1::2]))
    flex_seq = np.array(flex_seq, dtype=float)

    # 4. Autocal SpoolStack replaying exact Flex sub-step rest targets and tensions
    model = FlexModel.from_m666(
        {"S": EA, "U": ma, "N": lines, "Y": GUY, "R": radius,
         "T": HOME.tolist(), "Z": STORAGE_INIT.tolist(),
         "K": flattening, "V": strained}, num_axes=n)
    autocal_stacks = [
        SpoolStack(rho_init=float(r), max_coils=64)
        for r in model.spool_rho_matrix(STORAGE_INIT[None, :])[0]
    ]
    autocal_seq = []
    sub_cursor = 0
    for count in way_sub_counts:
        for rest_sub, force_sub in sub_rows[sub_cursor:sub_cursor + count]:
            rho_sub = model.spool_rho_matrix(np.asarray(force_sub, float)[None, :])[0]
            for ax, st in enumerate(autocal_stacks):
                st.commit_rest(float(rest_sub[ax]), float(rho_sub[ax]))
        sub_cursor += count
        autocal_seq.append([st.length_mm for st in autocal_stacks])
    autocal_seq = np.array(autocal_seq, dtype=float)

    # With aligned 5 mm path segmentation, Klipper (double), Flex (float32), Autocal (float64), and RRF (float32, 64 coils) agree across all waypoints!
    np.testing.assert_allclose(autocal_seq, flex_seq, atol=1e-4, rtol=0)
    np.testing.assert_allclose(autocal_seq, klipper_seq, atol=0.015, rtol=0)
    np.testing.assert_allclose(klipper_seq, flex_seq, atol=0.015, rtol=0)
    np.testing.assert_allclose(rrf_steps_seq * step_mm, klipper_seq, atol=0.06, rtol=0)
    np.testing.assert_allclose(rrf_steps_seq * step_mm, flex_seq, atol=0.06, rtol=0)
    # Speculative direct query without winding history diverges significantly (> 0.05 mm) on reversals.
    wf_inst = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    lib.winch_flex_configure(
        wf_inst, n, d(ANCHORS), d(ATTACHMENTS), 0.0, MACHINE["mover_mass_kg"], EA,
        d(lower), d(upper), d([GUY] * n), 1, 0, 0,
        ffi.new("int[]", ma), ffi.new("int[]", lines), flattening, strained)
    lib.winch_flex_set_swivels(wf_inst, d(RADII), d(AXES), d(HOME))
    lib.winch_flex_set_initial_storage_tension(wf_inst, d(STORAGE_INIT))
    lib.winch_flex_set_enabled(wf_inst, 1)
    for i in range(n):
        lib.winch_flex_set_spool_params(wf_inst, i, rotation_dist, steps_per_rev)
    sk_inst = [ffi.gc(lib.winch_stepper_alloc(wf_inst, i), lib.free) for i in range(n)]
    direct_wp2 = np.array([lib.itersolve_calc_position_from_coord(sk, *waypoints[2]) for sk in sk_inst])
    assert np.max(np.abs(klipper_seq[2] - direct_wp2)) > 0.05

    # Verify conflating Z=HOME instead of distinct STORAGE_INIT shifts Klipper unwound command measurably!
    wf_conflated = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    lib.winch_flex_configure(
        wf_conflated, n, d(ANCHORS), d(ATTACHMENTS), 0.0, MACHINE["mover_mass_kg"], EA,
        d(lower), d(upper), d([GUY] * n), 1, 0, 0,
        ffi.new("int[]", ma), ffi.new("int[]", lines), flattening, strained)
    lib.winch_flex_set_swivels(wf_conflated, d(RADII), d(AXES), d(HOME))
    lib.winch_flex_set_initial_storage_tension(wf_conflated, d(HOME))
    lib.winch_flex_set_anchor_mode(wf_conflated, 3)
    lib.winch_flex_set_enabled(wf_conflated, 1)
    for i in range(n):
        lib.winch_flex_set_spool_params(wf_conflated, i, rotation_dist, steps_per_rev)
    sk_conflated = [ffi.gc(lib.winch_stepper_alloc(wf_conflated, i), lib.free) for i in range(n)]
    assert np.max(np.abs(klipper_seq[0] - np.array([lib.itersolve_calc_position_from_coord(sk, *waypoints[0]) for sk in sk_conflated]))) > 0.01


MOVE = 'M666 F1\nG1 X300 Y-200 Z100 F1200\nM400\nM114\n'
M666_READBACK = re.compile(r'^M666 A.*?^F\d B\d P\d$', re.M | re.S)


def test_rrf_rejected_swivel_geometry_changes_nothing(tmp_path, firmware_simulator):
    zero_axes = 'M669 N8 A0:0:2000 V' + ':'.join(['0'] * 24)
    output = rrf(f'G28\n{zero_axes}\n{MOVE}', tmp_path, firmware_simulator, expect_error=True)
    assert 'Swivel pulley A needs a nonzero V axis' in output
    plain = rrf(f'G28\n{MOVE}', tmp_path, firmware_simulator)
    assert POSITION.findall(output) == POSITION.findall(plain)
    # An array of the wrong length for a new anchor count must not change the count either.
    hp4 = rrf('M669 N5 R37:37:37:37\nM669 N5 P-1\nM500\n', tmp_path, firmware_simulator, 'config_hp4.g', expect_error=True)
    assert 'expected 5' in hp4
    assert 'M669 K6 N4\n' in (tmp_path / 'sys/config-override.g').read_text()
    # M666 likewise: an array of the wrong length, or a bad flex mode, changes nothing now or at the next M666.
    hp4_move = 'M666 W0.08\nG28\nG1 X100 Y100 Z100 F3000\nM400\nM114\nM666\n'
    plain = rrf(hp4_move, tmp_path / 'm666', firmware_simulator, 'config_hp4.g')
    for rejected in ('M666 R50:50', 'M666 U1:1', 'M666 J100:100:100', 'M666 E0:0:10', 'M666 R40:40:40:40 F3'):
        output = rrf(f'{rejected}\nM400\n{hp4_move}', tmp_path / 'm666', firmware_simulator, 'config_hp4.g',
                     expect_error=True)
        assert 'Wrong number of values' in output or 'Unknown flex algorithm' in output, rejected
        assert POSITION.findall(output) == POSITION.findall(plain), rejected
        assert M666_READBACK.findall(output) == M666_READBACK.findall(plain) != [], rejected


def test_rrf_failed_forward_transform_never_reports_motor_mm(tmp_path, firmware_simulator):
    # Paying out line A by 20 mm leaves the motors where the forward transform cannot find a pose.
    start = 'G28\nM564 S0\nG1 X100 Y100 Z100 F3000\nM400\nG91\nG1 H2 X{} F3000\nG90\nM400\nM114\n'
    small = rrf(start.format(1) + 'G91\nG1 Z0.1 F600\nG90\nM400\nM114\n', tmp_path, firmware_simulator, 'config_hp4.g')
    assert 'no longer homed' not in small and len(POSITION.findall(small)) == 2
    failed = rrf(start.format(20) + 'G91\nG1 Z0.1 F600\nG90\nM400\nM114\n', tmp_path, firmware_simulator, 'config_hp4.g',
                 expect_error=True)
    assert 'Motor positions do not correspond to a known position' in failed
    # The last known Cartesian position is reported, and the next Cartesian move waits for homing.
    (position,) = POSITION.findall(failed)
    assert np.allclose([float(v) for v in position[:3]], [100, 100, 100], atol=.02)
    assert 'insufficient axes homed' in failed
    rehomed = rrf(start.format(20) + 'G28\nG1 X10 F600\nM400\nM114\n', tmp_path, firmware_simulator, 'config_hp4.g')
    assert np.allclose([float(v) for v in POSITION.findall(rehomed)[-1][:3]], [10, 0, 0], atol=.001)


def test_rrf_applies_autocal_cube_corner_anchors(tmp_path, firmware_simulator):
    from autocal._autocal_common import _M669_REPLY_ANCHOR_RE, _m669_from_plan
    c = 1284.9
    fitted = np.array([[c, -c, 1900], [c, c, 1900], [-c, c, 1900], [-c, -c, 1900],
                       [c, -c, -280], [c, c, -280], [-c, c, -280], [-c, -c, -280]]) + np.arange(24).reshape(8, 3) / 10
    output = rrf(_m669_from_plan({'anchors': fitted, 'machine_type': 'cubecorners'}) + '\nM669\n', tmp_path,
                 firmware_simulator, 'config_cubecorners.g')
    readback = output[output.rindex('Kinematics is'):]
    applied = {m[1]: [float(v) for v in m.groups()[1:]] for m in _M669_REPLY_ANCHOR_RE.finditer(readback)}
    assert 'hangprinter' in readback.splitlines()[0] and list(applied) == list('ABCDIJLO')
    np.testing.assert_allclose(list(applied.values()), fitted, atol=.006)


@pytest.mark.parametrize('config', ['config_copacabana.g', 'config_hp4.g'])
def test_rrf_saved_parameters_reload(tmp_path, config, firmware_simulator):
    direct = rrf(f'G28\nM500\n{MOVE}', tmp_path, firmware_simulator, config)
    override = (tmp_path / 'sys/config-override.g').read_text()
    assert max(map(len, override.splitlines())) < 256
    # Reload the saved parameters over neutral geometry before the same move.
    scrambled = 'M669 A0:-2000:-100 B2000:1000:-100 C-2000:1000:-100 D0:0:3000'
    if 'copacabana' in config:
        scrambled += '\nM669 R' + ':'.join(['0'] * 8) + '\nM666 T' + ':'.join(['0'] * 8) + '\nM666 Z' + ':'.join(['0'] * 8)
    reloaded = rrf(f'{scrambled}\nM98 P"config-override.g"\nG28\n{MOVE}', tmp_path, firmware_simulator, config)
    assert 'Error:' not in reloaded
    assert 'M666 Z' in override
    # Same motor counts; the forward transform converges to .001 mm from its seed.
    reloaded, direct = POSITION.findall(reloaded), POSITION.findall(direct)
    assert [r[-1] for r in reloaded] == [r[-1] for r in direct] and len(direct) > 0
    assert np.allclose([list(map(float, r[:-1])) for r in reloaded], [list(map(float, r[:-1])) for r in direct], atol=.002)


def test_klipper_reference_payouts(klipper):
    ffi, lib, wf, arrays, d = klipper
    lib.winch_flex_set_enabled(wf, 0)
    home = arrays((0., 0., 0.))[0]
    np.testing.assert_allclose(home, MACHINE["home_routed_mm"], atol=1e-8, rtol=0)
    for sample in POSES:
        payout = sample["relative_payout_mm"]
        xyz = sample["xyz_mm"]
        np.testing.assert_allclose(arrays(xyz)[0] - home, payout, atol=1e-8, rtol=0)
        pose = ffi.new('double[3]')
        assert lib.winch_forward_solve(wf, d(payout), d([0, 0, 0]), 1e-3, 1e-3, 3, 30,
                                       pose, ffi.NULL, ffi.NULL)
        np.testing.assert_allclose(list(pose), xyz, atol=.001, rtol=0)


def test_reference_payouts_against_independent_wrap_solver():
    home = swivel_lengths([0, 0, 0])
    np.testing.assert_allclose(home, MACHINE["home_routed_mm"], atol=1e-8, rtol=0)
    for sample in POSES:
        np.testing.assert_allclose(swivel_lengths(sample["xyz_mm"]) - home, sample["relative_payout_mm"],
                                   atol=1e-8, rtol=0)


def test_klipper_against_plane_a_controller_targets(klipper):
    _, lib, wf, arrays, _ = klipper
    lib.winch_flex_set_enabled(wf, 0)
    home = arrays([0, 0, 0])[0]
    for target in plane_a_targets():
        np.testing.assert_allclose(arrays(target["xyz_mm"])[0] - home, target["relative_payout_mm"],
                                   atol=.2, rtol=0, err_msg=target["pose"])


def test_rrf_against_plane_a_controller_targets(tmp_path, firmware_simulator):
    targets = list(plane_a_targets())
    moves = ["M666 F0 Q0", "G28"]
    for target in targets:
        x, y, z = target["xyz_mm"]
        moves.extend([f"G1 X{x:.6f} Y{y:.6f} Z{z:.6f} F1200", "M400", "M114"])
    output = rrf("\n".join(moves), tmp_path, firmware_simulator)
    assert "Error:" not in output
    records = POSITION.findall(output)
    assert len(records) == len(targets)
    mm_per_step = 2 * np.pi * MACHINE["drum_radius_mm"] / MACHINE["motor_steps_per_revolution"]
    for target, (*_, counts) in zip(targets, records):
        payout = np.array(counts.split(), int)[:8] * mm_per_step
        np.testing.assert_allclose(payout, target["relative_payout_mm"], atol=.2 + .52 * mm_per_step,
                                   rtol=0, err_msg=target["pose"])


def test_autocal_drum_storage_replays_prewound_and_new_material():
    """Axis A of the drum-storage case starts prewound at its S6 initial storage tension (Z), independent of G5 home tension (T)."""
    case = next(c for c in MOTOR["cases"] if c["name"] == "drum-storage")
    radius = MACHINE["drum_radius_mm"]
    u = MOTOR["reeved_mechanical_advantage"][0]
    lines = MOTOR["reeved_parallel_lines"][0]
    current_force = MOTOR["direction_force_n"][0]
    storage_init = 25.0
    config = {"R": radius, "U": u, "N": lines, "S": EA, "T": HOME[0], "Z": storage_init,
              "K": case["K"], "V": case["V"], "Q": case["Q"]}
    model = FlexModel.from_m666(config, num_axes=1)
    mm_per_degree = 2 * np.pi * radius / (360 * u)
    payout = np.array([10., -10., 5.])
    dataset = {
        "num_anchors": 1,
        "config": {"mm_per_degree": [mm_per_degree], "m666_before_data_collection": config},
        "spool_trace": [{"session_id": "A", "read_count": 3, "read": [0, 1, 2],
                         "mm_per_degree": [mm_per_degree], "angles_deg": [(payout / mm_per_degree).tolist()],
                         "forces_n": [[current_force] * 3]}],
        "sweeps": [{"data_points": [{"spool_trace_session": "A", "spool_trace_reads": n}
                                    for n in (1, 2, 3)]}],
    }

    def material_per_mm(force):
        strand = force / (u * lines)
        return (1 - case["K"] * strand / radius**2) / (1 + case["V"] * strand / EA)

    prewound = 10 * material_per_mm(storage_init)
    current = material_per_mm(current_force)
    # Pay out 10 mm of the base, wind 20 fresh mm, then unwind 15 of that coil.
    material = payout + dataset_spool_corrections(dataset, model)[:, 0]
    np.testing.assert_allclose(material, [prewound, prewound - 20 * current, prewound - 5 * current],
                               atol=1e-10, rtol=0)
    assert abs(prewound - payout[0] * current) > 1e-6
    assert abs(prewound - 10 * material_per_mm(HOME[0])) > 1e-6

    # Without explicit Z, initial storage tension defaults to 0 N (rho_init=1.0) despite nonzero G5 T!
    config_default_z = {k: v for k, v in config.items() if k != "Z"}
    ds_default_z = {**dataset, "config": {**dataset["config"], "m666_before_data_collection": config_default_z}}
    model_default_z = FlexModel.from_m666(config_default_z, num_axes=1)
    material_default = payout + dataset_spool_corrections(ds_default_z, model_default_z)[:, 0]
    np.testing.assert_allclose(material_default, [10.0, 10.0 - 20 * current, 10.0 - 5 * current],
                               atol=1e-10, rtol=0)


def test_klipper_fixed_sheave_state_and_autocal_range_inverse(klipper_api):
    import csv

    ffi, lib, doubles = klipper_api
    n = len(ANCHORS)
    with (FIXTURES / "sheave_transmission.csv").open() as stream:
        for case in csv.DictReader(stream):
            # Two identical ropes per spool, with aligned carrying segments.
            N = 2
            carrying = int(case["carrying_before"])
            after = list(map(int, case["carrying_after"].split()))
            U = carrying + sum(after)
            force = N * float(case["rope_pull_n"])
            proximal = float(case["proximal_n"])
            delta = 1000 * float(case["torque_nm"]) / (float(case["bare_radius_mm"]) + float(case["half_width_mm"]))
            wheels = ffi.new("struct hp_sheave_contact[]", [
                (fraction * delta, ratio, flag) for fraction, ratio, flag in zip(
                    map(float, case["signed_fractions"].split()), map(float, case["grip_ratios"].split()), after)])
            routes = ffi.new("struct hp_sheave_route[]", [(carrying, len(after), wheels)] * n)
            wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
            lib.winch_flex_configure(wf, n, doubles(ANCHORS), doubles(ATTACHMENTS), 0., 0., EA,
                                     doubles([force]*n), doubles([force]*n), doubles([GUY]*n), 1, 0, 0,
                                     ffi.new("int[]", [U]*n), ffi.new("int[]", [N]*n), 0., 0)
            lib.winch_flex_set_enabled(wf, 1)
            distances, correction = ffi.new("double[]", n), ffi.new("double[]", n)
            assert lib.winch_flex_calc_sheave_arrays(wf, 0., 0., 0., routes, n, distances, correction)
            distance = np.array(list(distances))
            expected = -(distance * force / N + GUY * proximal) / (EA * U)
            np.testing.assert_allclose(list(correction), expected, atol=1e-10)
            model = FlexModel.from_m666({"S": EA, "U": U, "N": N, "Y": GUY}, num_axes=n)
            tension = np.full((1, n), force)
            geometric = model.corrected_distance_matrix(
                (distance + np.array(list(correction)))[None, :], tension,
                guy_excess_n=np.full_like(tension, proximal * N * U - force))
            np.testing.assert_allclose(geometric[0], distance, atol=1e-9)

            pose = [215., -137., 68.]
            assert lib.winch_flex_calc_sheave_arrays(wf, *pose, routes, n, distances, correction)
            payout = np.array(list(distances)) - distance + np.array(list(correction))
            out = ffi.new("double[3]")
            assert lib.winch_forward_solve_at_sheave_state(
                wf, doubles(payout), ffi.NULL, 1e-3, 1e-3, 3, 30, out, ffi.NULL, ffi.NULL, routes, n)
            np.testing.assert_allclose(list(out), pose, atol=1e-3)

            for x in (float("nan"), float("inf"), 1e308):
                assert not lib.winch_flex_calc_sheave_arrays(
                    wf, x, 0., 0., routes, n, distances, correction)


def test_klipper_sheave_wrappers_are_read_only(klipper_api):
    from kinematics.winch import WinchFlexHelper, WinchKinematics

    ffi, lib, doubles = klipper_api
    n = len(ANCHORS)
    # Use the real CFFI helpers with a configured machine and named stepper
    # positions, without starting Klippy's printer and MCU services.
    helper = WinchFlexHelper.__new__(WinchFlexHelper)
    helper.ffi_main, helper.ffi_lib, helper.num = ffi, lib, n
    helper.ptr = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    lib.winch_flex_configure(
        helper.ptr, n, doubles(ANCHORS), doubles(ATTACHMENTS), 0., 0., EA,
        doubles([20.] * n), doubles([20.] * n), doubles([GUY] * n), 1, 0, 0,
        ffi.new('int[]', [1] * n), ffi.new('int[]', [1] * n), 0., 0)
    lib.winch_flex_set_enabled(helper.ptr, 1)
    kin = WinchKinematics.__new__(WinchKinematics)
    kin.flex_helper = helper
    kin._halley_eta = kin._halley_tol = 1e-3
    kin._halley_hybrid_iters, kin._halley_max_iters = 3, 30
    kin._last_forward = None

    class Stepper:
        def __init__(self, index):
            self.name = f'winch_{index}'

        def get_name(self):
            return self.name

    kin.steppers = [Stepper(i) for i in range(n)]
    home, _ = helper.calc_arrays([0., 0., 0.])

    def motors(distances, corrections):
        payout = np.asarray(distances) - home + corrections
        return {s.get_name(): v for s, v in zip(kin.steppers, payout)}

    initial = [-90., 40., 12.]
    ordinary_motors = motors(*helper.calc_arrays(initial))
    cached = kin.calc_position(ordinary_motors)
    np.testing.assert_allclose(cached, initial, atol=1e-3, rtol=0.)
    pose = [215., -137., 68.]
    ordinary = helper.calc_arrays(pose)
    snapshots = [[(0, [(drop, 2., 1)]) if i % 2 == 0 else (0, [])
                  for i in range(n)] for drop in (1., -1.)]
    for routes in (snapshots[0], snapshots[1], snapshots[0]):
        distances, correction = helper.calc_arrays(pose, routes)
        drop = routes[0][1][0][0]
        np.testing.assert_allclose(distances, ordinary[0], rtol=0., atol=1e-10)
        expected_delta = np.where(np.arange(n) % 2 == 0, -drop * GUY / EA, 0.)
        np.testing.assert_allclose(np.asarray(correction) - ordinary[1], expected_delta, atol=1e-10)
        np.testing.assert_allclose(kin.calc_position(motors(distances, correction), routes),
                                   pose, atol=1e-3, rtol=0.)
        assert kin._last_forward is cached
        np.testing.assert_array_equal(helper.calc_arrays(pose), ordinary)

    with pytest.raises(ValueError, match='one sheave route per axis'):
        kin.calc_position(ordinary_motors, snapshots[0][:-1])
    invalid = [(0, [(1., 0.5, 1)]), *snapshots[0][1:]]
    with pytest.raises(ValueError, match='Invalid sheave state'):
        helper.calc_arrays(pose, invalid)
    assert kin.calc_position(ordinary_motors, invalid) == [None] * 3
    assert kin._last_forward is cached
    np.testing.assert_allclose(cached, initial, atol=1e-3, rtol=0.)
    np.testing.assert_allclose(kin.calc_position(ordinary_motors), initial, atol=1e-3, rtol=0.)


def test_cross_layer_l1_l3_s4_parity(tmp_path, firmware_simulator, klipper_api):
    """RRF (M666.1 C), Klipper (winch_structural_compliance), Flex, and Autocal agree on L1+L3+S4."""
    ffi, lib, d = klipper_api
    n = len(ANCHORS)
    ea_stiff = 1_000_000.0
    c_struct = np.array([0.15, 0.12, 0.18, 0.10, 0.20, 0.14, 0.16, 0.11])
    flattening, strained = 0.015, 1
    ma, lines = [1] * n, [1] * n
    force = np.array([100., 110., 120., 130., 140., 150., 160., 170.])
    storage_init = np.array([20., 25., 30., 35., 10., 15., 20., 25.])
    radius = float(MACHINE["drum_radius_mm"])
    steps_per_rev = float(MACHINE["motor_steps_per_revolution"])
    rotation_dist = 2.0 * np.pi * radius
    step_mm = rotation_dist / steps_per_rev
    target = np.array([250.0, -180.0, 140.0])

    # 1. RRF via M666 S1000000 + M666.1 C...
    gcode = (
        f"M666 S{ea_stiff} K{flattening} V{strained} Q0 Z{':'.join(map(str, storage_init))}\n"
        f"M666 I{':'.join(map(str, force))} X{':'.join(map(str, force))}\n"
        f"M666.1 C{':'.join(map(str, c_struct))}\n"
        "G28\nM666 F1\n"
        f"G1 X{target[0]} Y{target[1]} Z{target[2]} F2400\nM400\nM114\n"
    )
    rrf_out = rrf(gcode, tmp_path / "rrf_l3", firmware_simulator)
    assert "Error:" not in rrf_out
    rrf_rec = POSITION.findall(rrf_out)
    assert len(rrf_rec) == 1
    rrf_steps = np.array(list(map(int, rrf_rec[0][3].split()))[:n], dtype=float)

    # 2. Klipper via winch_flex_set_structural_compliance
    wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    lib.winch_flex_configure(
        wf, n, d(ANCHORS), d(ATTACHMENTS), 0.0, MACHINE["mover_mass_kg"], ea_stiff,
        d(force), d(force), d([GUY] * n), 1, 0, 0,
        ffi.new("int[]", ma), ffi.new("int[]", lines), flattening, strained)
    lib.winch_flex_set_swivels(wf, d(RADII), d(AXES), d(HOME))
    lib.winch_flex_set_initial_storage_tension(wf, d(storage_init))
    assert lib.winch_flex_set_structural_compliance(wf, d(c_struct)) == 1
    lib.winch_flex_set_anchor_mode(wf, 3)
    lib.winch_flex_set_enabled(wf, 1)
    for i in range(n):
        lib.winch_flex_set_spool_params(wf, i, rotation_dist, steps_per_rev)
    steppers = [ffi.gc(lib.winch_stepper_alloc(wf, i), lib.free) for i in range(n)]
    klipper_motor = np.array([lib.itersolve_calc_position_from_coord(sk, *target) for sk in steppers])

    # 3. Independent Autocal FlexModel + SpoolStack reference
    home_routed = swivel_lengths(np.zeros(3))
    target_routed = swivel_lengths(target)
    model = FlexModel.from_m666({
        "S": ea_stiff, "U": ma, "N": lines, "Y": [GUY] * n, "R": [radius] * n,
        "K": flattening, "V": strained, "T": list(HOME), "Z": list(storage_init),
        "structural_compliance": list(c_struct),
    }, num_axes=n)
    assert model is not None
    home_ext = np.array([model.home_flex_mm(float(home_routed[i]), axis=i) for i in range(n)])
    span_ext = force * np.array([float(model.total_span_compliance_mm_per_n(target_routed[i], axis=i)) for i in range(n)])
    rest_payout = (target_routed - home_routed) + (home_ext - span_ext)
    stacks = [SpoolStack(rho_init=float(r)) for r in model.spool_rho_matrix(storage_init[None, :])[0]]
    rho_now = model.spool_rho_matrix(force[None, :])[0]
    expected_motor = np.array([st.preview_enc(float(rest_payout[i]), float(rho_now[i])) for i, st in enumerate(stacks)])

    # 4. Flex C++ library via FlexConfig directly so spoolRadii=49 and ea=1e6 match COPacabana exactly.
    flex_dir = ROOT / "flex-compensation-dev/hangprinter-flex-compensation"
    probe_src = tmp_path / "flex_l3_probe.cpp"
    probe_src.write_text(r'''
#include <iostream>
#include <iomanip>
#include <vector>
#include "flex.hpp"
int main() {
    size_t n; std::cin >> n;
    std::vector<std::array<float, 3>> a(n);
    for (auto &row : a) for (auto &v : row) std::cin >> v;
    FlexConfig c;
    c.providedAnchors = n; c.flexEnabled = true; c.useTikhonov = false;
    c.spoolBuildupFactor = 0.0F;
    std::cin >> c.moverWeightKg >> c.springKPerUnitLength >> c.spoolFlattening >> c.strainedSpoolStorage;
    float radius; std::cin >> radius;
    c.spoolRadii.fill(radius); c.linesPerSpool.fill(1);
    c.mechanicalAdvantage.fill(1); c.linesPerAxis.fill(1);
    c.stepsPerRevolution = 200; c.spoolGearTeeth = 20; c.motorGearTeeth = 20;
    for (size_t i = 0; i < n; ++i) std::cin >> c.guyWireLengths[i];
    for (size_t i = 0; i < n; ++i) for (auto &v : c.attachments[i]) std::cin >> v;
    for (size_t i = 0; i < n; ++i) std::cin >> c.pulleyRadii[i];
    for (size_t i = 0; i < n; ++i) for (auto &v : c.swivelAxes[i]) std::cin >> v;
    for (size_t i = 0; i < n; ++i) std::cin >> c.minPlannedForce[i];
    for (size_t i = 0; i < n; ++i) std::cin >> c.maxPlannedForce[i];
    for (size_t i = 0; i < n; ++i) std::cin >> c.homeTension[i];
    for (size_t i = 0; i < n; ++i) std::cin >> c.initialStorageTension[i];
    for (size_t i = 0; i < n; ++i) std::cin >> c.structuralCompliance[i];
    float pos[3]; std::cin >> pos[0] >> pos[1] >> pos[2];
    Flex f(a); f.ApplyConfig(c, n);
    ssize_t motors[HANGPRINTER_MAX_ANCHORS]{};
    LineTransformTraces tr{};
    f.EvaluateMotorCommand(pos, motors, &tr);
    std::cout << std::setprecision(10);
    for (size_t i = 0; i < n; ++i) std::cout << tr[i].requestedPayoutMm << (i + 1 == n ? '\n' : ' ');
    return 0;
}
''')
    probe_bin = tmp_path / "flex_l3_probe"
    subprocess.run(
        ["c++", "-std=c++20", "-I", flex_dir, flex_dir / "flex.cpp", flex_dir / "flex_qp.cpp",
         flex_dir / "flex_tikhonov.cpp", probe_src, "-o", probe_bin],
        check=True,
    )
    inp = " ".join(map(str, [
        n, *ANCHORS.ravel(), MACHINE["mover_mass_kg"], ea_stiff, flattening, strained, radius,
        *([GUY] * n), *ATTACHMENTS.ravel(), *RADII, *AXES.ravel(),
        *force, *force, *HOME, *storage_init, *c_struct, *target,
    ])) + "\n"
    flex_motor = np.array(list(map(float, subprocess.run([probe_bin], input=inp, text=True, capture_output=True, check=True).stdout.split())))

    np.testing.assert_allclose(klipper_motor, expected_motor, atol=1e-6, rtol=0)
    np.testing.assert_allclose(flex_motor, expected_motor, atol=1e-3, rtol=0)
    np.testing.assert_allclose(rrf_steps, expected_motor / step_mm, atol=0.52, rtol=0)
    # Cross-firmware reconstruction: feed Klipper's motor coordinates to RRF H2 and recover target XYZ within 0.1 mm.
    axes_mm = " ".join(f"{ax}{mm:.8f}" for ax, mm in zip("XYZUVWAB", klipper_motor))
    raw_gcode = (
        f"M666 S{ea_stiff} K{flattening} V{strained} Q0 Z{':'.join(map(str, storage_init))}\n"
        f"M666 I{':'.join(map(str, force))} X{':'.join(map(str, force))}\n"
        f"M666.1 C{':'.join(map(str, c_struct))}\n"
        "G28\nM666 F1\n"
        # Raw moves do not count as reeling in the stretch, so let a normal move do that first.
        "G1 X1 F1200\nG1 X0\n"
        f"G1 H2 {axes_mm} F1200\nM400\nM114\n"
    )
    raw_out = rrf(raw_gcode, tmp_path / "rrf_l3_raw", firmware_simulator)
    assert "Error:" not in raw_out
    raw_rec = POSITION.findall(raw_out)
    assert len(raw_rec) == 1
    np.testing.assert_allclose(np.array(raw_rec[0][:3], float), target, atol=0.1, rtol=0)
