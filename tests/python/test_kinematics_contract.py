"""Fixed physical vectors through autocal and the standalone forward solver."""
import json
from pathlib import Path
import subprocess
from textwrap import dedent

import numpy as np
import pytest

from autocal.flex import FlexModel, SpoolStack
from autocal.swivel_pulley import line_geometry, swivel_geometry_from_m669, swivel_length_and_exit

from .kinematics_reference import FIXTURES, MACHINE, POSES, plane_a_targets

ROOT = Path(__file__).resolve().parents[2]
ROUTES = json.loads((FIXTURES / "swivel_routes.json").read_text())
ANCHORS = np.subtract(MACHINE["entry_mm"], MACHINE["attachment_mm"])


@pytest.mark.parametrize("route", ROUTES, ids=[r["case"] for r in ROUTES])
def test_autocal_swivel_route(route):
    length, exit_point = swivel_length_and_exit(
        [route["entry_mm"]], [route["entry_axis"]], [route["radius_mm"]], route["attachment_mm"])
    swivel = swivel_geometry_from_m669({"V": route["entry_axis"], "R": route["radius_mm"]}, 1)
    point = np.array(route["attachment_mm"])
    # The routed-length Jacobian is the outgoing unit tangent even as the exit moves.
    eps = 1e-3
    offsets = eps * np.eye(3)
    lengths, directions = line_geometry(
        np.array([route["entry_mm"]]), np.vstack([point, point + offsets, point - offsets]), swivel)
    tangent = (point - route["exit_mm"]) / route["span_mm"]
    np.testing.assert_allclose(-directions[0, 0], tangent, atol=1e-9, rtol=0)
    gradient = (lengths[1:4, 0] - lengths[4:, 0]) / (2 * eps)
    np.testing.assert_allclose(gradient, tangent, atol=1e-8, rtol=0)
    np.testing.assert_allclose(exit_point[0], route["exit_mm"], atol=1e-8, rtol=0)
    assert length[0] == pytest.approx(route["span_mm"] + route["wrap_mm"], abs=1e-8, rel=0)


def test_autocal_pose_to_relative_payout():
    swivel = swivel_geometry_from_m669(
        {"V": MACHINE["entry_axis"], "R": MACHINE["pulley_radius_mm"]}, len(ANCHORS))
    xyz = np.array([[0, 0, 0], *[p["xyz_mm"] for p in POSES]])
    routed, _ = line_geometry(ANCHORS, xyz, swivel)
    np.testing.assert_allclose(routed[0], MACHINE["home_routed_mm"], atol=1e-8, rtol=0)
    np.testing.assert_allclose(routed[1:] - routed[0], [p["relative_payout_mm"] for p in POSES],
                               atol=1e-8, rtol=0)


@pytest.mark.parametrize("target", list(plane_a_targets()), ids=lambda t: t["pose"])
def test_autocal_against_plane_a_controller_targets(target):
    swivel = swivel_geometry_from_m669(
        {"V": MACHINE["entry_axis"], "R": MACHINE["pulley_radius_mm"]}, len(ANCHORS))
    routed, _ = line_geometry(ANCHORS, np.array([[0, 0, 0], target["xyz_mm"]]), swivel)
    np.testing.assert_allclose(routed[1] - routed[0], target["relative_payout_mm"], atol=.2, rtol=0)


@pytest.fixture(scope="module")
def forward_driver(tmp_path_factory):
    flex = ROOT / "flex-compensation-dev/hangprinter-flex-compensation"
    forward = ROOT / "forward-transform-dev/hangprinter-forward-transform"
    driver = tmp_path_factory.mktemp("forward") / "test_forward_driver"
    subprocess.run(["c++", "-std=c++20", "-I", flex, flex / "flex.cpp", flex / "flex_qp.cpp",
                    flex / "flex_tikhonov.cpp", forward / "test_forward_driver.cpp", "-o", driver],
                   check=True)
    return driver


@pytest.mark.parametrize("poses,atol_mm", [(POSES, .02), (list(plane_a_targets()), .2)],
                         ids=["analytic", "PlaneA-logged-targets"])
def test_dev_forward_pose_from_reference_payout(forward_driver, poses, atol_mm):
    # Driver fields after anchor count: flex, reduced reeving, Tikhonov, anchor mode
    # (3 = cube corners), flattening and strained storage. Input lines are axis mm.
    config = [len(ANCHORS), 0, 0, 0, 3, 0, 0, *ANCHORS.ravel(), *MACHINE["pulley_radius_mm"],
              *np.ravel(MACHINE["entry_axis"]), *MACHINE["home_direction_force_n"]]
    for pose in poses:
        row = [*config, *pose["relative_payout_mm"], 0, 0, 0]
        result = subprocess.run([forward_driver], input=" ".join(map(str, row)) + "\n",
                                check=True, capture_output=True, text=True, timeout=10)
        converged, x, y, z, *_ = map(float, result.stdout.split())
        assert converged == 1, pose
        np.testing.assert_allclose([x, y, z], pose["xyz_mm"], atol=atol_mm, rtol=0)


def test_forward_cli_freezes_contact_state_through_pose_queries(tmp_path):
    flex = ROOT / 'flex-compensation-dev/hangprinter-flex-compensation'
    forward = ROOT / 'forward-transform-dev/hangprinter-forward-transform'
    executable = tmp_path / 'quadratic'
    subprocess.run(['c++', '-std=c++20', '-DRUN_DATASET_CLI', '-I', flex, flex / 'flex.cpp',
                    flex / 'flex_qp.cpp', flex / 'flex_tikhonov.cpp',
                    forward / 'motorstepstocartesiantest_quadratic.cpp', '-o', executable], check=True)
    anchors = np.array([[100, 100, 100], [-100, -100, 100], [-100, 100, -100], [100, -100, -100]])
    pos = np.array([3., 1., -2.])
    length = np.linalg.norm(anchors - pos, axis=1)
    # One rope and one aligned carrying strand. At fixed 10 N distal pull,
    # four independently supplied signed drops act on the 400 mm guys.
    drop = np.array([.25, -.25, .1, -.2])
    extension = (10 * length + (10 + drop) * 400) / 1000
    degrees = np.rad2deg((length - np.linalg.norm(anchors, axis=1) - extension) / 30)
    query = ' '.join(map(str, [4, 1, *degrees, *anchors.ravel()]))
    cfg = ' '.join(map(str, ['CFG', 4, 0, 1000, 0, 1, 1, 200, 1, 0, 0, .001, .001, 100, 9.81,
                            *([30]*4), *([1]*8), *([10]*8), *([400]*4)]))
    suffix = ' B1 ' + ' '.join(f'0 1 {d} 2 1' for d in drop)
    for optional in ('', ' 1 1 1 1', ' 1 1 1 1 0'):
        result = subprocess.run([executable], input=cfg + optional + suffix + '\n' + query + '\n',
                                text=True, capture_output=True, check=True)
        status, *fields = result.stdout.split()
        assert status == 'ok'
        np.testing.assert_allclose(np.array(fields[:3], dtype=float), pos, atol=.001)
    malformed = subprocess.run([executable], input=cfg + ' B1 0 1\n', text=True, capture_output=True)
    assert malformed.returncode != 0


def test_standalone_storage_defaults_keep_legacy_model(tmp_path):
    flex = ROOT / 'flex-compensation-dev/hangprinter-flex-compensation'
    forward = ROOT / 'forward-transform-dev/hangprinter-forward-transform'
    executable = tmp_path / 'spool_defaults'
    source = dedent("""\
        #include <cassert>
        #include <sstream>
        #include "spool_snapshot.hpp"

        int main() {
            FlexConfig config;
            assert(config.spoolBuildupFactor == 0.043003F);
            assert(config.spoolFlattening == 0.0F && !config.strainedSpoolStorage);
            assert(config.initialStorageTension[0] == 0.0F);
            assert(config.structuralCompliance[0] == 0.0F);
            config.spoolBuildupFactor = 0.0F;
            config.homeTension[0] = 60.0F;
            assert(config.initialStorageTension[0] == 0.0F);
            std::istringstream payload("0 1 60 0 0 0 0");
            assert(parseSpoolPayload(payload, config, 1));
            assert(config.physicsState.active_flags & HP_PHYSICS_FLAG_SPOOL_HISTORY);
        }
    """)
    subprocess.run(['c++', '-std=c++20', '-I', flex, '-I', forward, '-x', 'c++', '-', '-o', executable],
                   input=source, text=True, check=True)
    subprocess.run([executable], check=True)


def test_spool_history_reference_contract_across_layers(tmp_path):
    flex = ROOT / 'flex-compensation-dev/hangprinter-flex-compensation'
    forward = ROOT / 'forward-transform-dev/hangprinter-forward-transform'
    quadratic = tmp_path / 'quadratic_s5'
    subprocess.run(['c++', '-std=c++20', '-DRUN_DATASET_CLI', '-I', flex, flex / 'flex.cpp',
                    flex / 'flex_qp.cpp', flex / 'flex_tikhonov.cpp',
                    forward / 'motorstepstocartesiantest_quadratic.cpp', '-o', quadratic], check=True)

    # Verify analytic spool_history.json reference vectors match Autocal SpoolStack (commit + read-only preview).
    payload = json.loads((FIXTURES / 'spool_history.json').read_text())
    for case in payload['cases']:
        p = case['params']
        model = FlexModel.from_m666({
            'S': p['ea_n'], 'U': [p['ma']], 'N': [p['lines_per_axis']],
            'R': [p['spool_radius_mm']], 'K': p['spool_flattening'],
            'V': p['strained_storage'], 'Z': [p['initial_storage_tension_n']],
            'T': [p['initial_storage_tension_n'] + 37.5],
        }, num_axes=1)
        rho0 = float(model.spool_rho(np.array([p['initial_storage_tension_n']]), axis=0)[0])
        assert 1.0 - float(model._arrays_for(1)['rho_init'][0]) == pytest.approx(case['expected_omr_init'], abs=1e-12)
        assert 1.0 - rho0 == pytest.approx(case['expected_omr_init'], abs=1e-12)
        st = SpoolStack(rho_init=rho0, max_coils=p['max_coils'])
        for step in case['steps']:
            rho_now = float(model.spool_rho(np.array([step['axis_force_n']]), axis=0)[0])
            snap = (st.length_mm, st.material_mm, [list(c) for c in st.coils])
            if step['mode'] == 'rest':
                p_enc = st.preview_enc(step['target_mm'], rho_now)
                assert (st.length_mm, st.material_mm, st.coils) == snap
                if step['commit']:
                    enc = st.commit_rest(step['target_mm'], rho_now)
                    assert enc == pytest.approx(step['expected_enc_mm'], abs=1e-11)
                    assert p_enc == pytest.approx(enc, abs=1e-14)
                else:
                    assert p_enc == pytest.approx(step['expected_enc_mm'], abs=1e-11)
            else:
                p_rest = st.preview_rest(step['target_mm'], rho_now)
                assert (st.length_mm, st.material_mm, st.coils) == snap
                if step['commit']:
                    st.move(step['target_mm'], rho_now)
                    assert st.material_mm == pytest.approx(p_rest, abs=1e-14)
                else:
                    assert p_rest == pytest.approx(step['expected_rest_mm'], abs=1e-11)
            if step['commit']:
                assert st.length_mm == pytest.approx(step['expected_enc_mm'], abs=1e-11)
                assert st.material_mm == pytest.approx(step['expected_rest_mm'], abs=1e-11)
            else:
                assert (st.length_mm, st.material_mm, st.coils) == snap
            assert len(st.coils) == step['expected_coil_count']

    # Verify combined B1 + S5 + S6 (distinct G5 home tension vs S6 initial storage tension) snapshot inversion on Fwd quadratic solver.
    anchors = np.array([[100, 100, 100], [-100, -100, 100], [-100, 100, -100], [100, -100, -100]])
    pos = np.array([3.0, 1.0, -2.0])
    length = np.linalg.norm(anchors - pos, axis=1)
    drop = np.array([0.25, -0.25, 0.1, -0.2])
    t_home = 35.0
    t_storage = 15.0
    t_eff = 10.0 + drop
    k_flat, ea, radius = 0.05, 1000.0, 30.0
    omr0 = (t_storage / ea + 0.05 * t_storage / 900.0) / (1.0 + t_storage / ea)
    rho0 = 1.0 - omr0
    origin_len = np.linalg.norm(anchors, axis=1)
    extension = (t_home * (origin_len + 400.0) - (10.0 * length + t_eff * 400.0)) / ea
    rest_rel = length - origin_len + extension
    enc_mm = np.zeros(4)
    pre_states = []
    for ax in range(4):
        st_pre = SpoolStack(rho_init=rho0, max_coils=64)
        st_pre.move(-40.0, 0.995)
        enc_mm[ax] = st_pre.preview_enc(
            float(rest_rel[ax]),
            float((1.0 - k_flat * t_eff[ax] / 900.0) / (1.0 + t_eff[ax] / ea)),
        )
        coils_str = ' '.join(f'{c[0]:.10f} {c[0] * (1.0 - c[1]):.10f}' for c in st_pre.coils)
        pre_states.append(
            f'{t_home} {st_pre.length_mm:.10f} {st_pre.material_mm:.10f} {omr0:.12g} {len(st_pre.coils)} {coils_str}'.strip()
        )
    degrees_pre = np.rad2deg(enc_mm / radius)
    cfg = ' '.join(map(str, ['CFG', 4, 0, ea, 0, 1, 1, 200, 1, 0, 0, 0.001, 0.001, 100, 9.81,
                            *([radius]*4), *([1]*8), *([10]*8), *([400]*4)]))
    suffix_pre = ' B1 ' + ' '.join(f'0 1 {d} 2 1' for d in drop) + f' S5 {k_flat} 1 ' + ' '.join(pre_states)
    query_pre = ' '.join(map(str, [4, 1, *degrees_pre, *anchors.ravel()]))
    result = subprocess.run([quadratic], input=cfg + suffix_pre + '\n' + query_pre + '\n',
                            text=True, capture_output=True, check=True)
    status, *fields = result.stdout.split()
    assert status == 'ok'
    np.testing.assert_allclose(np.array(fields[:3], dtype=float), pos, atol=0.005)
    # Conflating omr0 = omr(t_home=35) instead of omr(t_storage=15) shifts the recovered pose measurably.
    bad_omr0 = (t_home / ea + 0.05 * t_home / 900.0) / (1.0 + t_home / ea)
    bad_states = []
    for ax in range(4):
        st_pre = SpoolStack(rho_init=rho0, max_coils=64)
        st_pre.move(-40.0, 0.995)
        coils_str = ' '.join(f'{c[0]:.10f} {c[0] * (1.0 - c[1]):.10f}' for c in st_pre.coils)
        bad_states.append(
            f'{t_home} {st_pre.length_mm:.10f} {st_pre.material_mm:.10f} {bad_omr0:.12g} {len(st_pre.coils)} {coils_str}'.strip()
        )
    bad_sfx = ' B1 ' + ' '.join(f'0 1 {d} 2 1' for d in drop) + f' S5 {k_flat} 1 ' + ' '.join(bad_states)
    bad_res = subprocess.run([quadratic], input=cfg + bad_sfx + '\n' + query_pre + '\n',
                             text=True, capture_output=True, check=True)
    b_status, *b_fields = bad_res.stdout.split()
    assert b_status == 'ok'
    assert np.linalg.norm(np.array(b_fields[:3], dtype=float) - pos) > 0.05

    # Verify L3 structural compliance snapshot alongside B1 + S5 with nearly inextensible rope (EA = 1e6 N)
    # and flexible anchors (C_struct = 0.25 mm/N): L3 enters span extension/homeFlex, NEVER S4 drum strain!
    ea_stiff = 1_000_000.0
    c_struct = np.array([0.25, 0.20, 0.30, 0.15])
    omr0_stiff = (t_storage / ea_stiff + k_flat * t_storage / 900.0) / (1.0 + t_storage / ea_stiff)
    rho0_stiff = 1.0 - omr0_stiff
    ext_l3 = (
        t_home * ((origin_len + 400.0) / ea_stiff + c_struct)
        - ((10.0 * length + t_eff * 400.0) / ea_stiff + 10.0 * c_struct)
    )
    rest_l3 = length - origin_len + ext_l3
    enc_l3 = np.zeros(4)
    l3_states = []
    for ax in range(4):
        st_l3 = SpoolStack(rho_init=rho0_stiff, max_coils=64)
        st_l3.move(-120.0, float((1.0 - k_flat * 40.0 / 900.0) / (1.0 + 40.0 / ea_stiff)))
        enc_l3[ax] = st_l3.preview_enc(
            float(rest_l3[ax]),
            float((1.0 - k_flat * t_eff[ax] / 900.0) / (1.0 + t_eff[ax] / ea_stiff)),
        )
        coils_str = ' '.join(f'{c[0]:.10f} {c[0] * (1.0 - c[1]):.10f}' for c in st_l3.coils)
        l3_states.append(
            f'{t_home} {st_l3.length_mm:.10f} {st_l3.material_mm:.10f} {omr0_stiff:.12g} {len(st_l3.coils)} {coils_str}'.strip()
        )
    deg_l3 = np.rad2deg(enc_l3 / radius)
    cfg_stiff = ' '.join(map(str, ['CFG', 4, 0, ea_stiff, 0, 1, 1, 200, 1, 0, 0, 0.001, 0.001, 100, 9.81,
                                   *([radius]*4), *([1]*8), *([10]*8), *([400]*4)]))
    sfx_l3 = (
        ' B1 ' + ' '.join(f'0 1 {d} 2 1' for d in drop)
        + f' S5 {k_flat} 1 ' + ' '.join(l3_states)
        + ' L3 ' + ' '.join(map(str, c_struct))
    )
    q_l3 = ' '.join(map(str, [4, 1, *deg_l3, *anchors.ravel()]))
    res_l3 = subprocess.run([quadratic], input=cfg_stiff + sfx_l3 + '\n' + q_l3 + '\n',
                            text=True, capture_output=True, check=True)
    l3_status, *l3_fields = res_l3.stdout.split()
    assert l3_status == 'ok'
    np.testing.assert_allclose(np.array(l3_fields[:3], dtype=float), pos, atol=0.005)
    # Conflating C_struct into an effective lower EA (and setting L3=0) biases S4 drum strain and fails recovery!
    ea_conflated = float(np.mean((origin_len + 400.0) / ((origin_len + 400.0) / ea_stiff + c_struct)))
    cfg_conf = ' '.join(map(str, ['CFG', 4, 0, ea_conflated, 0, 1, 1, 200, 1, 0, 0, 0.001, 0.001, 100, 9.81,
                                  *([radius]*4), *([1]*8), *([10]*8), *([400]*4)]))
    sfx_conf = ' B1 ' + ' '.join(f'0 1 {d} 2 1' for d in drop) + f' S5 {k_flat} 1 ' + ' '.join(l3_states)
    res_conf = subprocess.run([quadratic], input=cfg_conf + sfx_conf + '\n' + q_l3 + '\n',
                              text=True, capture_output=True, check=True)
    c_status, *c_fields = res_conf.stdout.split()
    assert c_status == 'ok'
    assert np.linalg.norm(np.array(c_fields[:3], dtype=float) - pos) > 0.1
