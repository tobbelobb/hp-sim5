"""Fixed physical vectors through autocal and the standalone forward solver."""
import json
from pathlib import Path
import subprocess

import numpy as np
import pytest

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
