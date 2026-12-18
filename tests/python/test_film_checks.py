import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from scripts.film_checks import check_box, check_bore, check_wheels, route, route_lift


def test_platform_in_its_own_frame():
    R = Rotation.from_euler("xy", [0.44, -0.8]).as_matrix()
    p = np.array([1.0, 2.0, 3.0])

    def test(a, b):
        check_box(p + R @ a, p + R @ b, p, R, [1, 0.6, 0.04], 0.01)

    test([1.03, 0, 0], [1.03, 0, 3])
    # Parallel to the face. The centerline clears but the cord does not.
    with pytest.raises(ValueError, match="platform"):
        test([-2, 0, 0.045], [2, 0, 0.045])
    with pytest.raises(ValueError, match="platform"):
        test([0, 0, 2], [0, 0, -1])


def test_ceramic_edge_and_missed_bore():
    def clearance(path):
        return check_bore(np.array([path], float), np.zeros(3), [0, 0, 1], 3.2, 1.38)

    assert clearance([[0, 0, -4], [0, 0, 4]]) > 0
    with pytest.raises(ValueError, match="misses"):
        clearance([[5, 0, -4], [5, 0, 4]])
    with pytest.raises(ValueError, match="contact"):
        clearance([[0, 0, -4], [0, 0, 0], [7, 0, 1]])


def test_route_preserves_ends_and_loads_lip():
    a = np.array([[[4, 0, 10], [3, 0, 5], [0, 0, 0]]], float)
    b = np.array([[[0, 0, 0], [0, 0, -2], [0, 0, -5]]], float)
    route(a, b, np.zeros(3), [0, 0, 1])
    np.testing.assert_allclose(a[0, -1], [0.89, 0, 0])
    np.testing.assert_allclose(a[0, -1], b[0, 0])
    np.testing.assert_allclose(a[0, 0], [4, 0, 10])
    np.testing.assert_allclose(b[0, -1], [0, 0, -5])


def test_lift_does_not_double_back():
    row = np.linspace([0, 0, 0], [0, 0, 1800], 25)[None]
    low, high = np.array([0, 0, 11]), np.array([0, 0, 1790])
    row[:, 1], row[:, -2] = high, low
    with pytest.raises(ValueError, match="14 mm"):
        route_lift(row[:, ::-1], low, high)
    route_lift(row, low, high)
    assert np.all(np.diff(row[0, :, 2]) > 0)
    # The dead end has no top guide, so restore the original mode sample.
    route_lift(row, low, None)
    assert row[0, -2, 2] == pytest.approx(1725)


def test_poses_on_different_clocks_fail():
    meta = dict(members=list(range(24)), names=["Wheel"] * 77 + ["Effector"])
    poses = np.zeros((2, 78, 7))
    poses[:, :, 3] = 1
    tip = np.zeros((2, 3))
    check_wheels(poses, tip, meta)
    tip[1, 0] = 0.0024
    with pytest.raises(ValueError, match="Off-axis"):
        check_wheels(poses, tip, meta)
