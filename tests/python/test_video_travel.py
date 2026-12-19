"""Small analytical fixtures for the HP5r Cycles close-up, independent of the take."""

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.video.cycles import travel


def test_rotor_keeps_wrap_count_and_reversal():
    # Rotor attitudes can change quaternion sign at any frame.
    angle = np.r_[np.arange(0.0, 14.0, 0.75), np.arange(13.0, 6.0, -0.75)]
    q = Rotation.from_euler("z", angle[:, None]).as_quat()
    q[::2] *= -1
    np.testing.assert_allclose(travel.integrate(Rotation.from_quat(q)), angle, atol=1e-12)


def test_horizontal_turns_are_tangent_and_consistent():
    axis = np.array([1.0, 0.0, 0.0])
    c = np.zeros(3)
    d = np.array([0.0, 0.0, -45.0])
    start = np.array([[0.0, -90.0, 7.25], [0.0, -20.0, 7.25]])
    end = np.array([[0.0, -20.0, -52.25], [0.0, -90.0, -52.25]])
    path, s, a = travel.route(start, end, c, d, axis, False)
    np.testing.assert_allclose(np.linalg.norm(a), 6.5)
    assert abs(a @ (path[2] - path[1])) < 1e-9
    assert np.all(np.diff(s) > 0) and s[2] == 0
    # Positive axle rotation carries the upper cord out through the eye.
    tangent = -np.cross(axis, a) / travel.R
    np.testing.assert_allclose(travel.unit(path[2] - path[1]), tangent, atol=1e-12)
    initial = travel.sample(s, path, np.array([-10.0]))
    later = travel.sample(s, path, np.array([-10.0 - travel.R]))
    np.testing.assert_allclose(later - initial, [-travel.R * tangent])


def test_lift_has_opposite_leg_velocities():
    axis = np.array([1.0, 0.0, 0.0])
    center = np.zeros(3)
    leg = np.array([[0.0, -6.5, 50.0], [0.0, -6.5, 11.0]])
    path, s, _ = travel.route(leg, leg[::-1] * [1, -1, 1], center, center, axis, True)
    p = np.array([-5.0, s[-2] - 6.0])
    motion = travel.sample(s, path, p + 2) - travel.sample(s, path, p)
    np.testing.assert_allclose(motion, [[0, 0, -2], [0, 0, 2]], atol=1e-10)
    np.testing.assert_allclose(np.linalg.norm(path[2:-2], axis=1), 6.5)
