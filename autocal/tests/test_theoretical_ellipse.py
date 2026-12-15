import numpy as np
import pytest

from autocal.sweep_types import MachineType
from autocal.theoretical_ellipse import (
    anchor_opt_vec_to_matrix,
    anchor_opt_vector_size,
    anchors_matrix_to_vec,
    anchors_matrix_to_opt_vec,
    anchors_vec_to_matrix,
    canonicalize_anchor_gauge,
    compute_constraint_circle_2d,
    compute_constraint_circle_3d,
    get_anchor_bounds,
    get_anchor_opt_bounds,
)


def test_compute_constraint_circle_2d_basic():
    anchors = np.array([[0, 0], [100, 0], [0, 100]], dtype=float)
    circle = compute_constraint_circle_2d(anchors, fixed_anchor_idx=1, fixed_length=50.0)

    assert np.allclose(circle.center, [100, 0])
    assert circle.radius == pytest.approx(50.0)
    assert np.allclose(circle.u, [1.0, 0.0])
    assert np.allclose(circle.v, [0.0, 1.0])


def test_compute_constraint_circle_3d_intersection():
    anchors = np.array(
        [
            [0, 0, 0],
            [100, 0, 0],
            [50, 50, 0],
            [50, 0, 50],
        ],
        dtype=float,
    )

    circle = compute_constraint_circle_3d(anchors, [0, 1], [60.0, 60.0])

    assert circle is not None
    assert np.allclose(circle.center, [50, 0, 0])
    assert circle.radius == pytest.approx(np.sqrt(60.0**2 - 50.0**2))
    assert np.allclose(circle.normal, [1.0, 0.0, 0.0])
    assert np.isclose(np.linalg.norm(circle.u), 1.0)
    assert np.isclose(np.linalg.norm(circle.v), 1.0)
    assert np.isclose(np.dot(circle.u, circle.v), 0.0, atol=1e-12)


def test_compute_constraint_circle_3d_no_intersection_returns_none():
    anchors = np.array([[0, 0, 0], [200, 0, 0], [0, 200, 0]], dtype=float)
    circle = compute_constraint_circle_3d(anchors, [0, 1], [50.0, 50.0])
    assert circle is None


def test_anchor_bounds_and_reshaping_helpers():
    lb, ub = get_anchor_bounds(MachineType.SLIDEPRINTER)
    assert lb.shape == (6,)
    assert ub.shape == (6,)
    assert np.all(lb < ub)

    vec = np.arange(6, dtype=float)
    mat = anchors_vec_to_matrix(vec, n_anchors=3, dims=2)
    assert mat.shape == (3, 2)
    assert np.allclose(anchors_matrix_to_vec(mat), vec)


def test_hangprinter_4_bounds_encode_requested_half_space():
    lb, ub = get_anchor_bounds(MachineType.HANGPRINTER_4)
    lb_mat = lb.reshape(4, 3)
    ub_mat = ub.reshape(4, 3)

    assert ub_mat[0, 2] < 0.0
    assert ub_mat[1, 2] < 0.0
    assert ub_mat[2, 2] < 0.0
    assert ub_mat[0, 1] < 0.0
    assert lb_mat[1, 0] > 0.0
    assert lb_mat[1, 1] > 0.0
    assert ub_mat[2, 0] < 0.0
    assert lb_mat[2, 1] > 0.0
    assert lb_mat[3, 2] > 0.0

    # Reduced layout: A.y, A.z, B.xyz, C.xyz, D.z.
    lb_opt, ub_opt = get_anchor_opt_bounds(MachineType.HANGPRINTER_4, 4, 3)
    assert lb_opt.shape == ub_opt.shape == (9,)
    assert ub_opt[0] < 0.0 and ub_opt[1] < 0.0
    assert lb_opt[2] > 0.0 and lb_opt[3] > 0.0 and ub_opt[4] < 0.0
    assert ub_opt[5] < 0.0 and lb_opt[6] > 0.0 and ub_opt[7] < 0.0
    assert lb_opt[8] > 0.0


def test_slideprinter_optimizer_helpers_drop_anchor_a_x_without_changing_geometry():
    anchors = np.array([[-400.0, 0.0], [400.0, 0.0], [0.0, 500.0]], dtype=float)

    opt_size = anchor_opt_vector_size(MachineType.SLIDEPRINTER, 3, 2)
    lb_opt, ub_opt = get_anchor_opt_bounds(MachineType.SLIDEPRINTER, 3, 2)
    assert opt_size == 5
    assert lb_opt.shape == (5,)
    assert ub_opt.shape == (5,)

    opt_vec = anchors_matrix_to_opt_vec(anchors, MachineType.SLIDEPRINTER)
    reduced = anchor_opt_vec_to_matrix(opt_vec, MachineType.SLIDEPRINTER, 3, 2)
    canonical = canonicalize_anchor_gauge(MachineType.SLIDEPRINTER, anchors)

    assert opt_vec.shape == (5,)
    assert reduced.shape == (3, 2)
    assert reduced[0, 0] == pytest.approx(0.0, abs=1e-12)
    assert np.allclose(reduced, canonical)
    assert np.allclose(np.linalg.norm(reduced, axis=1), np.linalg.norm(anchors, axis=1))
    assert np.isclose(np.linalg.norm(reduced[0] - reduced[1]), np.linalg.norm(anchors[0] - anchors[1]))
    assert np.isclose(np.linalg.norm(reduced[0] - reduced[2]), np.linalg.norm(anchors[0] - anchors[2]))
    assert np.isclose(np.linalg.norm(reduced[1] - reduced[2]), np.linalg.norm(anchors[1] - anchors[2]))


def test_hangprinter_4_optimizer_helpers_put_the_top_anchor_above_home_without_changing_geometry():
    """Each low anchor keeps its own height; only a rotation about home is removed."""
    anchors = np.array(
        [
            [0.0, -1900.0, -110.0],
            [1645.0, 950.0, -135.0],
            [-1645.0, 950.0, -120.0],
            [0.0, 0.0, 2050.0],
        ],
        dtype=float,
    )
    tilt = np.deg2rad(2.0)
    roll = np.array([[1.0, 0.0, 0.0], [0.0, np.cos(tilt), -np.sin(tilt)], [0.0, np.sin(tilt), np.cos(tilt)]])
    yaw = np.deg2rad(37.0)
    turn = np.array([[np.cos(yaw), -np.sin(yaw), 0.0], [np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]])
    rotated = anchors @ roll.T @ turn.T

    opt_size = anchor_opt_vector_size(MachineType.HANGPRINTER_4, 4, 3)
    opt_vec = anchors_matrix_to_opt_vec(rotated, MachineType.HANGPRINTER_4)
    reduced = anchor_opt_vec_to_matrix(opt_vec, MachineType.HANGPRINTER_4, 4, 3)

    assert opt_size == opt_vec.size == 9
    assert np.allclose(reduced, canonicalize_anchor_gauge(MachineType.HANGPRINTER_4, rotated))
    np.testing.assert_allclose(reduced, anchors, atol=1e-9)


def test_v3_keeps_four_anchor_geometry():
    from autocal.sweep_types import MachineConfig, MachineType
    v3 = MachineConfig.from_type(MachineType.HANGPRINTER_3)
    v4 = MachineConfig.from_type(MachineType.HANGPRINTER_4)
    assert v3.num_anchors == v4.num_anchors == 4
    assert v3.must_be_fixed_anchors == v4.must_be_fixed_anchors
    for v3_bound, v4_bound in zip(get_anchor_bounds(MachineType.HANGPRINTER_3),
                                 get_anchor_bounds(MachineType.HANGPRINTER_4)):
        np.testing.assert_array_equal(v3_bound, v4_bound)
