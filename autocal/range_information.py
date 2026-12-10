"""Range derivatives and pose-eliminated information shared by estimation and sweep design."""
from __future__ import annotations

from typing import Optional

import numpy as np

from autocal.range_model import consistency_residuals, with_sheave_friction
from autocal.swivel_pulley import home_line_lengths, line_geometry
from autocal.theoretical_ellipse import anchor_opt_vec_to_matrix, anchors_matrix_to_opt_vec

# Wide enough for the stretch of any realistic line, narrow enough to keep the offsets
# from trading against anchor moves when all poses lie on one surface.
HOME_OFFSET_PRIOR_SIGMA_MM = 5.0

_FD_STEP_MM = 0.5


def project_pose_orthogonal(direction: np.ndarray, measured: np.ndarray, columns: np.ndarray) -> np.ndarray:
    """Eliminate each point's d effector coordinates analytically from nuisance/geometric columns."""
    d = direction.shape[2]
    normal = np.einsum("pni,pnj->pij", direction, direction) + 1e-9 * np.eye(d)
    step = np.linalg.solve(normal, np.einsum("pni,pnq->piq", direction, columns))
    return (columns - np.einsum("pni,piq->pnq", direction, step)) * measured[:, :, None]


def range_columns(anchors, positions, measured, machine_type, num_offsets, *, swivel=None):
    """Fixed-pose anchor and home-offset derivatives, and their measured pose directions."""
    n, d = anchors.shape
    vec = anchors_matrix_to_opt_vec(anchors, machine_type)
    mapping = np.empty((n, d, vec.size))
    for k in range(vec.size):
        step = np.zeros(vec.size)
        step[k] = _FD_STEP_MM
        plus = anchor_opt_vec_to_matrix(vec + step, machine_type, n, d)
        minus = anchor_opt_vec_to_matrix(vec - step, machine_type, n, d)
        mapping[:, :, k] = (plus - minus) / (2 * _FD_STEP_MM)
    _, to_anchor = line_geometry(anchors, positions, swivel=swivel)
    _, home = line_geometry(anchors, np.zeros((1, d)), swivel=swivel)
    columns = np.einsum("pnd,ndk->pnk", to_anchor - home, mapping)
    if num_offsets:
        offsets = np.broadcast_to(-np.eye(n)[:, -num_offsets:], (*measured.shape, num_offsets))
        columns = np.concatenate([columns, offsets], axis=2)
    return columns * measured[:, :, None], -to_anchor * measured[:, :, None]


def geometric_jacobian(
    anchors: np.ndarray,
    positions: np.ndarray,
    measured: np.ndarray,
    machine_type: str,
    num_offsets: int,
    *,
    swivel: Optional[dict] = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Analytic pose-eliminated Jacobian of range residuals w.r.t. reduced anchors and home offsets."""
    n, d = anchors.shape
    if swivel is None:
        columns, direction = range_columns(anchors, positions, measured, machine_type, num_offsets)
        return project_pose_orthogonal(direction, measured, columns), direction

    anchor_vec = anchors_matrix_to_opt_vec(anchors, machine_type)
    _, dir_to_anchor = line_geometry(anchors, positions, swivel=swivel)
    direction = -dir_to_anchor * measured[:, :, None]
    j_anchor = np.empty((len(positions), n, anchor_vec.size))
    for k in range(anchor_vec.size):
        step = np.zeros(anchor_vec.size)
        step[k] = _FD_STEP_MM
        ap = anchor_opt_vec_to_matrix(anchor_vec + step, machine_type, n, d)
        am = anchor_opt_vec_to_matrix(anchor_vec - step, machine_type, n, d)
        dp = line_geometry(ap, positions, swivel=swivel)[0] - home_line_lengths(ap, swivel=swivel)[None, :]
        dm = line_geometry(am, positions, swivel=swivel)[0] - home_line_lengths(am, swivel=swivel)[None, :]
        j_anchor[:, :, k] = (dp - dm) * measured / (2 * _FD_STEP_MM)
    if num_offsets:
        j_off = np.broadcast_to(-np.eye(n)[:, -num_offsets:], (len(positions), n, num_offsets)) * measured[:, :, None]
        j_geom = np.concatenate([j_anchor, j_off], axis=2)
    else:
        j_geom = j_anchor
    return project_pose_orthogonal(direction, measured, j_geom), direction


def point_informations(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    positions: np.ndarray,
    *,
    machine_type: str,
    sigma_mm: float,
    swivel=None,
    include_home_offsets: bool = True,
) -> np.ndarray:
    """Information of each point, at known positions, about anchors and optional home offsets.

    Each point's d pose coordinates are eliminated analytically. NaN lengths are
    unmeasured lines. When `swivel` is provided, line directions match the
    fitted physical model.
    """
    anchors = np.asarray(anchors, dtype=float)
    n, d = anchors.shape
    measured = np.isfinite(lengths_mm)
    columns, direction = range_columns(anchors, positions, measured, machine_type,
                                       n - d if include_home_offsets else 0, swivel=swivel)
    jacobian = project_pose_orthogonal(direction, measured, columns)
    return np.einsum('pnk,pnl->pkl', jacobian, jacobian) / sigma_mm**2


def pose_information(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    *,
    machine_type: str,
    sigma_mm: float,
    positions: Optional[np.ndarray] = None,
    stretch=None,
    swivel=None,
) -> np.ndarray:
    """Information the given length changes carry about anchors and home offsets."""
    if positions is not None:
        return np.sum(point_informations(anchors, lengths_mm, positions, machine_type=machine_type, sigma_mm=sigma_mm), axis=0)
    jacobian = pose_jacobian(anchors, lengths_mm, machine_type=machine_type, stretch=stretch, swivel=swivel)
    return jacobian.T @ jacobian / sigma_mm ** 2


def pose_jacobian(anchors: np.ndarray, lengths_mm: np.ndarray, *, machine_type: str, stretch=None,
                  swivel=None) -> np.ndarray:
    """Consistency residuals (mm) per unit step of the anchor parameters and home offsets."""
    anchors = np.asarray(anchors, dtype=float)
    num_anchors, dimensions = anchors.shape
    num_offsets = num_anchors - dimensions
    anchor_vec = anchors_matrix_to_opt_vec(anchors, machine_type)

    def residuals(step: np.ndarray) -> np.ndarray:
        moved = anchor_opt_vec_to_matrix(anchor_vec + step[:anchor_vec.size], machine_type, num_anchors,
                                         dimensions)
        offsets = np.zeros(num_anchors)
        offsets[num_anchors - num_offsets:] = step[anchor_vec.size:anchor_vec.size + num_offsets]
        return consistency_residuals(moved, lengths_mm, offsets, stretch=stretch, swivel=swivel).ravel()

    size = anchor_vec.size + num_offsets
    jacobian = np.zeros((lengths_mm.size, size))
    for index in range(size):
        step = np.zeros(size)
        step[index] = _FD_STEP_MM
        jacobian[:, index] = (residuals(step) - residuals(-step)) / (2.0 * _FD_STEP_MM)
    return jacobian


def sheave_friction_jacobian(anchors: np.ndarray, lengths_mm: np.ndarray, *, stretch: dict, swivel=None,
                             step_n: float = 0.05) -> np.ndarray:
    """Consistency residuals (mm) per N of sheave friction `Delta`, as `pose_jacobian` columns."""
    delta = float(stretch.get("sheave_friction_n", 0.0))
    offsets = np.zeros(len(anchors))

    def residuals(value: float) -> np.ndarray:
        return consistency_residuals(anchors, lengths_mm, offsets, stretch=with_sheave_friction(stretch, value),
                                     swivel=swivel).ravel()

    return (residuals(delta + step_n) - residuals(delta - step_n)) / (2.0 * step_n)


def with_fixed_estimate_uncertainty(info: np.ndarray, coupling: np.ndarray, variance: float) -> np.ndarray:
    """Information about parameters fitted with one more parameter held at a separate estimate.

    `coupling` is that parameter's cross-information with the fitted ones and `variance` the
    variance of its estimate. Holding it there shifts the fit by `G = -info^-1 coupling` per
    unit error, so the covariance gains `G variance G^T`; by Woodbury, the information loses
    `coupling coupling^T / (1 / variance + coupling^T info^-1 coupling)`.
    """
    if not variance > 0.0:
        return info
    spread = float(coupling @ np.linalg.pinv(info) @ coupling)
    return info - np.outer(coupling, coupling) / (1.0 / variance + spread)
