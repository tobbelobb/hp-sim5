"""Reproduce the nine-row frictionless frozen HP3 tangent comparison. Run from repo root."""
import hashlib
import json
import re
from pathlib import Path

import numpy as np


SCENE = Path("public/usd_scenes/hp3.usda")
DT = 0.002
SPANS = ["AL", "AR", "BL", "BR", "CL", "CR", "D0", "D1", "D2"]
SWEEPS = 20


def fixture(mass_scale, rigidity_ratios):
    source = SCENE.read_text()
    blocks = dict(re.findall(r'def (?:Circle|Xform|CableJoint) "(\w+)"[^{}]*\{([^{}]*)\}', source))

    def vec(name):
        values = re.search(r'double3 xformOp:translate = \(([^)]+)\)', blocks[name])[1]
        return np.fromstring(values, sep=",")

    attachments = ["AttachAL", "AttachAR", "AttachBR"]
    masses = np.array([float(re.search(r'float physics:mass = (\S+)', blocks[name])[1])
                       for name in attachments]) * mass_scale
    points = np.array([vec(name) for name in attachments])
    centre = np.average(points, weights=masses, axis=0)
    inertia = np.zeros((3, 3))
    for arm, mass in zip(points - centre, masses):
        inertia += mass * (np.dot(arm, arm) * np.eye(3) - np.outer(arm, arm))
    inverse = np.zeros((6, 6))
    inverse[:3, :3] = np.eye(3) / masses.sum()
    inverse[3:, 3:] = np.linalg.inv(inertia)

    jacobian = []
    compliances = []
    for span, ratio in zip(SPANS, rigidity_ratios):
        anchor, attach = re.findall(r'physics:body[01] = <[^>]+/(\w+)>', blocks[f"Joint{span}_1"])
        spool = re.search(r'physics:body0 = <[^>]+/(\w+)>', blocks[f"Joint{span}_0"])[1]
        rigidity = float(re.search(r'cablePath:stiffnessPerUnitLength = (\S+)',
                                   blocks[f"CablePath{span}"])[1]) * ratio
        delta = vec(attach) - vec(anchor)
        direction = delta / np.linalg.norm(delta)
        jacobian.append(np.r_[direction, np.cross(vec(attach) - centre, direction)])
        # Fixed proximal span adds compliance but contributes no mover gradient.
        length = np.linalg.norm(vec(spool) - vec(anchor)) + np.linalg.norm(delta)
        compliances.append(length / rigidity)
    return np.array(jacobian), inverse, np.array(compliances)


def direct_active_set(matrix, rhs):
    """Primal feasible active-set solve of the convex, nonnegative dual QP."""
    tension = np.zeros_like(rhs)
    free = np.zeros(len(rhs), dtype=bool)
    factors = 0
    for _ in range(100):
        residual = matrix @ tension - rhs
        violated = (~free) & (residual < -1e-14)
        if not violated.any():
            return tension, factors
        free[np.argmin(np.where(violated, residual, np.inf))] = True
        while True:
            trial = np.zeros_like(tension)
            trial[free] = np.linalg.solve(matrix[np.ix_(free, free)], rhs[free])
            factors += 1
            invalid = free & (trial <= 0.0)
            if not invalid.any():
                tension = trial
                break
            step = np.min(tension[invalid] / (tension[invalid] - trial[invalid]))
            tension += step * (trial - tension)
            hit = invalid & (tension < 1e-10)
            free[hit] = False
            tension[hit] = 0.0
    raise RuntimeError("active set did not converge")


def alternating_gs(matrix, rhs, initial):
    tension = initial.copy()
    for i in range(SWEEPS):
        rows = range(len(rhs)) if i % 2 == 0 else reversed(range(len(rhs)))
        for row in rows:
            delta = (rhs[row] - matrix[row] @ tension) / matrix[row, row]
            tension[row] = max(0.0, tension[row] + delta)
    return tension


def projected_gradient(matrix, rhs, diagonal, momentum):
    scale = np.sqrt(np.diag(matrix)) if diagonal else np.ones_like(rhs)
    scaled = matrix / np.outer(scale, scale)
    low, high = np.linalg.eigvalsh(scaled)[[0, -1]]
    # These methods receive their exact spectral bounds for this tiny SPD problem.
    beta = (np.sqrt(high) - np.sqrt(low)) / (np.sqrt(high) + np.sqrt(low)) if momentum else 0
    step = (1 / high) if momentum else (2 / (low + high))
    x = np.zeros_like(rhs)
    y = x.copy()
    for _ in range(SWEEPS):
        new = np.maximum(0, y - step * (scaled @ y - rhs / scale))
        y = new + beta * (new - x)
        x = new
    return x / scale


def compare(mass_scale, rigidity_ratios, reversal):
    j, inverse, compliance = fixture(mass_scale, rigidity_ratios)
    operator = DT**2 * j @ inverse @ j.T + np.diag(compliance)
    target = np.array([8., 11., 9., 7., 8., 10., 4., 0., 0.])
    previous = target * 0.98
    if reversal:
        # Past exact solution now loads two slack lines and misses two taut ones.
        previous = previous[[7, 8, 2, 3, 4, 5, 6, 0, 1]]
    shortfall = np.where(target == 0., 0.00025, 0.)
    rhs = operator @ target - shortfall
    direct, factors = direct_active_set(operator, rhs)

    def errors(tension):
        displacement = -DT**2 * (inverse @ j.T @ tension)
        strain_extension = rhs + j @ displacement
        force_from_geometry = np.maximum(0., strain_extension / compliance)
        return dict(max_tension_error_N=float(np.max(abs(tension - target))),
                    max_constitutive_error_N=float(np.max(abs(tension - force_from_geometry))))

    direct_errors = errors(direct)
    assert min(direct) >= 0 and max(direct_errors.values()) < 2e-7
    return dict(mover_mass_scale=mass_scale, span_EA_multipliers=rigidity_ratios.tolist(),
                target_tensions_N=target.tolist(), previous_tensions_N=previous.tolist(),
                kappa=float(np.linalg.cond(operator)),
                scaled_kappa=float(np.linalg.cond(operator / np.sqrt(np.outer(np.diag(operator), np.diag(operator))))),
                active_set_factorizations=factors, active_set=direct_errors,
                pgs_cold=errors(alternating_gs(operator, rhs, np.zeros_like(target))),
                pgs_warm=errors(alternating_gs(operator, rhs, previous)),
                pg=errors(projected_gradient(operator, rhs, False, False)),
                pg_diagonal=errors(projected_gradient(operator, rhs, True, False)),
                pg_diagonal_momentum=errors(projected_gradient(operator, rhs, True, True)))


if __name__ == "__main__":
    ratios = np.array([1., 1000., 1., 1000., 1., 1000., 1., 1000., 1.])
    print(json.dumps(dict(scene=str(SCENE), scene_sha256=hashlib.sha256(SCENE.read_bytes()).hexdigest(),
                     numpy=np.__version__, dt_s=DT, sweeps=SWEEPS, spans=SPANS,
                     nominal=compare(1., np.ones(9), False),
                     stiffness_contrast=compare(1., ratios, False),
                     light_mover_reversal=compare(0.01, ratios, True)), indent=2))
