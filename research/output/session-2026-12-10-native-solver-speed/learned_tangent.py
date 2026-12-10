"""Small energy-trained linear proposal for a frozen HP3 tangent. Run from repo root."""
import hashlib
import json

import numpy as np

from frozen_tangent import DT, SCENE, SWEEPS, alternating_gs, direct_active_set, fixture

RNG = np.random.default_rng(20261210)
N = 9


def system(mass, ea):
    j, inverse, compliance = fixture(mass, ea)
    matrix = DT**2 * j @ inverse @ j.T + np.diag(compliance)
    scale = np.sqrt(np.diag(matrix))
    return matrix, scale, matrix / np.outer(scale, scale), compliance, j, inverse


def train(cases):
    # Minimize mean y^T A y / 2 - r^T y with proposal y = P r.
    # This linear experiment uses no target tensions in the training loss.
    lhs = np.zeros((N*N, N*N))
    rhs = np.zeros((N,N))
    for mass, ea in cases:
        _, _, normalized, *_ = system(mass, ea)
        signals = RNG.normal(size=(N, 32))
        covariance = signals @ signals.T
        lhs += np.kron(normalized, covariance)
        rhs += covariance
    return np.linalg.solve(lhs, rhs.flatten()).reshape(N, N)


def iterate(matrix, rhs, direction, iterations):
    t = np.zeros_like(rhs)
    rejections = 0
    for _ in range(iterations):
        r = rhs - matrix @ t
        d = np.maximum(0, t + direction @ r) - t
        slope = r @ d
        if slope < 0:
            rejections += 1
            d = np.maximum(0, t + r) - t
            slope = r @ d
        curvature = d @ matrix @ d
        if curvature > 0:
            t += min(1., slope / curvature)*d
    return t, rejections


def test(mass, ea, nominal, mixture, samples=64):
    matrix, scale, normalized, compliance, j, inverse = system(mass, ea)
    cases = []
    for _ in range(samples):
        target = RNG.uniform(0, 15, size=N)
        target[RNG.random(N) < .3] = 0
        rhs = matrix @ target - np.where(target == 0, RNG.uniform(0, .0004, size=N), 0)
        direct, _ = direct_active_set(matrix, rhs)
        assert np.max(abs(direct - target)) < 1e-8
        runs = {"direct": (direct, 0), "pgs": (alternating_gs(matrix, rhs, np.zeros(N)), 0)}
        for label, direction in (("jacobi", np.eye(N)), ("learned_nominal", nominal), ("learned_mixture", mixture)):
            t, rejected = iterate(normalized, rhs/scale, direction, SWEEPS)
            runs[label] = (t/scale, rejected)
        cases.append({
            label: (float(np.max(abs(t - target))),
                    float(np.max(abs(t - np.maximum(0, (rhs - DT**2 * j @ inverse @ j.T @ t) / compliance)))),
                    rejected)
            for label, (t, rejected) in runs.items()
        })
    return {
        label: {"median_tension_error_N": float(np.median([case[label][0] for case in cases])),
                "max_tension_error_N": max(case[label][0] for case in cases),
                "max_force_law_error_N": max(case[label][1] for case in cases),
                "total_uphill_proposals": sum(case[label][2] for case in cases)}
        for label in cases[0]
    }


nominal_ea = np.ones(N)
nominal = train([(1, nominal_ea)])
mixed = [(10 ** RNG.uniform(-1, 1), 10 ** RNG.uniform(-1, 1, size=N)) for _ in range(24)]
mixture = train(mixed)
contrast = np.array([1, 1000, 1, 1000, 1, 1000, 1, 1000, 1])
print(json.dumps({
    "seed": 20261210, "updates": SWEEPS, "tests_per_case": 64,
    "scene_sha256": hashlib.sha256(SCENE.read_bytes()).hexdigest(),
    "nominal": test(1, nominal_ea, nominal, mixture),
    "stiffness_contrast": test(1, contrast, nominal, mixture),
    "light_mover_contrast": test(.01, contrast, nominal, mixture),
}, indent=2))
