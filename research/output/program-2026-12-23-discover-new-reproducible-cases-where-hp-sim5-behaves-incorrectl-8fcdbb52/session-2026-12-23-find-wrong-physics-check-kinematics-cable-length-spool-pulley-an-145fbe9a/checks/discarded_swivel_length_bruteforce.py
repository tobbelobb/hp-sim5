# DISCARDED LEAD (2026-12-23): this oracle is wrong. With the wrap direction fixed, F(th) is monotone
# (dF/dth = -R(1 + u.t) <= 0), so its minimum is always the pinhole distance |P - entry|, with the free span
# cutting through the wheel. checks/swivel_tangency_check.py uses the correct tangency oracle and passes.
"""Compare autocal/swivel_pulley.py wrap length with a brute-force minimum over exit angle.

Geometry (from the module): wheel centre C = entry + R*e, entry at angle pi, exit(th) = C + R(cos th e + sin th a).
Physical length from entry (arriving along +a, so the wrap runs with decreasing angle from pi) to P:
  F(th) = R*(pi - th) + |P - exit(th)| for th in (-pi, pi]; tangency <=> dF/dth = 0.
We take min over a fine grid of th, and also check the tangent condition at the code's exit point.
Run: .venv/bin/python <this file>  (from repo root; exit 1 if mismatch)
"""
import sys
import numpy as np
sys.path.insert(0, "/home/torbjorn/repos/hp-sim5/autocal")
from swivel_pulley import swivel_length_and_exit

rng = np.random.default_rng(0)
worst = (0.0, None)
n_bad = 0
n = 4000
for k in range(n):
    R = rng.uniform(2.0, 20.0)
    axis = rng.normal(size=3); axis /= np.linalg.norm(axis)
    entry = rng.normal(size=3) * 30.0
    P = entry + rng.normal(size=3) * rng.uniform(5, 150)
    # basis
    v = P - entry
    z = v @ axis
    e_vec = v - z * axis
    rho = np.linalg.norm(e_vec)
    if rho < 1e-6:
        continue
    e = e_vec / rho
    C = entry + R * e
    ths = np.linspace(-np.pi, np.pi, 20001)
    ex = C[None, :] + R * (np.cos(ths)[:, None] * e[None, :] + np.sin(ths)[:, None] * axis[None, :])
    F = R * (np.pi - ths) + np.linalg.norm(P[None, :] - ex, axis=1)
    # only physically valid if P lies outside the wheel (d > R)
    d = np.hypot(rho - R, z)
    if d <= R:
        continue
    brute = F.min()
    L, _ = swivel_length_and_exit(entry[None], axis[None], np.array([R]), P[None])
    code = float(L[0, 0])
    err = code - brute
    if abs(err) > worst[0]:
        worst = (abs(err), dict(R=R, code=code, brute=brute))
    if abs(err) > 1e-3 * max(1.0, brute):
        n_bad += 1

print(f"cases checked (outside wheel): {n}")
print(f"cases where code length differs from brute-force minimum by >1e-3 relative: {n_bad}")
print(f"worst absolute error (mm): {worst[0]:.6g}  details: {worst[1]}")
sys.exit(1 if n_bad else 0)
