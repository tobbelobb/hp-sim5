"""Corrected check of autocal/swivel_pulley.py (replaces the flawed brute-force minimum).

Why the brute force was wrong: with the wrap direction fixed (line arrives along +axis,
wraps with decreasing wheel angle), F(th) = R*(pi-th) + |P-exit(th)| has dF/dth = -R(1 + u.t) <= 0,
so F is monotone and its minimum is always the pinhole distance |P-entry| (span cutting through
the wheel). The physical length is the stationary (tangent) point, not the minimum.

This check verifies: (1) exit lies on the wheel, (2) free span direction equals the wrap travel
direction at the exit (tangent, correct sense), (3) the length equals arc + span, (4) envelope
gradient dL/dP == (P-exit)/|P-exit| by finite differences, (5) wrap angle in [0, 2pi].
"""
import sys
import numpy as np
sys.path.insert(0, "/home/torbjorn/repos/hp-sim5/autocal")
from swivel_pulley import swivel_length_and_exit

rng = np.random.default_rng(0)
worst = dict(tan=0.0, len=0.0, grad=0.0, onwheel=0.0)
bad_wrap = 0
n = 4000
for _ in range(n):
    R = rng.uniform(2.0, 20.0)
    a = rng.normal(size=3); a /= np.linalg.norm(a)
    entry = rng.normal(size=3) * 30.0
    P = entry + rng.normal(size=3) * rng.uniform(5, 150)
    v = P - entry; z = v @ a; ev = v - z * a; rho = np.linalg.norm(ev)
    if np.hypot(rho - R, z) <= R * 1.01:
        continue
    e = ev / rho; C = entry + R * e
    L, ex = swivel_length_and_exit(entry[None], a[None], np.array([R]), P[None])
    L = float(L[0, 0]); ex = ex[0, 0]
    r = ex - C
    worst["onwheel"] = max(worst["onwheel"], abs(np.linalg.norm(r) - R))
    th = np.arctan2(r @ a, r @ e)
    travel = np.sin(th) * e - np.cos(th) * a  # d/d(-th) of C+R(cos th e + sin th a), normalised
    u = (P - ex) / np.linalg.norm(P - ex)
    worst["tan"] = max(worst["tan"], 1 - u @ travel)
    wrap = np.pi - th
    if wrap < -1e-9 or wrap > 2 * np.pi + 1e-9:
        bad_wrap += 1
    wrap = wrap % (2 * np.pi)
    worst["len"] = max(worst["len"], abs(L - (R * wrap + np.linalg.norm(P - ex))))
    h = 1e-5; g = np.zeros(3)
    for k in range(3):
        dp = np.zeros(3); dp[k] = h
        g[k] = (swivel_length_and_exit(entry[None], a[None], np.array([R]), (P + dp)[None])[0][0, 0]
                - swivel_length_and_exit(entry[None], a[None], np.array([R]), (P - dp)[None])[0][0, 0]) / (2 * h)
    worst["grad"] = max(worst["grad"], np.linalg.norm(g - u))
print("worst:", worst, "bad_wrap:", bad_wrap)
ok = worst["tan"] < 1e-9 and worst["len"] < 1e-6 and worst["grad"] < 1e-5 and worst["onwheel"] < 1e-9 and bad_wrap == 0
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
