"""Check hp_swivel_turn's documented Hessian (I - u u^T - k n n^T)/span of the swivel length vs finite differences."""
import ctypes, sys, numpy as np
A = sys.argv[1]
lib = ctypes.CDLL(A + "/build/libswivel.so")
D3 = ctypes.c_double * 3
lib.swivel_length.restype = ctypes.c_double
lib.swivel_turn.restype = ctypes.c_double
def L(entry, axis, r, p):
    ex = D3(); l = lib.swivel_length(D3(*entry), D3(*axis), ctypes.c_double(r), D3(*p), ex); return l, np.array(ex[:])
rng = np.random.default_rng(1); worst = 0; worst_case = None
for _ in range(500):
    r = rng.uniform(5, 30); a = rng.normal(size=3); a /= np.linalg.norm(a)
    entry = rng.normal(size=3) * 100; p = entry + rng.normal(size=3) * rng.uniform(100, 2000)
    v = p - entry; zz = v @ a; rho = np.linalg.norm(v - zz * a)
    if np.hypot(rho - r, zz) <= 1.01 * r:
        continue  # inside the wheel circle: no tangent, excluded by the header
    l, ex = L(entry, a, r, p)
    n = D3(); k = lib.swivel_turn(D3(*entry), D3(*a), ctypes.c_double(r), D3(*p), D3(*ex), n); n = np.array(n[:])
    span = np.linalg.norm(p - ex); u = (p - ex) / span
    H = (np.eye(3) - np.outer(u, u) - k * np.outer(n, n)) / span
    h = 1e-3; Hn = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            ei = np.eye(3)[i] * h; ej = np.eye(3)[j] * h
            Hn[i, j] = (L(entry, a, r, p + ei + ej)[0] - L(entry, a, r, p + ei - ej)[0] - L(entry, a, r, p - ei + ej)[0] + L(entry, a, r, p - ei - ej)[0]) / (4 * h * h)
    rel = np.linalg.norm(H - Hn) / np.linalg.norm(Hn)
    if rel > worst: worst, worst_case = rel, dict(r=r, span=span, k=k)
print("worst relative Hessian error", worst, worst_case)
sys.exit(0 if worst < 1e-2 else 1)  # FD noise ~5e-3 at 6 m spans
