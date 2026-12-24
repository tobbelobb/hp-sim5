"""Randomized differential test: autocal/flex.py SpoolStack vs C spool_history.h (double/256 and RRF float/64)."""
import ctypes, sys, numpy as np
A = sys.argv[1]
sys.path.insert(0, "/home/torbjorn/repos/hp-sim5/autocal")
from flex import SpoolStack
libs = {}
for name in ("libspool.so", "libspool_rrf.so", "libspool_d64.so", "libspool_f256.so"):
    lib = ctypes.CDLL(f"{A}/build/{name}")
    lib.mk.restype = ctypes.c_void_p; lib.mk.argtypes = [ctypes.c_double]
    for f in ("commit_rest", "commit_enc"):
        getattr(lib, f).restype = ctypes.c_double; getattr(lib, f).argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double]
    for f in ("rest", "enc"):
        getattr(lib, f).restype = ctypes.c_double; getattr(lib, f).argtypes = [ctypes.c_void_p]
    lib.count.argtypes = [ctypes.c_void_p]
    libs[name] = lib
rng = np.random.default_rng(3)
worst = {k: 0.0 for k in libs}
for trial in range(60):
    rho0 = rng.uniform(0.97, 1.0)
    py = SpoolStack(rho0, max_coils=256)
    cs = {k: lib.mk(1 - rho0) for k, lib in libs.items()}
    x = 0.0
    nsteps = 600 if trial % 3 else 3000
    for step in range(nsteps):
        rho = rng.choice([rng.uniform(0.98, 1.0), round(rng.uniform(0.98, 1.0), 3)])
        if rng.random() < 0.5:
            x += rng.normal() * rng.choice([0.01, 1, 50])
            e_py = py.commit_rest(x, rho)
            for k, lib in libs.items():
                e_c = lib.commit_rest(cs[k], x, 1 - rho); worst[k] = max(worst[k], abs(e_c - e_py))
        else:
            target = py.length_mm + rng.normal() * rng.choice([0.01, 1, 50])
            py.move(target, rho)
            for k, lib in libs.items():
                r_c = lib.commit_enc(cs[k], target, 1 - rho); worst[k] = max(worst[k], abs(r_c - py.material_mm))
            x = py.material_mm
print("worst |C - Python| mm:", worst)
sys.exit(0 if worst["libspool.so"] < 1e-6 else 1)
