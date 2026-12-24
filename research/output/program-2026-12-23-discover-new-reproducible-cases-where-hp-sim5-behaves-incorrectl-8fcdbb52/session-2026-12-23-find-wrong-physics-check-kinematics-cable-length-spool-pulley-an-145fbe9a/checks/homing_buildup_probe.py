"""hangprinter_homing.h on the rigid toy machine of tests/python/test_homing_core.py, but with spool
buildup (mm_per_turn2 != 0) in the truth and the config. Reports the found-position error.
Truth: line length L = |pos - anchor|; motor turns from the origin state T satisfy
L - L0 = a T + b T^2 (the firmware buildup law expanded at the origin). Encoder reports T - T_start.
"""
import ctypes, math, subprocess, sys, tempfile
from pathlib import Path
import numpy as np
REPO = Path('/home/torbjorn/repos/hp-sim5')
sys.path.insert(0, str(REPO / 'tests/python'))
import test_homing_core as T  # reuse PROBE and constants

d = Path(tempfile.mkdtemp())
(d / 'probe.c').write_text(T.PROBE)
HEADER_DIR = sys.argv[1] if len(sys.argv) > 1 else str(T.HEADER)
print('header dir:', HEADER_DIR)
subprocess.run(['cc', '-std=c99', '-O2', '-shared', '-fPIC', '-I', HEADER_DIR, str(d / 'probe.c'), '-o', str(d / 'probe.so'), '-lm'], check=True)
core = ctypes.CDLL(str(d / 'probe.so'))
floats = np.ctypeslib.ndpointer(dtype=np.float32, flags='C_CONTIGUOUS')
core.start.argtypes = [ctypes.c_int, floats, *[ctypes.c_float] * 4]
core.tick.argtypes = [floats, ctypes.c_uint, floats, floats]
a = T.MM_PER_TURN

def home(lines, b, start_at, b_config=None):
    table = T.machine(lines)
    table[:, 5] = b if b_config is None else b_config
    assert core.start(len(table), table, T.WEIGHT_N, 3., 100., 200.) == 0
    anchors = table[:, :3].astype(float)
    L0 = np.linalg.norm(anchors, axis=1)
    def turns_from_origin(L):
        x = L - L0
        return x / a if b == 0 else (-a + np.sqrt(a * a + 4 * b * x)) / (2 * b)
    at, speed, step = np.array(start_at, float), np.zeros(3), .001
    T0 = turns_from_origin(np.linalg.norm(at - anchors, axis=1))
    force, found = np.zeros(8, np.float32), np.zeros(3, np.float32)
    for call in range(3000):
        turns = (turns_from_origin(np.linalg.norm(at - anchors, axis=1)) - T0).astype(np.float32)
        status = core.tick(turns, 1, force, found)
        if status != T.RUNNING:
            return status, float(np.linalg.norm(found - at)), found.copy(), at.copy()
        for _ in range(20):
            dirs = (at - anchors) / np.linalg.norm(at - anchors, axis=1)[:, None]
            mass = T.WEIGHT_N / 9.81 * np.eye(3) + T.ROTOR_KG * dirs.T @ dirs
            pull = -dirs.T @ force[:len(table)] - [0, 0, T.WEIGHT_N] - .004 * speed
            speed = speed + np.linalg.solve(mass, pull) * 1000 * step
            at = at + speed * step
            if at[2] < 0:
                at[2] = 0; speed[:] = 0
    return None, float('nan'), None, at

# HP4-like layered preset scale: a = 190 mm/turn here; b = k2/4 (a/R)^2 with k2=-U*O*Q.
R = a / (2 * math.pi)  # gearing 1, U 1
rows = []
for Q in [0.0, 0.007, 0.6366]:
    b = 0.25 * (-Q) * (a / R) ** 2
    for start_at in [(130., -90., 0.), (500., 300., 0.), (-700., 400., 0.)]:
        status, off, found, at = home(5, b, start_at)
        rows.append((Q, b, start_at, status, off))
        print(f"Q={Q:<7} b={b:+.4f} mm/turn^2 start={start_at} status={status} off_mm={off:.4f}")
bad = [r for r in rows if r[3] != T.DONE or r[4] > 0.5]
sys.exit(1 if bad else 0)
