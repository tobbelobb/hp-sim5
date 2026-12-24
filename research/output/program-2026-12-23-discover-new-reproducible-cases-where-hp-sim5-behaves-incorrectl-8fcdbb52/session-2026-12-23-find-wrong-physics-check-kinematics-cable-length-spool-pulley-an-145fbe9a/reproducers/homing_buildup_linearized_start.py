"""Finding: hangprinter_homing.h (shared by RRF, Klipper and the dev solver) mis-models spool buildup.

hph_length() expands the buildup law  mm = a*T + b*T^2  (T = motor turns from the origin state,
config fields mm_per_turn / mm_per_turn2) around the homing start, but estimates the start's turn
offset linearly:  before = (start_length - origin_length) / a. The exact offset solves the quadratic.
The error grows with b*T0^2 and with the distance of the start pose from the origin.

Toy machine: the rigid point-mass harness of tests/python/test_homing_core.py, HP4 anchors and the
HP4 "with line layering" spool parameters (M666 R46.6045 Q0.6366 U2:2:2:4 O1, L20 H20) that the
simulator presets ship in RRF/run/vsd/sys/config_hp4_w_line_layers.g and the Klipper buildup cfg.
The truth uses the firmware's own smooth buildup law, so the firmware model is exact apart from
the linearised start offset. A copy of the header with the exact root (build/homing_exact) is the
control.

Run (repo root):  .venv/bin/python <this file>
Exit 1 if the stock header misses the nozzle by more than 0.5 mm (or fails) from any start pose.
"""
import ctypes, math, subprocess, sys, tempfile
from pathlib import Path
import numpy as np

REPO = Path('/home/torbjorn/repos/hp-sim5')
STOCK = REPO / 'RRF/ReprapFirmware/src/Movement/Kinematics'
EXACT = Path(__file__).resolve().parents[1] / 'build/homing_exact'
PROBE = r'''
#include "hangprinter_homing.h"
static struct hph_config c; static struct hph_state h;
int start(int n, const float line[][10], float weight, float lo, float hi, float reach) {
    memset(&c, 0, sizeof(c)); c.n = n; c.weight_N = weight; c.min_force = lo; c.max_force = hi; c.reach = reach;
    for (int i = 0; i < n; ++i) { memcpy(c.anchor[i], line[i], 3 * sizeof(float)); c.origin_length[i] = line[i][3];
        c.mm_per_turn[i] = line[i][4]; c.mm_per_turn2[i] = line[i][5]; c.stretch0[i] = line[i][6];
        c.stretch1[i] = line[i][7]; c.rotor_kg[i] = line[i][8]; c.hold_force[i] = line[i][9]; }
    hph_start(&h, &c); return h.error; }
int tick(const float turns[], unsigned passed, float force[], float pos[]) {
    int s = hph_tick(&h, turns, passed); memcpy(force, h.force, sizeof(h.force)); memcpy(pos, h.pos, sizeof(h.pos)); return s; }
int error(void) { return h.error; }
'''
RUNNING, DONE, FAILED = 0, 1, 2
WEIGHT_N, ROTOR_KG = 0.081 * 9.81 * 10, 0.06   # 10x the HP4 mover so the toy settles quickly; mass does not enter the bias

def load(header_dir):
    d = Path(tempfile.mkdtemp())
    (d / 'probe.c').write_text(PROBE)
    subprocess.run(['cc', '-std=c99', '-O2', '-shared', '-fPIC', '-I', str(header_dir), str(d / 'probe.c'),
                    '-o', str(d / 'probe.so'), '-lm'], check=True)
    lib = ctypes.CDLL(str(d / 'probe.so'))
    f = np.ctypeslib.ndpointer(dtype=np.float32, flags='C_CONTIGUOUS')
    lib.start.argtypes = [ctypes.c_int, f, *[ctypes.c_float] * 4]
    lib.tick.argtypes = [f, ctypes.c_uint, f, f]
    return lib

anchors = np.array([[0, -1900, -280], [1645.44826719, 950, -280], [-1645.44826719, 950, -280], [0, 0, 1900]], float)
R0, Q, U, O = 46.6045, 0.6366197723675814, np.array([2, 2, 2, 4.]), 1.0
a = 2 * math.pi * R0 / U                      # mm per motor turn (gearing 20:20), RRF HangprinterHoming.cpp
b = 0.25 * (-U * O * Q) * (a / R0) ** 2       # mm per turn^2, same file
L0 = np.linalg.norm(anchors, axis=1)

def turns_from_origin(L):                     # invert L - L0 = a T + b T^2 (firmware buildup law)
    x = L - L0
    return 2 * x / (a + np.sqrt(a * a + 4 * b * x))

def home(lib, start_at):
    table = np.c_[anchors, L0, a, b, np.zeros(4), np.zeros(4), np.full(4, ROTOR_KG), np.full(4, 5.)].astype(np.float32)
    assert lib.start(4, table, WEIGHT_N, 10., 100., 187.5) == 0
    at, speed, step = np.array(start_at, float), np.zeros(3), .001
    T0 = turns_from_origin(np.linalg.norm(at - anchors, axis=1))
    force, found = np.zeros(8, np.float32), np.zeros(3, np.float32)
    for _ in range(4000):
        turns = (turns_from_origin(np.linalg.norm(at - anchors, axis=1)) - T0).astype(np.float32)
        status = lib.tick(turns, 1, force, found)
        if status != RUNNING:
            return status, lib.error(), float(np.linalg.norm(found - at))
        for _ in range(20):
            dirs = (at - anchors) / np.linalg.norm(at - anchors, axis=1)[:, None]
            mass = WEIGHT_N / 9.81 * np.eye(3) + ROTOR_KG * dirs.T @ dirs
            pull = -dirs.T @ force[:4] - [0, 0, WEIGHT_N] - .004 * speed
            speed = speed + np.linalg.solve(mass, pull) * 1000 * step
            at = at + speed * step
            if at[2] < 0:
                at[2] = 0; speed[:] = 0
    return None, None, float('nan')

print(f"HP4 layered: a = {np.round(a, 3)} mm/turn, b = {np.round(b, 4)} mm/turn^2")
stock, exact = load(STOCK), load(EXACT) if EXACT.exists() else None
bad = False
for r in (200., 400., 600., 800.):
    start = (r * math.cos(1.0), r * math.sin(1.0), 0.)
    s = home(stock, start)
    line = f"start {r:5.0f} mm from origin: stock status={s[0]} err={s[1]} found-pos error {s[2]:8.3f} mm"
    if exact:
        e = home(exact, start)
        line += f" | exact-root control status={e[0]} error {e[2]:.4f} mm"
    print(line)
    bad |= s[0] != DONE or not (s[2] <= 0.5)
print("FAIL" if bad else "PASS")
sys.exit(1 if bad else 0)
