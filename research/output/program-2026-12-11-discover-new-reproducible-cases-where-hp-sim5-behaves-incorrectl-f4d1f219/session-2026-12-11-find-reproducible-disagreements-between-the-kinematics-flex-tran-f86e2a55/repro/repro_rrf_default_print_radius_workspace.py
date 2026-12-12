"""RRF rejects Klipper-reachable targets because HangprinterKinematics::LimitPosition always applies
the M669 P print radius (default 1500 mm), even with M564 S0. The stock HP configs never set P;
config_hangprinter.g even calls it "Printable radius (unused by Hangprinters for now)".

Oracle: cross-firmware parity of the accepted workspace for the same anchors and anchor mode
(shared hp_reachable test in both firmwares).
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import rrf, klipper_api

ffi, lib, d = klipper_api()
CASES = {
    'config_hp4.g': (np.array([[0, -1900, -280], [1645.44826719, 950, -280], [-1645.44826719, 950, -280], [0, 0, 1900.]]), 1),
    'config_cubecorners.g': (np.array([[c * sx, c * sy, z] for z in (1900, -280) for sx, sy in ((1, -1), (1, 1), (-1, 1), (-1, -1))
                                       for c in (1284.9,)]), 3),
}
fail = False
rng = np.random.default_rng(3)
for cfg, (anch, mode) in CASES.items():
    n = len(anch)
    wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
    lib.winch_flex_configure(wf, n, d(anch), d(np.zeros((n, 3))), 0., 0., 0., d([0] * n), d([100] * n), d([0] * n), 1, 0, 0,
                             ffi.new('int[]', [1] * n), ffi.new('int[]', [1] * n), 0., 0)
    lib.winch_flex_set_anchor_mode(wf, mode)
    pts = rng.uniform([-2000, -2000, -270], [2000, 2000, 1800], (200000, 3))
    reach = np.array([lib.winch_flex_is_reachable(wf, *p) for p in pts], bool)
    outside = reach & (np.hypot(pts[:, 0], pts[:, 1]) > 1500)
    # Probe RRF with a handful of Klipper-reachable targets beyond 1500 mm radius
    probe = pts[outside][:5]
    g = 'G28\nM564 S0\n' + ''.join(f'G1 X{p[0]:.1f} Y{p[1]:.1f} Z{p[2]:.1f} F6000\nM400\nM114\nG1 X0 Y0 Z0 F6000\n' for p in probe)
    out, recs, _ = rrf(g, cfg)
    errs = [l for l in out.splitlines() if 'rror' in l]
    print(f'{cfg}: {outside.sum() / reach.sum() * 100:.1f}% of the Klipper-reachable volume lies beyond the 1500 mm default radius')
    print(f'   first probe target {probe[0].round(1)} (r={np.hypot(*probe[0][:2]):.0f} mm): RRF says {errs[:1]}')
    fail |= any('outside machine limits' in e for e in errs)
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
