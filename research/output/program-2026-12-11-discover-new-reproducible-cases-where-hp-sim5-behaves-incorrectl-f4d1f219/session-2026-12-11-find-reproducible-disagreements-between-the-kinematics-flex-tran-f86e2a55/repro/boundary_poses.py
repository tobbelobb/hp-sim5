import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import klipper_api
anch = np.array(json.loads(sys.argv[1])); mode = int(sys.argv[2]); back = float(sys.argv[3]); k = int(sys.argv[4])
ffi, lib, d = klipper_api()
n = len(anch)
wf = ffi.gc(lib.winch_flex_alloc(), lib.winch_flex_free)
lib.winch_flex_configure(wf, n, d(anch), d(np.zeros((n,3))), 0., 0., 0., d([0]*n), d([100]*n), d([0]*n), 1, 0, 0, ffi.new('int[]',[1]*n), ffi.new('int[]',[1]*n), 0., 0)
lib.winch_flex_set_anchor_mode(wf, mode)
rng = np.random.default_rng(7)
out = []
for _ in range(k):
    u = rng.normal(size=3); u /= np.linalg.norm(u)
    lo, hi = 0., 5000.
    for _ in range(60):
        mid = (lo+hi)/2
        if lib.winch_flex_is_reachable(wf, *(mid*u)): lo = mid
        else: hi = mid
    out.append([round(float(c), 2) for c in (lo-back)*u])
print(json.dumps(out))
