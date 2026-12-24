"""Shared helpers: run the checked-in host RRF (RRF/build/rrf_simulator) and the production
headless world (Wasm solver) for one machine. Read-only use of the main checkout."""
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = Path('/home/torbjorn/repos/hp-sim5')
RRF_BIN = REPO / 'RRF/build/rrf_simulator'
SYS_DIR = REPO / 'RRF/run/vsd/sys'
sys.path.insert(0, str(REPO))
import machines  # noqa: E402

POSITION = re.compile(r'^X:([-\d.]+) Y:([-\d.]+) Z:([-\d.]+).* Count ([-\d ]+) Machine', re.M)


def rrf(gcode, config='config_hp4.g', config_text=None):
    """Run gcode on the RRF host simulator; return (stdout, [(xyz, counts)])."""
    with tempfile.TemporaryDirectory(prefix='rrf-') as tmp:
        vsd = Path(tmp)
        shutil.copytree(SYS_DIR, vsd / 'sys')
        if config_text is not None:
            (vsd / 'sys' / config).write_text(config_text)
        (vsd / 'gcodes').mkdir()
        (vsd / 'logs').mkdir()
        (vsd / 'gcodes/test.gcode').write_text(gcode + '\n')
        res = subprocess.run([str(RRF_BIN), '--vsd', str(vsd), '--gcode', 'gcodes/test.gcode',
                              '-c', f'sys/{config}', '--can-log', 'disable'],
                             capture_output=True, text=True, timeout=120)
        out = res.stdout + res.stderr
    recs = [(np.array(r[:3], float), np.array(r[3].split(), int)) for r in POSITION.findall(out)]
    return out, recs


def sim(scene, layering, steps, env=None):
    import os
    e = dict(os.environ, **(env or {}))
    res = subprocess.run(['node', str(HERE / 'sim_pose_from_steps.mjs'), scene, '1' if layering else '0',
                          json.dumps(steps)], capture_output=True, text=True, cwd=REPO, timeout=600, env=e)
    lines = [ln for ln in res.stdout.splitlines() if ln.startswith('{')]
    if not lines:
        raise RuntimeError(res.stderr[-2000:])
    return json.loads(lines[-1])
