"""Shared helpers: RRF host simulator runs and Klipper chelper access.

Firmware sources/binaries are read from the checkout that has the submodules
initialised (same pinned commits as this branch). Override with HP_SIM5_FW_ROOT.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
FW_ROOT = Path(os.environ.get('HP_SIM5_FW_ROOT', REPO))
if not (FW_ROOT / 'klipper/klippy/chelper').exists():
    FW_ROOT = Path('/home/torbjorn/repos/hp-sim5')
RRF_BIN = FW_ROOT / 'RRF/build/rrf_simulator'
SYS_DIR = FW_ROOT / 'RRF/run/vsd/sys'

POSITION = re.compile(r'^X:([-\d.]+) Y:([-\d.]+) Z:([-\d.]+).* Count ([-\d ]+) Machine', re.M)


def rrf(gcode, config='config_hp4.g', extra_files=None):
    """Run gcode on the RRF host simulator; return (stdout, [(xyz, counts)])."""
    with tempfile.TemporaryDirectory(prefix='rrf-') as tmp:
        vsd = Path(tmp)
        shutil.copytree(SYS_DIR, vsd / 'sys')
        (vsd / 'gcodes').mkdir()
        (vsd / 'logs').mkdir()
        for name, text in (extra_files or {}).items():
            (vsd / name).write_text(text)
        (vsd / 'gcodes/test.gcode').write_text(gcode + '\n')
        res = subprocess.run([str(RRF_BIN), '--vsd', str(vsd), '--gcode', 'gcodes/test.gcode',
                              '-c', f'sys/{config}', '--can-log', 'disable'],
                             capture_output=True, text=True, timeout=120)
        out = res.stdout + res.stderr
        override = vsd / 'sys/config-override.g'
        override_text = override.read_text() if override.exists() else None
    recs = [(np.array(r[:3], float), np.array(r[3].split(), int)) for r in POSITION.findall(out)]
    return out, recs, override_text


def klipper_api():
    sys.path.insert(0, str(FW_ROOT / 'klipper/klippy'))
    import chelper
    ffi, lib = chelper.get_ffi()

    def d(values):
        return ffi.new('double[]', np.asarray(values, dtype=float).ravel().tolist())
    return ffi, lib, d
