"""Shared helpers for this session's reproducers.

RRF host-simulator runs (firmware binary/config from the checkout with built firmware; override
with HP_SIM5_FW_ROOT) and the repository root for importing production Autocal.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
FW_ROOT = Path(os.environ.get('HP_SIM5_FW_ROOT', REPO))
if not (FW_ROOT / 'RRF/build/rrf_simulator').exists():
    FW_ROOT = Path('/home/torbjorn/repos/hp-sim5')
RRF_BIN = FW_ROOT / 'RRF/build/rrf_simulator'
SYS_DIR = FW_ROOT / 'RRF/run/vsd/sys'


def rrf(gcode, config='config_hp4.g', extra_files=None):
    """Run gcode on the RRF host simulator; return combined stdout/stderr."""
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
        return res.stdout + res.stderr
