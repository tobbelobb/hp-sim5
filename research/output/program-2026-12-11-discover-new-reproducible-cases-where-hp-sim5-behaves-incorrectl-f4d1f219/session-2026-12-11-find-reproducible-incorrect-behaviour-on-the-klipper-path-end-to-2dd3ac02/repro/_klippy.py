"""Run real Klippy (pinned fork) in batch mode and capture G-code replies + MCU output.

Batch mode (`klippy.py cfg -i job.gcode -o out.serial -d klipper.dict`) is the exact
mode scripts/compile_gcode.py uses to make Klipper .serial print files. It needs no MCU
and no gpio chip. Klippy's own G-code replies are captured by wrapping
GCodeDispatch.respond_raw (batch mode otherwise writes them nowhere useful).

Firmware sources come from the checkout with submodules (same pinned commit as this
branch); override with HP_SIM5_FW_ROOT.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
FW_ROOT = Path(os.environ.get('HP_SIM5_FW_ROOT', REPO))
if not (FW_ROOT / 'klipper/klippy/klippy.py').exists():
    FW_ROOT = Path('/home/torbjorn/repos/hp-sim5')
KLIPPY_DIR = FW_ROOT / 'klipper/klippy'
DICT = REPO / 'public/klipper/linux_mcu/klipper.dict'
PY = REPO / '.venv/bin/python'

_RUNNER = r'''
import sys, json
sys.path.insert(0, sys.argv[1])
import gcode
replies = []
_orig = gcode.GCodeDispatch.respond_raw
def respond_raw(self, msg):
    replies.append(msg)
    return _orig(self, msg)
gcode.GCodeDispatch.respond_raw = respond_raw
import atexit
out = sys.argv[2]
batches = {}
dirs = {}
import klippy
_orig_exit = klippy.Printer.request_exit
def request_exit(self, result):
    # Same payloads motion_report/dump_stepper would stream over the API socket.
    try:
        mr = self.lookup_object('motion_report', None)
        for name, ds in (mr.steppers.items() if mr else []):
            ds.last_batch_clock = 0
            got = []
            for _ in range(100000):
                b = ds._process_batch(0.)
                if not b:
                    break
                got.append(b)
            batches[name] = got
            inv, orig = ds.mcu_stepper.get_dir_inverted()
            dirs[name] = bool(inv)
    except Exception as exc:
        batches['__error__'] = repr(exc)
    return _orig_exit(self, result)
klippy.Printer.request_exit = request_exit
atexit.register(lambda: open(out, 'w').write(json.dumps({'replies': replies, 'batches': batches, 'invert_dir': dirs})))
sys.argv = ['klippy.py'] + sys.argv[3:]
klippy.main()
'''


def run_klippy(config_text, gcode_text, *, config_dir=None, keep=None):
    """Return (replies, serial_bytes, log_text). config_dir: dir that relative paths in
    config resolve against (klippy cwd)."""
    with tempfile.TemporaryDirectory(prefix='fh-klippy-') as tmp:
        tmp = Path(tmp)
        cfg = tmp / 'printer.cfg'
        cfg.write_text(config_text)
        job = tmp / 'job.gcode'
        job.write_text(gcode_text + '\n')
        runner = tmp / 'runner.py'
        runner.write_text(_RUNNER)
        replies_path = tmp / 'replies.json'
        serial = tmp / 'out.serial'
        log = tmp / 'klippy.log'
        cmd = [str(PY), str(runner), str(KLIPPY_DIR), str(replies_path), str(cfg),
               '-i', str(job), '-o', str(serial), '-d', str(DICT), '-l', str(log)]
        res = subprocess.run(cmd, cwd=str(config_dir or REPO), capture_output=True, text=True, timeout=120)
        result = json.loads(replies_path.read_text()) if replies_path.exists() else {}
        replies = result.get('replies', [])
        run_klippy.last_batches = result.get('batches', {})
        run_klippy.last_invert_dir = result.get('invert_dir', {})
        data = serial.read_bytes() if serial.exists() else b''
        logtext = log.read_text() if log.exists() else res.stdout + res.stderr
        if keep:
            keep = Path(keep)
            keep.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(serial, keep) if serial.exists() else None
        return replies, data, logtext


def read_cfg(rel):
    return (REPO / rel).read_text()


def _cli():
    """python _klippy.py <cfg path rel. to repo or abs> <gcode text> <out dir> [sed-like 'old=>new' edits...]"""
    cfg, gcode_text, out_dir, *edits = sys.argv[1:]
    text = (REPO / cfg).read_text() if not os.path.isabs(cfg) else Path(cfg).read_text()
    for e in edits:
        old, new = e.split('=>', 1)
        if old not in text:
            raise SystemExit(f'edit target not found: {old!r}')
        text = text.replace(old, new)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    replies, data, log = run_klippy(text, gcode_text.replace('\\n', '\n'), keep=out / 'out.serial')
    (out / 'printer.cfg').write_text(text)
    (out / 'batches.json').write_text(json.dumps(run_klippy.last_batches))
    (out / 'replies.json').write_text(json.dumps({'replies': replies, 'invert_dir': run_klippy.last_invert_dir}))
    if not data:
        sys.stderr.write(log[-2000:])
        raise SystemExit('klippy produced no MCU output')


if __name__ == '__main__':
    _cli()
