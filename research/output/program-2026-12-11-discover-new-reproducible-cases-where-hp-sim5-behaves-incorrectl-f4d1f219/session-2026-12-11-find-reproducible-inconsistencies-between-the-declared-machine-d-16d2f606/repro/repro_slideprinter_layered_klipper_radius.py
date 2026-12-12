"""Slideprinter with line layering: the catalogued Klipper config declares a 30 mm drum while the
catalogued RRF config (and the simulated layered spool) use ~39.2 mm.

Catalogue entry 'Slideprinter with line layering' pairs
  public/klipper/slideprinter/printer-slideprinter-linux-mcu-with-buildup.cfg  rotation_distance 188.496 (=2*pi*30)
  RRF/run/vsd/sys/config_slideprinter_w_line_layers.g                           M666 R39.1845 Q2/pi
Every other layered Klipper config (hp3/hp4/skycam/cubecorners) uses the RRF radius.

Steps: G1 X100 is planned by real Klipper (batch mode, the path scripts/compile_gcode.py --firmware klipper
uses) and by the RRF host build; both step totals then drive the layered slideprinter scene in the
production headless world. Control: the unlayered pair (Klipper placeholder pins substituted).
PASS if Klipper and RRF agree within 1 % in steps and the simulated move is 100 +- 2 mm.
Runtime ~40 s. Exit 1 on FAIL.
"""
import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from _common import rrf, FW_ROOT, REPO  # noqa: E402

PY = REPO / '.venv/bin/python'
KLIPPY = FW_ROOT / 'klipper/klippy/klippy.py'
PARSEDUMP = FW_ROOT / 'klipper/klippy/parsedump.py'
DICT = REPO / 'public/klipper/linux_mcu/klipper.dict'
GCODE = 'G28\nG1 X100 F600\nM400\n'


def klipper_steps(cfg_text):
    with tempfile.TemporaryDirectory(prefix='klip-') as tmp:
        tmp = Path(tmp)
        cfg = tmp / 'printer.cfg'
        cfg.write_text(cfg_text.replace('gpiochipREPLACE_ME_WITH_FAKE_GPIO_CHIP_NUMBER', 'gpiochip1'))
        (tmp / 'job.gcode').write_text(GCODE)
        subprocess.run([str(PY), str(KLIPPY), str(cfg), '-i', str(tmp / 'job.gcode'), '-o', str(tmp / 'out.serial'),
                        '-d', str(DICT)], cwd=REPO, check=True, capture_output=True, timeout=120)
        dump = subprocess.run([str(PY), str(PARSEDUMP), str(DICT), str(tmp / 'out.serial')],
                              capture_output=True, text=True, check=True).stdout
    direction, total = {}, {}
    for line in dump.splitlines():
        m = re.match(r'set_next_step_dir oid=(\d+) dir=(\d)', line)
        if m:
            direction[int(m[1])] = 1 if m[2] == '1' else -1
            continue
        m = re.match(r'queue_step oid=(\d+) .*count=(\d+)', line)
        if m:
            o = int(m[1])
            total[o] = total.get(o, 0) + direction[o] * int(m[2])
    return [total.get(i, 0) for i in range(3)]  # oids 0..2 are stepper_a..c in config order


def sim_x(scene, layering, steps):
    out = subprocess.run(['node', str(HERE / 'sim_pose_from_steps.mjs'), scene, '1' if layering else '0',
                          json.dumps(dict(zip('ABC', steps)))], capture_output=True, text=True, cwd=REPO, timeout=300)
    return json.loads(out.stdout.strip().splitlines()[-1])['displacement_mm']


fail = False
rows = []
for label, cfg, rrf_cfg, layering in [
        ('unlayered (control)', 'printer-slideprinter-linux-mcu.cfg', 'config_slideprinter.g', False),
        ('layered', 'printer-slideprinter-linux-mcu-with-buildup.cfg', 'config_slideprinter_w_line_layers.g', True)]:
    text = (REPO / 'public/klipper/slideprinter' / cfg).read_text()
    rd = float(re.search(r'rotation_distance:\s*([\d.]+)', text)[1])
    rrf_text = (REPO / 'RRF/run/vsd/sys' / rrf_cfg).read_text()
    r_rrf = float(re.search(r'^M666 Q[^\s]+ R([\d.]+)', rrf_text, re.M)[1])
    ks = klipper_steps(text)
    _, recs, _ = rrf(GCODE + 'M114\n', rrf_cfg)
    rs = recs[-1][1][:3].tolist()
    ratio = ks[2] / rs[2]
    dk = sim_x('public/usd_scenes/slideprinter.usda', layering, ks)
    dr = sim_x('public/usd_scenes/slideprinter.usda', layering, rs)
    ok = abs(ratio - 1) < 0.01 and abs(dk[0] - 100) < 2 and abs(dr[0] - 100) < 2
    fail |= not ok
    print(f'{label}: Klipper drum radius {rd / (2 * math.pi):.4f} mm, RRF M666 R {r_rrf} mm')
    print(f'   G1 X100 steps  Klipper A,B,C = {ks}   RRF = {rs}   Klipper/RRF (C) = {ratio:.4f}')
    print(f'   simulated effector move: Klipper steps -> {dk} mm, RRF steps -> {dr} mm   {"ok" if ok else "MISMATCH"}')
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
