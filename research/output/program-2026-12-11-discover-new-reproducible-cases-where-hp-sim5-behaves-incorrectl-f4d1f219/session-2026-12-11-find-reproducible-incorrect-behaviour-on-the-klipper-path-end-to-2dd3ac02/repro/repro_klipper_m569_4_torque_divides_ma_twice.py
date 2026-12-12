"""Finding: Klipper's M569.4 converts a requested direction force to 1/MA of the torque RRF
commands for the same machine (mechanical advantage applied twice).

Same request `M569.4 P<all anchors> T10` on the catalogue HP4 and HP5-pulley-reduced
configs, through real Klippy (batch mode, pinned fork) and the RRF host build. The torque
in each reply is what hp-sim5 applies to the simulated motor (klipperTerminalBridge parses
"<x> Nm" into SetTorqueMode; the RRF bridge forwards the T row).

Oracle: physics/force_observation.md: "M569.4 T in N. The controller converts this setpoint
to a signed torque using configured radius, gearing, reeving and driver polarity".
RRF: torque = -|F|/U * R/1000 * L/H.  Klipper's own winch kinematics (kin_winch.c
winch_flex_set_spool_params) reads rotation_distance as 2*pi*R/MA (r0 = rotation_distance*ma/2pi),
but hangprinter_m569 uses rotation_distance/(2*pi) as the radius *and* divides by MA.

usage: .venv/bin/python repro_klipper_m569_4_torque_divides_ma_twice.py   (~5 s)
"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _klippy import run_klippy, read_cfg, FW_ROOT  # noqa: E402

HERE = Path(__file__).resolve().parent
RRF_BIN = FW_ROOT / 'RRF/build/rrf_simulator'
SYS_DIR = FW_ROOT / 'RRF/run/vsd/sys'
TORQUES = re.compile(r'(-?\d+\.\d+) Nm')


def rrf_reply(gcode, config):
    with tempfile.TemporaryDirectory(prefix='fh-rrf-') as tmp:
        vsd = Path(tmp)
        shutil.copytree(SYS_DIR, vsd / 'sys')
        (vsd / 'gcodes').mkdir()
        (vsd / 'logs').mkdir()
        (vsd / 'gcodes/t.gcode').write_text(gcode + '\n')
        res = subprocess.run([str(RRF_BIN), '--vsd', str(vsd), '--gcode', 'gcodes/t.gcode', '-c', f'sys/{config}',
                              '--can-log', 'disable'], capture_output=True, text=True, timeout=120)
        return res.stdout + res.stderr


CASES = [
    # name, klipper cfg, rrf cfg, addresses, MA (from both configs)
    ('hp4', 'public/klipper/hp4/printer-hp4-linux-mcu.cfg', 'config_hp4.g', ['40.0', '41.0', '42.0', '43.0'], [2, 2, 2, 4]),
    ('hp5_pulley_reduced', 'public/klipper/hp5_pulley_reduced/printer-hp5_pulley_reduced-linux-mcu.cfg',
     'config_hp5_pulley_reduced.g', ['40.0', '41.0', '42.0', '43.0', '44.0'], [2, 2, 2, 2, 4]),
    ('hp5 (control, MA=1)', 'public/klipper/hp5/printer-hp5-linux-mcu.cfg', 'config_hp5.g',
     ['40.0', '41.0', '42.0', '43.0', '44.0'], [1, 1, 1, 1, 1]),
]

fail = False
evidence = {}
for name, kcfg, rcfg, addrs, ma in CASES:
    cmd = f"M569.4 P{':'.join(addrs)} T10"
    replies, _, _ = run_klippy(read_cfg(kcfg), cmd + '\nM569.4 P' + ':'.join(addrs) + ' T0')
    k_line = next(r for r in replies if 'Nm' in r)
    r_out = rrf_reply(cmd + '\nM569.4 P' + ':'.join(addrs) + ' T0', rcfg)
    r_line = next(l for l in r_out.splitlines() if 'Nm' in l)
    k = [float(x) for x in TORQUES.findall(k_line)]
    r = [float(x) for x in TORQUES.findall(r_line)]
    evidence[name] = {'command': cmd, 'klipper_reply': k_line, 'rrf_reply': r_line, 'mechanical_advantage': ma}
    print(f'\n== {name}: {cmd}\n   Klipper: {k_line}\n   RRF:     {r_line}')
    for a, kt, rt, m in zip(addrs, k, r, ma):
        ok = abs(kt - rt) <= 1e-4 * abs(rt)  # configs round 2*pi*30 to 188.496
        fail |= not ok
        print(f"   {'PASS' if ok else 'FAIL'}: {a} MA={m}: Klipper {kt:+.6f} N*m vs RRF {rt:+.6f} N*m"
              f" (ratio {kt / rt:.4f}; 1/MA = {1 / m:.4f}); line force realised for T10 ~ {10 * kt / rt:.2f} N")

(HERE.parent / 'evidence').mkdir(exist_ok=True)
(HERE.parent / 'evidence/klipper_m569_4_torque.json').write_text(json.dumps(evidence, indent=1))
print('\nFAIL' if fail else '\nPASS')
sys.exit(1 if fail else 0)
