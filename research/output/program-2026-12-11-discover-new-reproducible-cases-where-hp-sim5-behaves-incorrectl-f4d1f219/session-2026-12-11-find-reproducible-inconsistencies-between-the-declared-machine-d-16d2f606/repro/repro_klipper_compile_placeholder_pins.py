"""`scripts/compile_gcode.py --firmware klipper` cannot compile for every catalogued machine.

The unlayered slideprinter Klipper config (shared by 4 catalogue machines: slideprinter, _multi_unit,
_hexagon, _single_pinholes) keeps `gpiochipREPLACE_ME_WITH_FAKE_GPIO_CHIP_NUMBER` pin placeholders meant for the live gpio-sim
terminal path (scripts/make-fake-pin-chip.sh). The documented batch compile path passes the config to
klippy unchanged, so Klipper rejects the pins and no .serial is produced, while the other configs
(and the RRF path for the same machines) compile.

Oracle: compile_gcode.py's docstring/--list promise a Klipper .serial for any catalogued machine, and the
catalogue names these files as the machines' Klipper configs.
Runs the main checkout's compile_gcode.py (this worktree has no klipper submodule; configs identical).
PASS if every catalogued machine compiles. ~1 min. Exit 1 on FAIL.
"""
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[5]
FW = Path('/home/torbjorn/repos/hp-sim5')
sys.path.insert(0, str(REPO))
import machines  # noqa: E402

failed, seen = [], {}
with tempfile.TemporaryDirectory(prefix='kcomp-') as tmp:
    g = Path(tmp) / 'job.gcode'
    g.write_text('G28\nG1 X10 F600\nM400\n')
    for m in machines.CATALOG['machines']:
        cfg = m['klipper_config']
        if cfg not in seen:
            assert (REPO / cfg).read_text() == (FW / cfg).read_text(), cfg
            out = Path(tmp) / (Path(cfg).stem + '.serial')
            r = subprocess.run([str(REPO / '.venv/bin/python'), str(FW / 'scripts/compile_gcode.py'), str(g),
                                '--machine', m['nicknames'][0], '--firmware', 'klipper', '-o', str(out)],
                               cwd=FW, capture_output=True, text=True, timeout=120)
            err = next((line for line in (r.stderr + r.stdout).splitlines() if 'not a valid pin' in line), '')
            seen[cfg] = (r.returncode == 0 and out.exists(), err.strip())
        ok, err = seen[cfg]
        print(f'{"ok  " if ok else "FAIL"} {m["nicknames"][0]:40s} {cfg}  {err[:110]}')
        if not ok:
            failed.append(m['nicknames'][0])
print(f'{len(failed)} of {len(machines.CATALOG["machines"])} catalogued machines cannot compile Klipper output: {failed}')
print('FAIL' if failed else 'PASS')
sys.exit(1 if failed else 0)
