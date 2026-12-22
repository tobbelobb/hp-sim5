"""Any RRF expression ({...}, if, while, var, echo) aborts the host firmware, for file jobs and the live server.

Oracle: RepRapFirmware 3 meta G-code. `G1 X{1+2}` is documented to equal `G1 X3`; a bad line must not kill the firmware.
"""
import subprocess, sys, tempfile, shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[5]
CASES = {'control, G1 X3': 'G1 X3', 'G1 X{1+2}': 'G1 X{1+2}', 'if true': 'if true\n  G1 X3',
         'while': 'while iterations < 1\n  G1 X3', 'var': 'var x = 3\nG1 X{var.x}', 'echo': 'G1 X3\necho "hi"'}
failed = False
for name, code in CASES.items():
    with tempfile.TemporaryDirectory(prefix='fwhunt-') as tmp:
        shutil.copytree(ROOT / 'RRF/run/vsd/sys', f'{tmp}/sys')
        Path(f'{tmp}/gcodes').mkdir()
        Path(f'{tmp}/gcodes/job.g').write_text(f'G28\n{code}\n')
        run = subprocess.run([str(ROOT / 'RRF/build/rrf_simulator'), '--vsd', tmp, '--gcode', 'gcodes/job.g',
                              '-c', 'sys/config_hp4.g', '-l', f'{tmp}/log.csv'], capture_output=True, text=True, timeout=30)
        rows = sum(line[0].isdigit() for line in Path(f'{tmp}/log.csv').read_text().splitlines())
    reason = next((line for line in run.stderr.splitlines() if 'reset' in line), '')
    ok = run.returncode == 0 and rows > 0
    failed |= not ok
    print(f"{'PASS' if ok else 'FAIL'}  {name}: exit {run.returncode} (expected 0), {rows} motion rows (expected > 0) {reason}")
sys.exit(failed)
