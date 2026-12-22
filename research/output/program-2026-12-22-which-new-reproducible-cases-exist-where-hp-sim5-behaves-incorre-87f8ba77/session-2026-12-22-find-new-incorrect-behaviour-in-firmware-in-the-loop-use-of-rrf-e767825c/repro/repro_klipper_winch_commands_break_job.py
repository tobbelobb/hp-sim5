"""Klipper print files with M666 F0 or WINCH_RESET_SPOOL_HISTORY after a move cannot be compiled: Klippy dies or hangs.

Oracle: both are documented winch commands for a machine at standstill; the same job without them, with them before
any motion, and with M666 F0 in the RRF fork all compile. Klipper must not emit an invalid step sequence.
"""
import os, re, signal, subprocess, sys, tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[5]
failed = False


def compile_job(gcode, machine, firmware):
    with tempfile.TemporaryDirectory(prefix='fwhunt-') as tmp:
        job = Path(tmp) / 'job.gcode'
        job.write_text(gcode)
        suffix = {'rrf': '.can', 'klipper': '.serial'}[firmware]
        process = subprocess.Popen([sys.executable, 'scripts/compile_gcode.py', str(job), '--machine', machine, '--firmware',
                                    firmware, '-o', str(job.with_suffix(suffix))], cwd=ROOT, text=True, start_new_session=True,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        try:
            log, _ = process.communicate(timeout=10)
            result = f'exit {process.returncode}'
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            log, _ = process.communicate()
            result = 'still running after 10 s'
    error = re.search(r'stepcompress o=.*?Invalid sequence', log)
    return result, error.group(0) if error else ''


def case(name, gcode, machine='hp4', firmware='klipper'):
    global failed
    result, error = compile_job(gcode, machine, firmware)
    ok = result == 'exit 0'
    failed |= not ok
    print(f"{'PASS' if ok else 'FAIL'}  {name} ({machine}, {firmware}): {result}, expected exit 0. {error}")


case('control, M400 between moves', 'G28\nG1 X50 F3000\nM400\nG1 X0\n')
case('control, M666 F0 in the RRF fork', 'G28\nG1 X50 F3000\nM666 F0\nG1 X0\n', firmware='rrf')
for command in ('WINCH_RESET_SPOOL_HISTORY', 'M666 F0'):
    case(f'control, {command} before any move', f'G28\n{command}\nG1 X50 F3000\nG1 X0\n')
    for distance in (1, 50):
        case(f'{command} after G1 X{distance}', f'G28\nG1 X{distance} F3000\n{command}\nG1 X0\n')
    case(f'{command} after G1 X50 and G4 P2000', f'G28\nG1 X50 F3000\nG4 P2000\n{command}\nG1 X0\n')
    case(f'{command} after G1 X50', f'G28\nG1 X50 F3000\n{command}\nG1 X0\n', machine='hp5')
case('WINCH_RESET_SPOOL_HISTORY after G1 Z50 and G1 X100', 'G28\nG1 Z50 F6000\nG1 X100 F3000\nWINCH_RESET_SPOOL_HISTORY\nG1 X0\n')
sys.exit(failed)
