"""Rebuild catalogue print streams through the actual RRF and Klipper planners.

.venv/bin/python scripts/compile_machine_commands.py --machine hp5
"""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import machines
from compile_gcode import compile_klipper, compile_rrf


def compile_machine(name):
    machine = machines.machine(name)
    for gcode, outputs in machine['compiled_commands'].items():
        if 'rrf' in outputs:
            compile_rrf(ROOT / gcode, machine['rrf_config'], ROOT / outputs['rrf'], preheat=True)
        if 'klipper' in outputs:
            target = ROOT / outputs['klipper']
            if target.suffix != '.serial':
                raise ValueError('Use binary .serial catalogue outputs for Klipper compilation')
            compile_klipper(ROOT / gcode, machine['klipper_config'], target)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--machine', action='append', required=True)
    for name in parser.parse_args().machine:
        compile_machine(name)
