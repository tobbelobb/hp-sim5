"""Autocal CLI: turning on a spool *fit* (--find-radii) changes the *physical* simulated machine.

`autocal.py --headless-sim --machine-type hangprinter_4 --find-radii global` (no --rrf-config) resolves
the firmware config through `_resolve_sim_config`, which picks the catalogue's line-layering variant
whenever a spool search is enabled. `HeadlessAutocalSimulation.start` then reads M666 Q from that
config and, Q != 0, starts the physics world with line layering on (autocal/headless_sim.py:193-202).
So the named machine 'hangprinter_4' (catalogue: "without line layering", R30, Q0) is replaced by the
layered machine (R46.6045, Q=2/pi, simulated discrete layer model) only because a fit flag was set.
Machines with no layered variant (HP5, HP5r, COPacabana) cannot run a radius search at all.

Oracle: research/architecture.md, "Fit radii ... are known or initial fit values, not physical scene
overrides", and the catalogue entry named by --machine-type. The supervised research path passes
--rrf-config explicitly and is not affected (control below).
The swap itself is intended and unit-tested (autocal/tests/test_filter_pass_spool_fit.py::
test_resolve_sim_config_spool_modes_enable_layering), so it is reported as information only.
FAIL criterion: a catalogued Autocal machine cannot start a radius search at all from the CLI
(ValueError before any collection). Exit 1 on FAIL.
"""
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO))
import machines  # noqa: E402
from autocal._autocal_common import _resolve_sim_config  # noqa: E402


def physics_layering(config):
    # Same decision as autocal/headless_sim.py: buildup from the CLI is None -> read Q from firmware.
    q = re.search(r'^M666 Q([-+\d.eE]+)', (REPO / 'RRF/run/vsd' / config).read_text(), re.M)
    return float(q[1]) != 0 if q else False, (float(q[1]) if q else 0.0), \
        re.search(r'^M666 Q[^\s]+ R([\d.:]+)', (REPO / 'RRF/run/vsd' / config).read_text(), re.M)[1]


fail = False
for mt in ['hangprinter_3', 'hangprinter_4', 'hangprinter_5', 'hangprinter_5_pulley_reduced', 'copacabana']:
    named = machines.machine(mt)
    row = [f'{mt:30s} named: "{named["name"]}"']
    results = {}
    for mode in ('off', 'global'):
        try:
            cfg = _resolve_sim_config(machine_type=mt, find_radii_mode=mode, find_buildup_mode='off')
            lay, q, r = physics_layering(cfg)
            results[mode] = (cfg, lay)
            row.append(f'find-radii={mode}: {cfg} (Q{q:.4f} R{r}) physics layering={lay}')
        except ValueError as error:
            results[mode] = ('ERROR', None)
            row.append(f'find-radii={mode}: ERROR {error}')
    crashed = results['global'][0] == 'ERROR'
    swapped = not crashed and results['off'] != results['global']
    fail |= crashed
    print('\n   '.join(row) + ('\n   -> CRASH: radius search impossible' if crashed else
                                '\n   -> physical machine swapped (intended)' if swapped else '\n   -> same'))

# Control: explicit --rrf-config (what src/python/hp_sim5_research/autocal_jobs.py passes) wins.
ctrl = _resolve_sim_config(machine_type='hangprinter_4', find_radii_mode='global', find_buildup_mode='off',
                           rrf_config='sys/config_hp4.g')
print(f'control, explicit --rrf-config sys/config_hp4.g with find-radii=global -> {ctrl}')
print('FAIL' if fail else 'PASS')
sys.exit(1 if fail else 0)
