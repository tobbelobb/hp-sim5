"""Analyze probe timing, phase and fixed-geometry cadence on archived HP5r data."""
import argparse
import copy
import hashlib
import itertools
import json
from pathlib import Path
import re
import tempfile

import numpy as np

from autocal.compliance import estimate_compliance_scale
from autocal.fit_stage import fit_ellipse_dataset
from autocal.tools.benchmark_history import prepare_benchmark_scene
from autocal.tools.imperfect_machine import convention_frame


STAMP = r'^\s*([0-9.]+)s\s+([0-9.]+)s\s+\|'
PRIMARY = re.compile(STAMP + r' ; compliance probe on sensor (\d+):', re.M)
FAILED = re.compile(STAMP + r' ; antiphase compliance probe skipped: sensor shifted ([-0-9.]+) deg', re.M)
IMPAIRED = 'hangprinter_5_pulley_reduced_hyst_stickslip'


def load(path):
    return json.loads(path.read_text())


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summary(directory):
    events = [json.loads(line) for line in (directory / 'sweeps.full_auto_log.jsonl').read_text().splitlines()]
    result = next(row for row in events if row.get('event') == 'summary')
    selection = result['selection']
    fit = next(row for row in events if row.get('iteration') == selection['iteration'])
    result['home_offsets_mm'] = next(run['metrics']['home_offsets_mm'] for run in fit['runs']
                                     if run['id'] == selection['run_id'])
    return result


def probe_times(directory, data=None):
    log = (directory / 'sweeps.full_auto.log').read_text()
    primary = PRIMARY.findall(log)
    failed = FAILED.findall(log)
    assert len(primary) == len(failed)
    result = []
    geometry = (
        (sweep_idx, sweep, probe)
        for sweep_idx, sweep in enumerate(data['sweeps'], 1)
        for probe in sweep['metadata']['compliance_probes']
    ) if data is not None else itertools.repeat(None)
    for (wall_primary, sim_primary, sensor), (wall_failed, sim_failed, shift), item in zip(primary, failed, geometry):
        row = dict(sensor=int(sensor), phase_shift_deg=float(shift),
                   antiphase_sim_s=round(float(sim_failed) - float(sim_primary), 4),
                   antiphase_wall_s=round(float(wall_failed) - float(wall_primary), 4))
        if item is not None:
            sweep_idx, sweep, probe = item
            direction = probe['direction']
            drive, sensor = probe['drive_anchor'], probe['sensor_anchor']
            levels = probe['levels']
            assert sensor == row['sensor']
            points = sweep['data_points']
            endpoint_index = next(i for i, p in enumerate(points) if p['mu'] == levels[0]['mu_deg']
                                  and i > 0 and p['step_index'] > 0)
            endpoint, previous = points[endpoint_index], points[endpoint_index - 1]
            drive_step = endpoint['l_drive'] - previous['l_drive']
            sensor_step = endpoint['mu'][sensor] - previous['mu'][sensor]
            requested = 3.6 * abs(drive_step / sensor_step)
            cap = 0.45 * abs(drive_step)
            return_shift = levels[-1]['mu_deg'][sensor] - levels[0]['mu_deg'][sensor]
            assert abs(float(sim_primary) - levels[-1]['clock_ms'] / 1000) < .5
            cut = endpoint_index - endpoint['step_index']
            candidates = [
                p['step_index'] for p in points[cut:endpoint_index]
                if abs(p['sensor_force_n'] - endpoint['sensor_force_n']) <= .05 * endpoint['sensor_force_n']
                and abs(abs(p['mu'][sensor] - endpoint['mu'][sensor]) % 7.2 - 3.6) <= .9
            ]
            row.update(
                sweep=sweep_idx, direction=direction,
                primary_sim_s=(levels[-1]['clock_ms'] - endpoint['noise_clock_end_ms']) / 1000,
                per_level_sim_s=[(level['clock_ms'] - before) / 1000 for level, before in zip(
                    levels[1:], [endpoint['noise_clock_end_ms'], *(v['clock_ms'] for v in levels[1:-1])])],
                cap_mm=cap, requested_mm=requested,
                predicted_nudge_deg=-np.sign(sensor_step) * min(max(requested, .5), cap) * abs(sensor_step / drive_step),
                return_to_base_shift_deg=return_shift,
                measured_move_and_resettle_deg=float(shift) - return_shift,
                matched_prior_point_indices=candidates,
            )
        result.append(row)
    if data is not None:
        assert len(result) == sum(len(s['metadata']['compliance_probes']) for s in data['sweeps'])
    return result


def retain(data, keep, *, primary_only=False):
    selected, index = copy.deepcopy(data), 0
    for sweep in selected['sweeps']:
        probes = []
        for probe in sweep['metadata'].get('compliance_probes', []):
            index += 1
            if index not in keep or (primary_only and probe.get('phase_role') != 'primary'):
                continue
            if primary_only:
                probe['antiphase_verified'] = False
            probes.append(probe)
        sweep['metadata']['compliance_probes'] = probes
    return selected


def estimate(data, row, **options):
    return estimate_compliance_scale(data, np.asarray(row['anchors']), row['home_offsets_mm'],
                                     **options)


def cadence_ablation(input_data, input_summary, run_rows, truth, scratch):
    options = dict(run_rows[0]['runs'][0]['settings'])
    options.pop('optimizer_mode', None)
    options.update(residuals_csv=None, collector_args=[], regularization=1e-3, fd_eps_mm=1)
    variants = []
    for name, keep in [
        ('all', range(1, 11)),
        ('four_bootstrap_sweeps', range(1, 9)),
        ('first_two_bootstrap_sweeps', range(1, 5)),
        ('first_bootstrap_sweep', (1, 2)),
        ('none', ()),
    ]:
        selected = retain(input_data, keep)
        results = []
        previous = None
        for n in (4, 5):
            dataset = {**selected, 'sweeps': selected['sweeps'][:n]}
            path = scratch / f'{name}-{n}.json'
            path.write_text(json.dumps(dataset))
            fit = fit_ellipse_dataset(path, **options)
            anchors = fit['anchors']
            results.append(dict(sweeps=n, stiffness=fit['measured_stiffness'],
                                max_truth_error_mm=float(np.abs(convention_frame(anchors)[0] - truth).max()),
                                range_rms_mm=fit['pose_fit']['rms_mm'],
                                max_anchor_change_from_prefix_mm=None if previous is None
                                else float(np.abs(anchors - previous).max()), anchors=anchors.tolist()))
            previous = anchors
        variants.append(dict(name=name, probe_ids=list(keep), prefixes=results))
        print(name, [(r['sweeps'], r['max_truth_error_mm'], r['range_rms_mm']) for r in results], flush=True)

    # Jointly dropping two levels from the same probe would overstate independence.
    # Enumerate sets by whole probe cycle and keep anchor geometry fixed.
    subsets = []
    for size in (1, 2, 4):
        estimates = [
            out['stiffness_n'] for keep in itertools.combinations(range(1, 11), size)
            if (out := estimate(retain(input_data, keep), input_summary)) is not None
        ]
        subsets.append(dict(size=size, accepted=len(estimates), min_n=min(estimates),
                            median_n=float(np.median(estimates)), max_n=max(estimates)))
    return variants, subsets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('impaired', type=Path)
    parser.add_argument('ci', type=Path)
    parser.add_argument('nominal', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    data = load(args.impaired / 'sweeps.json')
    nominal = load(args.nominal / 'sweeps.json')
    row = summary(args.impaired)
    nominal_row = summary(args.nominal)
    rows = [r for line in (args.impaired / 'sweeps.full_auto_log.jsonl').read_text().splitlines()
            if (r := json.loads(line)).get('iteration')]
    with tempfile.TemporaryDirectory() as tmp:
        scratch = Path(tmp)
        _, _, truth = prepare_benchmark_scene(IMPAIRED, scratch)
        truth = convention_frame(list(truth.values()))[0]
        diagnostics = dict(
            ci_timing=probe_times(args.ci),
            impaired_timing=probe_times(args.impaired, data),
            impaired_pairs={
                label: estimate(data, row, pairs=pairs)
                for label, pairs in [('production', None), ('base_to_mid', [(0, 1)]),
                                     ('base_to_high', [(0, 2)]), ('mid_to_high', [(1, 2)]),
                                     ('high_to_return_base', [(2, 3)])]},
            nominal=dict(production=estimate(nominal, nominal_row),
                         primary_only=estimate(retain(nominal, range(1, 1000), primary_only=True), nominal_row)),
            sources={label: {filename: sha256(directory / filename) for filename in names}
                     for label, directory, names in [
                         ('ci_merge', args.ci, ['sweeps.full_auto.log']),
                         ('impaired', args.impaired, ['sweeps.json', 'sweeps.full_auto.log', 'input-scene.usda']),
                         ('nominal', args.nominal, ['sweeps.json', 'sweeps.full_auto_log.jsonl']),
                     ]},
        )
        args.output.write_text(json.dumps(diagnostics, indent=2) + '\n')
        diagnostics['cadence'], diagnostics['subsets'] = cadence_ablation(data, row, rows, truth, scratch)
        args.output.write_text(json.dumps(diagnostics, indent=2) + '\n')


if __name__ == '__main__':
    main()
