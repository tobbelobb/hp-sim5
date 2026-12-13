"""Audit the recorded settings and replay the applied joint estimates offline."""
import json
from pathlib import Path
import sys

import numpy as np

from autocal import autocal as cli
from autocal.design import joint_fit
from autocal.observations import load_observations
from autocal.rough_bootstrap import assess_rough_geometry, bootstrap_state_error, recorded_joint_options
from autocal.tools.autocal_benchmark import benchmark_metrics
from autocal.tools.anchor_errors import parse_anchor_coordinates
from autocal.tools.imperfect_machine import convention_frame


def audit(folder):
    def read(name):
        return json.loads((folder / name).read_text())

    path = folder / 'sweeps.json'
    batch = folder.parent.name
    result = read('result.json')
    result['batch'] = batch
    manifest = read('sweeps.headless/manifest.json')
    result['normal_completion'] = manifest.get('normal_completion')
    if batch in ('ready', 'release', 'six') and result['applied']:
        assert manifest['normal_completion'] and manifest['status'] == 'complete'
    if not result['applied']:
        assert not manifest.get('applied_parameters') and not manifest.get('saved_parameters_permanent')
        assert result['code'] != 0
        return result

    assert result['code'] == 0 and manifest['saved_parameters_permanent']
    if batch != 'dense':
        assert not bootstrap_state_error(path)
        rough = load_observations(folder / 'sweeps.rough_bootstrap.json')
        profiles = load_observations(path)
        options = dict(precision_mm=1., use_noise_mean=True)
        options.update(recorded_joint_options(path))
        # One pilot with independent rope EA predates the hashed options block.
        if '--known-rope-ea' in result['args']:
            options['stiffness_provenance'] = 'intrinsic_known'
        initial, check = assess_rough_geometry(rough, joint=True, use_noise_mean=options['use_noise_mean'])
        assert check['ready']
        plan, checks = joint_fit(rough, profiles, initial['anchors'], **options, log=lambda _: None, dataset_path=path)
        assert checks['accepted'] and result['stop'] == 'joint-validation'
        commands = [fn(plan) for fn in (cli._m669_from_plan, cli._m666_from_plan, cli._m666_1_from_plan)]
        assert [c for c in commands if c] == manifest['applied_parameters'] == result['applied_commands']
        result.update(shift_mm=checks['max_shift_mm'], prediction_mm=checks['max_path_error_mm'],
                      rejected=len(profiles.get('acquisition_rejections', [])))
        assert checks['points'] == result['rough_points'] + result['fit_points']

    truth = read('truth.json')
    firmware = parse_anchor_coordinates(manifest['firmware_final']['M669'])
    fitted = convention_frame([firmware[axis] for axis in truth])[0]
    diff = fitted - convention_frame(list(truth.values()))[0]
    np.testing.assert_allclose(diff, result['anchor_errors_mm'], atol=1e-6)
    np.testing.assert_allclose(np.max(abs(diff)), result['max_mm'])
    if batch in ('stock', 'stress', 'revised', 'four', 'even', 'dense', 'ready', 'release', 'six'):
        metrics = benchmark_metrics(path, Path.cwd(), truth_mm=truth)
        assert metrics['sweep_strategy'] == ('dense' if batch == 'dense' else 'joint')
        assert metrics['points'] == result['fit_points'] + (0 if batch == 'dense' else result['rough_points'])
        np.testing.assert_allclose(metrics['accuracy_mm'], result['max_mm'])
        result.update(split_mm=metrics['precision_mm'], convergence_s=metrics['convergence_sim_s'])
    return result


if __name__ == '__main__':
    root = Path(sys.argv[1])
    rows = {}
    for path in sorted(root.glob('*/*/result.json')):
        row = audit(path.parent)
        rows[row['batch'], row['case']] = row
        print(json.dumps(row, allow_nan=False), flush=True)
    for arm, expected in {'dense': 4, 'revised': 4, 'four': 4, 'stock': 4, 'stress': 2,
                          'ready': 1, 'release': 2, 'contrast': 1, 'known': 1, 'probe': 1, 'reversal': 1}.items():
        group = [r for (label, _), r in rows.items() if arm == label]
        assert len(group) == expected and all(r['applied'] for r in group), arm
    assert len(rows) == 40
    even = [r for (label, _), r in rows.items() if label == 'even']
    assert len(even) == 6 and [r['case'] for r in even if not r['applied']] == [
        'hangprinter_5_pulley_reduced_hyst_stickslip']
    for i in range(4):
        dense, revised, four = (rows[arm, f'pair{i}'] for arm in ('dense', 'revised', 'four'))
        for key in ('scene_sha256', 'engine_sha256', 'rrf_sha256'):
            assert dense[key] == revised[key] == four[key]
    for case in ('pair3', 'hangprinter_5_pulley_reduced', 'hangprinter_5_pulley_reduced_hyst_stickslip'):
        first = rows['four' if case == 'pair3' else 'even', case]
        for key in ('scene_sha256', 'engine_sha256', 'rrf_sha256'):
            assert rows['six', case][key] == first[key]
