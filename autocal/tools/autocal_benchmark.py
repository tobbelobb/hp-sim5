"""Score one finished headless full-auto autocal run.

Metrics: total simulated time, simulated time until the selected fit first has
every anchor coordinate within CONVERGED_MM of truth, split-fit precision and
applied-anchor accuracy. Truth is the simulator's firmware config and is used
only for scoring. Tolerates outputs of older autocal revisions: a metric that
cannot be derived is None.

Per-parameter accuracy covers every firmware parameter autocal applies:
anchor_errors_mm holds each anchor's signed fitted-minus-true coordinates (mm)
in the same frame as accuracy_mm. line_stiffness holds the applied M666 S
against the simulated scene's elastic cablePath:stiffnessPerUnitLength (L1
constant EA, N). Hysteresis (L6) and other compliance are separate phenomena,
so an S that absorbs them shows up as a stiffness error here.
"""
import json
from pathlib import Path
import re

import numpy as np

from autocal.dataset_roles import measurement_groups, normalize_dataset_point_roles
from autocal.observations import hardware_observations
from autocal.pose_fit import fit_pose_least_squares, shift_dataset_home_offsets, HOME_OFFSET_PRIOR_SIGMA_MM
from autocal.rough_bootstrap import (
    JOINT_PATH_PREFIX, bootstrap_state_error, recorded_joint_options, recorded_joint_strategy, recorded_validation_paths,
)
from autocal.tools.anchor_errors import anchor_errors

CONVERGED_MM = 2.0


def scoring_recording(path):
    """Use exactly the paths that entered estimation, with their original trace."""
    data = hardware_observations(json.loads(path.read_text()))
    if not recorded_joint_strategy(path):
        if any(str(s.get('id', '')).startswith(JOINT_PATH_PREFIX) for s in data['sweeps']):
            raise ValueError("Missing joint calibration state for scoring")
        return data, None
    if error := bootstrap_state_error(path, research_replay=True):
        raise ValueError(error)
    rough, _ = recorded_validation_paths(path, research_replay=True)
    options = recorded_joint_options(path)
    options.pop("precision_mm", None)
    return dict(data, sweeps=rough['sweeps'] + data['sweeps']), options


def split_fit_difference_mm(data, seed, *, joint_options=None):
    """Refit disjoint alternating points from a common seed; largest anchor disagreement."""
    if joint_options is None:
        normalize_dataset_point_roles(data)
    estimates = []
    options = dict(home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM)
    for parity in (0, 1):
        subset = dict(data, sweeps=[dict(s, data_points=[p for p in s['data_points']
                              if p['step_index'] % 2 == parity]) for s in data['sweeps']])
        if joint_options is not None:
            from autocal.design import fit_joint_model
            fit, _ = fit_joint_model(subset, seed, **joint_options)
            estimates.append(fit['anchors'])
            continue
        first = fit_pose_least_squares(subset, seed, fit_home_offsets=True, **options)
        shifted = shift_dataset_home_offsets(subset, first['home_offsets_mm'])
        fit = fit_pose_least_squares(shifted, first['anchors'], fit_home_offsets=False, **options)
        if not (first['success'] and fit['success']):
            return None
        estimates.append(fit['anchors'])
    return float(np.max(np.abs(estimates[0] - estimates[1])))


def scene_stiffness_n(text):
    """The single elastic EA of a scene, or None when cables differ or none is set."""
    values = {float(v) for v in re.findall(r'cablePath:stiffnessPerUnitLength\s*=\s*([-+\d.eE]+)', text)}
    return values.pop() if len(values) == 1 else None


def applied_stiffness_n(applied_parameters):
    """M666 S that autocal applied, or None when it left the configured value."""
    for command in applied_parameters or []:
        if command.startswith('M666'):
            match = re.search(r'\bS([-+\d.eE]+)', command)
            if match:
                return float(match[1])
    return None


def parameter_errors(initial_m669, final_m669, *, truth_mm=None, applied=None, truth_stiffness_n=None):
    """Signed per-parameter errors in the frame accuracy_mm uses."""
    error = anchor_errors(initial_m669, final_m669)
    names = error['names']
    if truth_mm is None:
        diff = np.asarray(error['error_mm'], dtype=float)
    else:
        from autocal.tools.imperfect_machine import convention_frame
        truth = np.asarray(list(truth_mm.values()) if isinstance(truth_mm, dict) else truth_mm, dtype=float)
        fitted = np.asarray(error['fitted_mm'], dtype=float)[:, :truth.shape[1]]
        diff = convention_frame(fitted)[0] - convention_frame(truth)[0]
    result = dict(anchor_errors_mm={name: [round(float(v), 4) for v in row] for name, row in zip(names, diff)})
    fitted = applied_stiffness_n(applied)
    if fitted is not None and truth_stiffness_n:
        result['line_stiffness'] = dict(fitted_n=fitted, truth_n=truth_stiffness_n,
                                        error_pct=round(100 * (fitted - truth_stiffness_n) / truth_stiffness_n, 4))
    return result


def _config_m669(path):
    return next(line.split(';')[0] for line in path.read_text().splitlines()
                if re.match(r'M669\s+A', line))


def fit_iterations(rows):
    """Present joint proposals and previously selected dense estimates in log order."""
    for row in rows:
        if row.get('event') == 'joint_fit':
            checks = row['checks']
            yield dict(iteration=checks['profiled_paths'], num_sweeps=checks['sweeps'],
                       sim_s=row.get('sim_s'), decision='accept' if checks['accepted'] else 'collect',
                       accepted=checks['accepted'], anchor_uncertainty_mm=checks['max_std_mm']), dict(
                           pose_fit_anchors=row['anchors'], pose_fit_rms_mm=checks['rms_mm'],
                           max_std_mm=checks['max_std_mm'])
        elif 'selected_run' in row:
            run = next(r for r in row['runs'] if r['id'] == row['selected_run'])
            yield row, run['metrics']


def _convergence_sim_s(data, rows, truth, *, use_convention_frame=False):
    """Simulated time when the first selected fit reached CONVERGED_MM. num_sweeps counts
    collection units (sweeps or whole sphere meshes); older logs lack it, and each later
    iteration then follows exactly one newly collected unit."""
    fits = [(row, metrics) for row, metrics in fit_iterations(rows) if row.get('accepted', True)]
    if not fits:
        return None
    if use_convention_frame:
        from autocal.tools.imperfect_machine import convention_frame
        truth_ref = convention_frame(truth)[0]
    else:
        truth_ref = truth
    last = fits[-1][0]['iteration']
    for row, metrics in fits:
        anchors = metrics.get('pose_fit_anchors')
        if anchors is None:
            return None
        anchors = np.asarray(anchors)[:, :truth_ref.shape[1]]
        cand = convention_frame(anchors)[0] if use_convention_frame else anchors
        if np.max(np.abs(cand - truth_ref)) <= CONVERGED_MM:
            # One collection unit (sweep or sphere mesh) per iteration.
            groups = measurement_groups(data)
            units = row.get('num_sweeps', len(groups) - (last - row['iteration']))
            times = [p.get('clock_time_ms') for group in groups[:units]
                     for index in group for p in data['sweeps'][index]['data_points']]
            # Before 2026-11-15 points carry only per-collection timestamps.
            return None if None in times else max(times) / 1000
    return None


def benchmark_metrics(dataset, repo_root, *, truth_mm=None, scene=None):
    data, joint = scoring_recording(dataset)
    manifest = json.loads(dataset.with_suffix('.headless').joinpath('manifest.json').read_text())
    rows = [json.loads(line) for line in
            dataset.with_suffix('.full_auto_log.jsonl').read_text().splitlines()]
    initial = manifest.get('firmware_initial', {}).get('M669') or _config_m669(
        repo_root / 'RRF/run/vsd/sys' / manifest['firmware_config'].split('/')[-1])
    final = (manifest.get('firmware_final', {}).get('M669')
             or next((c for c in manifest.get('applied_parameters', []) if c.startswith('M669 ')), None)
             or next(r['m669'] for r in rows if r.get('event') == 'summary'))
    error = anchor_errors(initial, final)
    dimensions = data['dimensions']
    fitted = np.asarray(error['fitted_mm'], dtype=float)[:, :dimensions]
    if truth_mm is not None:
        from autocal.tools.imperfect_machine import convention_frame
        truth_arr = np.asarray(list(truth_mm.values()) if isinstance(truth_mm, dict) else truth_mm, dtype=float)
        truth_frame, _ = convention_frame(truth_arr)
        fitted_frame, _ = convention_frame(fitted)
        accuracy_mm = float(np.max(np.abs(fitted_frame - truth_frame)))
        conv_s = _convergence_sim_s(data, rows, truth_arr, use_convention_frame=True)
    else:
        truth_arr = np.asarray(error['reference_mm'], dtype=float)[:, :dimensions]
        accuracy_mm = error['max_abs_coordinate_mm']
        conv_s = _convergence_sim_s(data, rows, truth_arr)
    try:
        precision = split_fit_difference_mm(data, fitted, joint_options=joint)
    except (KeyError, ValueError, np.linalg.LinAlgError):
        precision = None
    stiffness = scene_stiffness_n(Path(scene).read_text()) if scene is not None else None
    parameters = parameter_errors(initial, final, truth_mm=truth_mm,
                                  applied=manifest.get('applied_parameters'), truth_stiffness_n=stiffness)
    return dict(total_sim_s=manifest.get('simulated_s'), convergence_sim_s=conv_s,
                precision_mm=precision, accuracy_mm=accuracy_mm,
                sweeps=len(measurement_groups(data)), points=sum(len(s['data_points']) for s in data['sweeps']),
                sweep_strategy='joint' if joint is not None else 'dense', stop_reason=manifest.get('stop_reason'),
                wall_s=manifest.get('wall_s'), **parameters)
