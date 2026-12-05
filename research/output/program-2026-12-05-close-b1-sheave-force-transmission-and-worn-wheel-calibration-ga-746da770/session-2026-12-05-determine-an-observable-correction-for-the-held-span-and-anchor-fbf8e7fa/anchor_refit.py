"""One diagnostic refit at prescribed EA and bearing drop. Truth is used only for scoring."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

ROOT = next(parent for parent in Path(__file__).resolve().parents if (parent / 'autocal/pose_fit.py').exists())
sys.path.insert(0, str(ROOT))
from autocal import pose_fit
from autocal.tools.imperfect_machine import convention_frame, nominal_anchors


class InstrumentedFlex:
    """Replace the tension inputs only where the requested instrument is present."""
    def __init__(self, base, proximal, distal):
        self.base, self.proximal, self.distal = base, proximal, distal

    def __getattr__(self, name):
        return getattr(self.base, name)

    def corrected_distance_matrix(self, material, tensions, *, home_distance_mm=None, guy_excess_n=None):
        distal = np.where(np.isfinite(self.distal), self.distal, tensions)
        default_gap = 0. if guy_excess_n is None else guy_excess_n
        gap = np.where(np.isfinite(self.proximal), self.proximal - np.maximum(0., distal), default_gap)
        return self.base.corrected_distance_matrix(material, distal, home_distance_mm=home_distance_mm,
                                                   guy_excess_n=gap)


def observations(dataset, mode):
    config = dataset['config']['m666_before_data_collection']
    u = np.asarray(config['U'])
    radius = np.asarray(config['R']) / 1000
    points = [p for sweep in dataset['sweeps'] for p in sweep['data_points']]
    proximal = np.full((len(points), len(u)), np.nan)
    distal = proximal.copy()
    for i, p in enumerate(points):
        sample = p.get('force_observation') or {}
        for j, motor in enumerate(sample.get('motors', [])):
            assert motor['axis'] == 'ABCDI'[j]
            if mode == 'strand-oracle':
                strands = motor['strands']
                proximal[i,j] = u[j] * sum(s['tension_n'] for s in strands if s['proximal'])
                distal[i,j] = sum(s['tension_n'] for s in strands if s['distal'])
            elif mode == 'top-current' and j == 4 and motor['commanded_torque_nm'] is None:
                # The HP5r uses direct gearing. Negative torque winds. These samples
                # were taken after settling; current omits rotor drag and cogging.
                proximal[i,j] = max(0., -motor['realized_motor_torque_nm'] * u[j] / radius[j])
    return proximal, distal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('truth', type=Path)
    parser.add_argument('mode', choices=['baseline','top-current','strand-oracle'])
    parser.add_argument('--ea-n', type=float, required=True)
    parser.add_argument('--drop-n', type=float, required=True)
    args = parser.parse_args()
    content = args.dataset.read_bytes()
    if args.dataset.suffix == ".gz":
        content = gzip.decompress(content)
    dataset = json.loads(content)
    assert dataset['machine_type'] == 'hangprinter_5_pulley_reduced'
    initial = np.asarray(list(nominal_anchors(dataset['machine_type']).values()))
    proximal, distal = observations(dataset, args.mode)
    if args.mode != 'baseline' and not np.isfinite(proximal).any():
        raise ValueError('No synchronized force observations')
    original = pose_fit.dataset_stretch
    def instrumented(*a, **kw):
        stretch = original(*a, **kw)
        if args.mode != 'baseline':
            stretch['model'] = InstrumentedFlex(stretch['model'], proximal, distal)
        return stretch
    with patch.object(pose_fit, 'dataset_stretch', instrumented):
        fit = pose_fit.fit_pose_least_squares(dataset, initial, fit_home_offsets=True,
                home_offset_prior_sigma_mm=pose_fit.HOME_OFFSET_PRIOR_SIGMA_MM,
                spring_k_multiplier=args.ea_n / dataset['config']['m666_before_data_collection']['S'],
                sheave_friction_n=args.drop_n)
    truth = json.loads(args.truth.read_bytes())['truth_anchors_mm']
    actual, _ = convention_frame([truth[a] for a in 'ABCDI'])
    fitted, _ = convention_frame(fit['anchors'])
    error = fitted - actual
    print(json.dumps(dict(mode=args.mode, ea_n=args.ea_n, drop_n=args.drop_n,
        sha256=hashlib.sha256(content).hexdigest(), sweeps=len(dataset['sweeps']), points=len(proximal),
        instrumented_axis_samples=int(np.isfinite(proximal).sum()), rms_residual_mm=fit['rms_mm'],
        top_z_error_mm=error[-1,2], worst_anchor_mm=max(np.linalg.norm(error,axis=1))), indent=2))

if __name__ == '__main__':
    main()
