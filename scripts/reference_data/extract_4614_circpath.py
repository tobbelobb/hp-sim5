"""Build portable, home-referenced COPacabana CircPath cases from DaRUS-4614."""
import argparse
import hashlib
import json
import tempfile
from pathlib import Path

import numpy as np

from summarize_4614 import EXPERIMENTS, P0_TAR, dataset_root, load_registration, registration_inputs, read_scope, read_tracker

DEST = Path(__file__).resolve().parents[2] / 'tests/fixtures/reference_data/circpath'
HEADER = ['time_s', *[f'payout_{a}_m' for a in 'ABCDIJLO'],
          *[f'{signal}_{a}_m' for signal in ('target', 'tracker', 'tracker_mean', 'controller_pose') for a in 'xyz'],
          'repeatability_m', *[f'winch_{a}_logged_N' for a in 'ABCDIJLO']]


def landmarks(time, xyz):
    # Descending X through the ISO workspace centre on the positive-Y half-circle.
    x = xyz[:, 0] - 0.0974
    i = np.flatnonzero((x[:-1] > 0) & (x[1:] <= 0) & (xyz[1:, 1] > 0.6))
    return time[i] + (time[i + 1] - time[i]) * x[i] / (x[i] - x[i + 1])


def publication_laps(points):
    """Replicate analyze.py filter_dynamic and path_separation on 100 Hz data."""
    delta = np.diff(points, axis=0)
    moving = points[np.linalg.norm(np.vstack((delta[1], delta)), axis=1) > .001]
    near_start = np.sort(np.argsort(np.linalg.norm(moving - moving[0], axis=1))[:25])
    cuts = np.r_[0, near_start[np.diff(near_start, prepend=1) > 1]]
    return [moving[a:b] for a, b in zip(cuts[:-1], cuts[1:])]


def padded(laps, count):
    # The published code interpolates on integer sample indices, holding the
    # last position when a shorter lap ends. It does not stretch lap duration.
    return np.array([lap[np.minimum(np.arange(count), len(lap) - 1)] for lap in laps])


def publication_metrics(target, tracker):
    # main.py path_accuracy skips the first tracker segment. The author scripts
    # pair available target/measurement segments by zip for accuracy.
    measured = publication_laps(tracker)[1:]
    commanded = publication_laps(target)
    pairs = min(len(measured), len(commanded))
    if pairs < 1 or len(measured) < 2:
        raise ValueError('Insufficient publication-aligned path segments')
    repeated = padded(measured, max(map(len, measured)))
    distance = np.linalg.norm(repeated - repeated.mean(axis=0), axis=2)
    rt = np.max(distance.mean(axis=0) + 3 * distance.std(axis=0, ddof=1))
    count = max(map(len, measured[:pairs] + commanded[:pairs]))
    error = padded(measured[:pairs], count).mean(axis=0) - padded(commanded[:pairs], count).mean(axis=0)
    return dict(accuracy_mm=round(1000 * np.linalg.norm(error, axis=1).max(), 4),
                repeatability_mm=round(1000 * rt, 4), accuracy_pairs=pairs,
                repeatability_segments=len(measured))


def extract(base, dest, rotation, exp, mode, mass):
    scope_path = base / 'robot' / exp / 'CircPath/Export 1.csv'
    tracker_dir = base / 'tracker' / exp
    track_path = tracker_dir / 'CircPath.csv'
    home_path = tracker_dir / 'CircPath_Home_Z600.csv'
    scope = read_scope(scope_path)

    def channels(name, n):
        return np.column_stack([scope[f'{name}[{i}]'] for i in range(n)])

    # Export 1 contains one STD lap or ten APC laps. A common 5.96 s
    # window spans the first revolution before the next APC revolution begins.
    time = scope.t[:597] - scope.t[0]
    if len(time) != 597 or not np.allclose(np.diff(time), .01):
        raise ValueError(f'{exp}: expected 597 consecutive samples at 100 Hz')
    pose = channels('p', 3)[:len(time)]
    target = channels('p_tar', 3)[:len(time)] - P0_TAR
    payout = channels('x', 8)[:len(time)]
    robot_marks = landmarks(time, pose)
    raw, clock = read_tracker(track_path)
    home, _ = read_tracker(home_path)
    xyz = (raw - home.mean(axis=0)) @ rotation.T
    clock -= clock[0]
    marks = landmarks(clock, xyz + P0_TAR)
    if len(robot_marks) != 1 or len(marks) != 10 or not np.allclose(np.diff(clock), .01, atol=.001):
        raise ValueError(f'{exp}: incomplete robot or tracker cycles')
    offsets = marks - robot_marks[0]
    if offsets[0] < 0 or offsets[-1] + time[-1] > clock[-1]:
        raise ValueError(f'{exp}: missing tracker samples at a lap boundary')
    laps = np.array([np.column_stack([np.interp(time + offset, clock, column) for column in xyz.T])
                     for offset in offsets])
    mean = laps.mean(axis=0)
    distances = np.linalg.norm(laps - mean, axis=2)
    repeatability = distances.mean(axis=0) + 3 * distances.std(axis=0, ddof=1)
    rows = np.column_stack((time, payout - payout[0], target, laps[0], mean, pose - P0_TAR, repeatability,
                            channels('f', 8)[:len(time)]))
    if not np.isfinite(rows).all():
        raise ValueError(f'{exp}: nonfinite observations')
    filename = f'{exp}.csv'
    with (dest / filename).open('w', encoding='ascii', newline='\n') as stream:
        np.savetxt(stream, rows, header=','.join(HEADER), comments='', delimiter=',', fmt='%.7f')
    sources = [scope_path, track_path, home_path]
    paper_targets = [channels('p_tar', 3)]
    # data_import.py concatenates all ten exports only for unloaded STD.
    if exp == '20_Std_Load13900':
        for i in range(2, 11):
            path = scope_path.with_name(f'Export {i}.csv')
            extra = read_scope(path)
            paper_targets.append(np.column_stack([extra[f'p_tar[{k}]'] for k in range(3)]))
            sources.append(path)
    paper = publication_metrics(np.vstack(paper_targets), xyz + P0_TAR)
    return dict(id=exp, mode=mode, mass_kg=mass, samples=len(time), tracker_laps=len(laps),
                initial_position_m=(pose[0] - P0_TAR).tolist(),
                initial_winch_force_logged_N=channels('f', 8)[0].tolist(),
                first_clock_offset_s=round(offsets[0], 7), publication_alignment=paper, fixture=filename,
                source_sha256={str(p.relative_to(base)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base', type=Path, default=dataset_root('4614') / 'exp-apc_darus-upload/experiments')
    parser.add_argument('--dest', type=Path, default=DEST)
    args = parser.parse_args()
    args.dest.mkdir(parents=True, exist_ok=True)
    geometry, survey = registration_inputs(args.base / 'tracker')
    if len(survey) != 6:
        raise ValueError(f'Expected six CircPath survey recordings under {geometry.parent.parent}')
    rotation, translation = load_registration(args.base / 'tracker')
    registration = dict(rotation_tracker_to_machine=rotation.tolist(), translation_m=translation.tolist(),
                        source_sha256={str(p.relative_to(args.base)): hashlib.sha256(p.read_bytes()).hexdigest()
                                       for p in [geometry, *survey]})
    # Finish checking every source before replacing any tracked fixture.
    with tempfile.TemporaryDirectory(dir=args.dest) as scratch:
        staging = Path(scratch)
        cases = [extract(args.base, staging, rotation, *experiment) for experiment in EXPERIMENTS]
        publish(args.dest, staging, cases, registration)


def publish(dest, staging, cases, registration):
    # A reader holding the previous manifest may still open any of its CSVs.
    # Content-addressed names let concurrent writers safely share identical bytes.
    files = []
    for case in cases:
        source = staging / case['fixture']
        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        name = f'{source.stem}.{digest}.csv'
        files.append((source, dest / name))
        case['fixture'] = name
    manifest = staging / 'cases.json'
    manifest.write_text(json.dumps(dict(registration=registration, cases=cases),
                                   indent=2, allow_nan=False) + '\n')
    for source, target in files:
        source.replace(target)
    manifest.replace(dest / manifest.name)


if __name__ == '__main__':
    main()
