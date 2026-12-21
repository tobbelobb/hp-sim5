"""Extract a bounded print inspection trace from a local hp-sim-3d RRD."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import signal
import sys
import tempfile

import numpy as np
from rerun.chunk import RrdReader


def channel(path):
    parts = path.strip('/').split('/')
    if len(parts) == 2 and parts[0] in ('contact', 'extrusion_lengths'):
        return parts[1], parts[0], 'Scalars:scalars', 2 if parts[0] == 'contact' else 1
    if parts[:2] == ['world', 'machines'] and len(parts) >= 4:
        suffix = '/'.join(parts[3:])
        if suffix == 'effector':
            return parts[2], 'effector', 'Transform3D:translation', 3
        if suffix in ('tool_points/tip', 'extrusions/deposits'):
            return parts[2], parts[-1], 'Points3D:positions', 3


def sample(rows, limit, also=()):
    if len(rows) <= limit:
        return rows
    # Retain short peaks, low points and endpoints, even for long jobs.
    keep = np.r_[rows.argmin(axis=0), rows.argmax(axis=0)]
    if len(also):
        keep = np.r_[keep, np.minimum(len(rows)-1, np.searchsorted(rows[:, 0], also))]
    return rows[np.unique(np.r_[keep, np.linspace(0, len(rows)-1, limit, dtype=int)])]


def preview(path):
    reader = RrdReader(path)
    stores = list(reader.recordings())
    if len(stores) != 1:
        raise ValueError('Select a file containing a single recording.')
    chunks = reader.stream(store=stores[0]).filter(
        content=['/world/machines/**', '/contact/**', '/extrusion_lengths/**'],
        has_timeline='sim_time',
        components=['Points3D:positions', 'Transform3D:translation', 'Scalars:scalars'])
    traces = defaultdict(lambda: defaultdict(list))
    count = 0
    for chunk in chunks:
        match = channel(str(chunk.entity_path))
        if not match:
            continue
        machine, name, field, width = match
        batch = chunk.to_record_batch()
        if field not in batch.column_names or not len(batch):
            continue
        times = batch.column('sim_time').cast('int64').to_numpy()
        data = batch.column(field)
        sizes = data.value_lengths().to_numpy()
        if data.null_count or (name != 'deposits' and np.any(sizes != (width if width < 3 else 1))):
            raise ValueError('Unexpected print channel layout.')
        values = data.flatten()
        if width == 3:
            values = values.flatten()
        values = values.to_numpy().reshape(-1, width)
        count += len(values)
        if count > 18000000 or len(traces) > 32:
            raise ValueError('Recording exceeds the small preview limits. Use Rerun.')
        if name == 'deposits':
            times = np.repeat(times, sizes)
        generation = batch.column('scene_generation').to_numpy() if 'scene_generation' in batch.column_names else None
        if generation is not None and np.any(generation != generation[0]):
            raise ValueError('Select a single scene generation in Rerun.')
        key = (machine, int(generation[0]) if generation is not None else None)
        traces[key][name].append(np.column_stack((times, values)))

    tracks = []
    limit = 80000 // max(1, len(traces))
    for (machine, generation), columns in traces.items():
        def rows(name):
            if name not in columns:
                return np.empty((0, 4))
            a = np.concatenate(columns.pop(name))
            if not np.isfinite(a).all():
                raise ValueError('Non-finite samples in recording.')
            return a[a[:, 0].argsort(kind='stable')]

        def pack(a, also=()):
            result = sample(a, limit, also).copy()
            result[:, 0] *= 1e-9
            return result.round(8).tolist()

        kind = 'tip' if 'tip' in columns else 'effector'
        positions = rows(kind)
        if not len(positions):
            continue
        deposits = rows('deposits')
        inferred = False
        if not len(deposits) and kind == 'tip' and 'extrusion_lengths' in columns:
            feed = rows('extrusion_lengths')
            deposits = positions[np.isin(positions[:, 0], feed[feed[:, 1] > 0, 0])]
            inferred = True
        forces = rows('contact')
        peak_times = forces[forces[:, 1:].argmax(axis=0), 0] if len(forces) else ()
        tracks.append(dict(machine=machine, generation=generation, kind=kind,
                           path=pack(positions, peak_times), deposits=pack(deposits), inferred=inferred,
                           contact=pack(forces), samples=len(positions)))
    if not tracks:
        raise ValueError('No hp-sim-3d tool or effector samples found.')
    return dict(version=1, tracks=tracks)


def _handle_termination(signum, _frame):
    raise SystemExit(128 + signum)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, _handle_termination)
    signal.signal(signal.SIGINT, _handle_termination)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', help='Local .rrd file or - for stdin')
    args = parser.parse_args()
    if args.recording == '-':
        with tempfile.NamedTemporaryFile(suffix='.rrd') as f:
            while block := sys.stdin.buffer.read(1024 * 1024):
                f.write(block)
            f.flush()
            result = preview(Path(f.name))
    else:
        result = preview(Path(args.recording))
    json.dump(result, sys.stdout, separators=(',', ':'), allow_nan=False)
