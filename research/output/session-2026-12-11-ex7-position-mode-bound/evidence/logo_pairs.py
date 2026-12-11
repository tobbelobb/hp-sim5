"""Paired effector displacement that motor losses cause in the logo prints.

Each traced print (`logo_accuracy.mjs --trace`) stores the effector position
after every 2 ms step as little-endian float64 x, y, z in metres. The runs of
one machine and drive mode execute the same commands, so step i is the same
instant in each. The displacement a loss setting causes is its trace minus the
lossless trace, step by step. Nothing is fitted or removed: a steady offset
counts in full and is also reported on its own.

    python3 logo_pairs.py TRACE_DIR > logo_pairs.jsonl

TRACE_DIR holds `{hp3,hp4}_{open,closed}_{none,catalog,stress,10x}.bin`.
"""
import itertools
import json
import os
import sys

import numpy as np

directory = sys.argv[1]


def load(key):
    return np.fromfile(os.path.join(directory, f'{key}.bin'), dtype='<f8').reshape(-1, 3)


for machine, mode in itertools.product(['hp4', 'hp3'], ['open', 'closed']):
    base = load(f'{machine}_{mode}_none')
    for losses in ['catalog', 'stress', '10x']:
        run = load(f'{machine}_{mode}_{losses}')
        assert run.shape == base.shape, (machine, mode, losses, run.shape, base.shape)
        d = run - base
        size = np.linalg.norm(d, axis=1)
        mean = d.mean(axis=0)
        print(json.dumps({
            'machine': machine, 'mode': mode, 'losses': losses, 'steps': len(d),
            'rms_um': float(np.sqrt(np.mean(size ** 2)) * 1e6),
            'p95_um': float(np.percentile(size, 95) * 1e6),
            'max_um': float(size.max() * 1e6),
            'max_step': int(size.argmax()),
            'mean_offset_um': [float(x * 1e6) for x in mean],
            'mean_offset_size_um': float(np.linalg.norm(mean) * 1e6),
            'rms_horizontal_um': float(np.sqrt(np.mean(d[:, 0] ** 2 + d[:, 1] ** 2)) * 1e6),
            'rms_vertical_um': float(np.sqrt(np.mean(d[:, 2] ** 2)) * 1e6),
        }))
