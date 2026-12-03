"""SpoolStack against SpoolEnd when the replay sees every n-th physics step, as encoder reads do.

Runs the parity trajectory (autocal/tests/spool_end_trajectory.mjs) and replays it at step
resolution and at every 5th, 15th and 30th step, each read winding at the tension the previous
read reported. Prints the worst error against the simulator's material and the largest correction.

usage: read_sampling.py
"""
import json
import subprocess

import numpy as np

from autocal.flex import FlexModel, spool_trace_corrections

for flattening, initial in ((1e-5, 0.0), (2e-5, 20.0)):
    out = subprocess.run(["node", "autocal/tests/spool_end_trajectory.mjs", str(flattening), str(initial)],
                         check=True, capture_output=True, text=True).stdout
    run = json.loads(out.splitlines()[-1])
    geom, stored, tension = np.array(run["rows"]).T
    radius_mm = run["radius"] * 1000.0
    model = FlexModel.from_m666({"S": run["stiffness"], "U": [1.0], "N": [1.0], "R": [radius_mm],
                                 "K": flattening * 1000.0 * radius_mm, "V": 1, "T": [initial]}, num_axes=1)
    lengths = (geom[0] - geom) * 1000.0
    truth = (stored[0] - stored) * 1000.0 - lengths
    print(f"K {flattening:g} m/N, T {initial:g} N: tension {tension.min():.1f}-{tension.max():.1f} N, "
          f"|correction| max {np.abs(truth).max():.2f} mm")
    for every in (1, 5, 15, 30):
        reads = np.arange(0, len(lengths), every)
        tensions = np.r_[np.nan, tension[reads][:-1]]
        corr = spool_trace_corrections(model, lengths[reads, None], tensions[:, None], np.arange(1, len(reads) + 1))
        print(f"  every {every:2d} steps: max error {np.abs(corr[:, 0] - truth[reads]).max():.3g} mm")
