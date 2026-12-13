"""PR #205 static fixtures with J, X and a synthetic command clock, no true memory."""
import json
from pathlib import Path
import runpy

import numpy as np

source = Path(__file__).resolve().parent
suite = runpy.run_path(str(source.parent / "session-2026-12-12-autocal-design/challenge.py"))


def traced(seed, fault, adapted):
    rough, profiles, truth = suite["generate"](seed, fault, adapted)
    # The static generator gives one row per point. Make only those rows
    # available to the estimator, with a dwell between paths. Do not invent
    # intervening loads. All of these machines have no motor ripple or memory.
    config = rough["config"]
    config["m666_before_data_collection"].update(J=[200] * 4, X=[40.] * 4)
    commands, angles, times = [], [], []
    for index, sweep in enumerate(rough["sweeps"] + profiles["sweeps"]):
        for j, point in enumerate(sweep["data_points"]):
            command = [None] * 4
            command[point["source_sensor_anchor"]] = point["sensor_force_n"]
            commands.append(command)
            angles.append(point["raw_angles_deg"])
            times.append(1000 * (index * 120 + 8 * j))
            point.update(spool_trace_session="fixture", spool_trace_reads=len(times))
    trace = dict(session_id="fixture", read_count=len(times), read=list(range(len(times))),
                 clock="fixture", time_ms=times, mm_per_degree=config["mm_per_degree"],
                 angles_deg=np.array(angles).T.tolist(), forces_n=list(map(list, zip(*commands))))
    rough["spool_trace"] = profiles["spool_trace"] = [trace]
    return rough, profiles, truth


if __name__ == "__main__":
    suite["run"].__globals__["generate"] = traced
    for i in range(12000, 12032):
        for fault in ("none", "glitch", "early+", "early-", "late+", "late-", "scale"):
            print(json.dumps(suite["run"](i, fault, True), allow_nan=False), flush=True)
