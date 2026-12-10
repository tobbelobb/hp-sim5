"""Combine repeated timings, diagnostic phases and matched physical samples."""
import argparse
import json
import math
import re
import statistics
from pathlib import Path

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("raw", type=Path)
p.add_argument("out", type=Path)
args = p.parse_args()
raw = args.raw


def load(path):
    return json.loads(path.read_text())


def errors(before, after):
    assert [before[k] for k in ("machine", "scene", "commands", "dt", "steps")] == [
        after[k] for k in ("machine", "scene", "commands", "dt", "steps")
    ]
    first = before["ticks"]
    second = after["ticks"]
    assert len(first) == len(second) > 0
    worst = {}
    for key in first[0].keys() - {"step"}:
        samples = []
        for a, b in zip(first, second, strict=True):
            assert a["step"] == b["step"]
            samples.extend((abs(x - y), a["step"], x, y)
                           for x, y in zip(a[key], b[key], strict=True))
        if samples:
            absolute, step, a, b = max(samples)
            worst[key] = {"peak": absolute, "rms": math.sqrt(statistics.mean(d*d for d, *_ in samples)),
                          "step": step, "baseline": a, "candidate": b}
    return worst


def counts(path, key):
    lines = path.read_text().splitlines() if path.exists() else []
    matches = [re.search(rf"^{key} (\[[0-9, ]+\])$", line) for line in lines]
    arrays = [json.loads(m[1]) for m in matches if m]
    return [sum(entries) for entries in zip(*arrays)] if arrays else []


runs = {}
for path in sorted(raw.glob("*.json")):
    if re.fullmatch(r"(base|adaptive|direct|coupled|warm|sor)-[123]-hp[345]-(logo|probe)", path.stem):
        record = load(path)
        assert not record.pop("ticks")
        runs[path.stem] = record
        block = counts(path.with_suffix(".log"), "BLOCK")
        if block:
            record["block_attempts_accepted_sweeps"] = block

out = {"workloads": {}, "runs": runs, "pretension": {}, "stress": {}, "paired": {}}
for path in sorted(raw.glob("paired-*.json")):
    record = load(path)
    for clock in ("wallMs", "nativeMs"):
        speeds = [x["baseline"][clock] / x["candidate"][clock] for x in record["pairs"]]
        record[clock + "_speedup"] = {"median": statistics.median(speeds), "min": min(speeds), "max": max(speeds)}
    out["paired"][path.stem.removeprefix("paired-")] = record
for path in sorted(raw.glob("pretension-*.json")):
    out["pretension"][path.stem.removeprefix("pretension-")] = load(path)
stress_path = raw / "stress-base.json"
if stress_path.exists():
    stress = load(stress_path)
    ref = load(raw / "stress-64.json") if (raw / "stress-64.json").exists() else None
    for path in sorted(raw.glob("stress-*.json")):
        result = load(path)
        key = path.stem.removeprefix("stress-")
        out["stress"][key] = {
            "wallMs": result["wallMs"], "nativeMs": result["nativeMs"],
            "digest": result["digest"], "iterations": result["iterations"],
            "artifact": result["artifact"], "scene": result["scene"],
            "commands": result["commands"],
            "sample_error": errors(stress, result),
            "against_64": errors(ref, result) if ref is not None and key != "64" else None,
        }
for machine in ("hp3", "hp4", "hp5"):
    for workload in ("logo", "probe"):
        name = f"{machine}-{workload}"
        row = out["workloads"][name] = {"timing": {}, "sample_error": {}}
        profile = counts(raw / f"profile-{name}.log", "PHASE")
        if profile:
            ticks, engine, advances, pre, constraint, post, solves, rows, joints, calls, first, sweeps, transport = profile
            row["profile"] = {
                "ticks": ticks, "advances": advances, "branch_solves": solves, "rows_per_solve": rows / solves,
                "segments_per_solve": joints / solves, "row_calls": calls,
                "native_ms": engine / 1e6,
                "wall_ms": load(raw / f"profile-{name}.json")["wallMs"],
                "native_fractions": {"pre": pre/engine, "row_sweeps": sweeps/engine, "first_sweep": first/engine,
                                     "transport": transport/engine, "other_constraints": (constraint-sweeps-transport)/engine,
                                     "post": post/engine, "step_overhead": (engine-pre-constraint-post)/engine},
                "upper_bound_if_all_after_first_sweeps_removed": engine / (engine-sweeps+first),
            }
        for variant in ("base", "direct", "adaptive", "coupled", "warm", "sor"):
            reports = [v for k, v in runs.items() if k.startswith(variant+"-") and k.endswith(name)]
            if reports:
                assert len({r["digest"] for r in reports}) == 1, (name, variant, "Repeat drift")
                assert len({r["commands"] for r in reports}) == 1
                row["timing"][variant] = {key: statistics.median(r[key] for r in reports) for key in ("nativeMs","wallMs")}
                row["timing"][variant]["digest"] = reports[0]["digest"]
                row["timing"][variant]["n"] = len(reports)
        baseline = row["timing"].get("base")
        if baseline:
            for timing in row["timing"].values():
                timing["native_speedup"] = baseline["nativeMs"] / timing["nativeMs"]
                timing["world_speedup"] = baseline["wallMs"] / timing["wallMs"]
                timing["same_digest"] = timing["digest"] == baseline["digest"]
        base_path = raw / f"samples-base-{name}.json"
        if base_path.exists():
            base_samples = load(base_path)
            n_components = len(base_samples["ticks"][0]["position_m"])
            row["base_position_range_m"] = [
                max(t["position_m"][i] for t in base_samples["ticks"])
                - min(t["position_m"][i] for t in base_samples["ticks"])
                for i in range(n_components)
            ]
            ref_path = raw / f"samples-64-{name}.json"
            ref = load(ref_path) if ref_path.exists() else None
            for variant in ("direct", "adaptive", "coupled", "warm", "sor", "half", "64",
                            "tuned-0.0001", "tuned-0.001", "tuned-0.01",
                            "adaptive-tuned-0.0001", "adaptive-tuned-0.001", "adaptive-tuned-0.01"):
                path = raw / f"samples-{variant}-{name}.json"
                if path.exists():
                    sample = load(path)
                    row["sample_error"][variant] = {
                        "errors": errors(base_samples, sample), "digest": sample["digest"],
                        "iterations": sample["iterations"], "wallMs": sample["wallMs"],
                        "against_64": errors(ref, sample) if ref is not None and variant != "64" else None,
                        "nativeMs": sample["nativeMs"], "block_counts": counts(path.with_suffix(".log"), "BLOCK")
                    }
args.out.write_text(json.dumps(out, indent=2, sort_keys=True) + "\n")
