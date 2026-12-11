"""Preserve the measured inputs and fit settings of a CI recording without simulator load snapshots."""
import argparse
import json
import lzma
from pathlib import Path


def measured_inputs(value):
    if isinstance(value, list):
        return [measured_inputs(v) for v in value]
    if not isinstance(value, dict):
        return value
    result = {}
    for key, field in value.items():
        if key == "force_observation" and isinstance(field, dict) and field.get("source") == "simulator":
            continue
        if key == "force_readings":
            field = [stream for stream in field if stream["source"] != "simulator"]
        result[key] = measured_inputs(field)
    return result


def recording(directory):
    session = {}
    for key, name in (("rough", "sweeps.rough_bootstrap.json"), ("refined", "sweeps.refining_bootstrap.json"),
                      ("data", "sweeps.json")):
        session[key] = measured_inputs(json.loads((directory / name).read_bytes()))
    with (directory / "sweeps.full_auto_log.jsonl").open() as fh:
        session["fit_settings"] = next(row["runs"][0]["settings"] for line in fh
                                       if (row := json.loads(line)).get("selected_run"))
    return session


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_bytes(lzma.compress(json.dumps(recording(args.directory), separators=(",", ":")).encode()))
