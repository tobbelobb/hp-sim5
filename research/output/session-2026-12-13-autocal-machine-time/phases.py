"""Partition simulated seconds using events in complete current collector logs."""
import json
from pathlib import Path
import re
import sys


def phases(path):
    total = json.loads((path / "result.json").read_text())["machine_s"]
    setup = active = None
    collected = rejected = 0.0
    for line in (path / "sweeps.full_auto.log").read_text().splitlines():
        match = re.match(r"\s*[\d.]+s\s+([\d.]+)s\s+\|\s*(.*)", line)
        if not match:
            continue
        time, event = float(match[1]), match[2]
        if re.match(r"Sweep \d+/\d+:", event):
            assert active is None, path
            active = time
            if setup is None:
                setup = time
        elif event.startswith("Collected "):
            collected += time - active
            active = None
        elif event.startswith("; rejected unmeasurable sweep"):
            rejected += time - active
            active = None
    assert active is None and setup is not None, path
    return setup, collected, rejected, total - setup - collected - rejected


if __name__ == "__main__":
    rows = []
    for path in sorted(Path(sys.argv[1]).glob("*/result.json")):
        row = phases(path.parent)
        rows.append(row)
        print(path.parent.name, *(round(x, 1) for x in row))
    print("Total", *(round(sum(column), 1) for column in zip(*rows)))
