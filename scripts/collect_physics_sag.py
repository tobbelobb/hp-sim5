"""Append one successful COPacabana test to an ordered JSON history."""
import argparse
import json
from pathlib import Path
import subprocess

SOURCE = "src/wasm/cable_solver/tests/darus4614_copacabana.rs"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", type=Path)
    parser.add_argument("history", type=Path)
    args = parser.parse_args()
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    values = json.loads(args.result.read_text())
    rows = json.loads(args.history.read_text()) if args.history.exists() else []
    for pose in ("P0", "P1"):
        row = dict(metric="payload-sag", series=f"COPacabana PlaneA {pose}, blind EA v1",
                   commit=revision, value=values[pose], source=SOURCE)
        for previous in rows:
            if all(previous[k] == row[k] for k in ("metric", "series", "commit")):
                if previous != row:
                    raise ValueError(f"Different measurement already recorded for {pose} on {revision}")
                break
        else:
            rows.append(row)
    data = json.dumps(rows, indent=2, allow_nan=False) + "\n"
    args.history.write_text(data)


if __name__ == "__main__":
    main()
