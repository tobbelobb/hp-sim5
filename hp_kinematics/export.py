"""Reproduce the two self-contained firmware distributions of hp_kinematics."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

LIBRARY = Path(__file__).resolve().parent
DESTINATIONS = {
    "rrf": Path("RRF/ReprapFirmware/src/Movement/Kinematics"),
    "klipper": Path("klipper/klippy/chelper"),
}
RRF_NAMES = {"swivel_pulley.h": "SwivelPulley.h", "forward_workspace.h": "ForwardWorkspace.h"}


def headers(target):
    """The shipped filenames and precision are part of each adapter's API."""
    files = {}
    for path in sorted((LIBRARY / "include").glob("*.h")):
        name, data = path.name, path.read_bytes()
        if target == "rrf":
            name = RRF_NAMES.get(name, name)
            for original, installed in RRF_NAMES.items():
                data = data.replace(f'#include "{original}"'.encode(), f'#include "{installed}"'.encode())
        elif name == "line_transforms.h":
            # Keep the existing chelper ABI without touching other numeric types.
            declaration = b"typedef float hp_line_scalar;"
            if data.count(declaration) != 1:
                raise ValueError(f"{path}: expected one hp_line_scalar declaration")
            data = data.replace(declaration, b"typedef double hp_line_scalar;")
        files[name] = data
    return files


def distribution(target):
    files = headers(target)
    receipt = {
        "version": (LIBRARY / "VERSION").read_text().strip(),
        "sha256": {name: hashlib.sha256(data).hexdigest() for name, data in files.items()},
    }
    return files, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode()


def export(target, *, root, stage=None, write=False):
    files, receipt = distribution(target)
    if stage is not None:
        directory = stage / target
        record = directory / "hp_kinematics.json"
    else:
        directory = root / DESTINATIONS[target]
        record = root / "hp_kinematics" / "distributions" / f"{target}.json"
        adapter = "HangprinterKinematics.cpp" if target == "rrf" else "kin_winch.c"
        if not (directory / adapter).is_file():
            raise FileNotFoundError(f"{directory / adapter} missing. Initialize the {target} submodule.")
    outputs = {directory / name: data for name, data in files.items()}
    outputs[record] = receipt
    valid = True
    for path, data in outputs.items():
        if path.is_symlink():
            raise ValueError(f"Expected a self-contained file, found symlink {path}")
        if path.is_file() and path.read_bytes() == data:
            continue
        if stage is None and not write:
            print(f"{target}: missing or stale {path}", file=sys.stderr)
            valid = False
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
    return valid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", nargs="?", choices=[*DESTINATIONS, "all"], default="all")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="compare pinned copies and receipts (default)")
    mode.add_argument("--stage", type=Path, help="write standalone include directories under this path")
    mode.add_argument("--write", action="store_true", help="update managed files in initialized firmware checkouts")
    args = parser.parse_args()
    targets = DESTINATIONS if args.target == "all" else [args.target]
    try:
        results = [export(target, root=LIBRARY.parent, stage=args.stage, write=args.write) for target in targets]
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if not all(results):
        parser.exit(1, "Edit hp_kinematics/include and run .venv/bin/python hp_kinematics/export.py --write\n")


if __name__ == "__main__":
    main()
