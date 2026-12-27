"""Cross-compile the actual RRF Hangprinter objects with a board's release flags."""

import argparse
import json
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

if __package__:
    from .rrf_move_stack import move_stack
else:
    from rrf_move_stack import move_stack

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = ROOT / "RRF/ReprapFirmware"
BOARDS = {
    "Duet3Mini5plus": "DUET3MINI",
    "Duet3_MB6HC": "DUET3MB6HC",
    "Duet3_MB6XD": "DUET3MB6XD",
}
UNITS = ("Movement/Kinematics/HangprinterKinematics", "Movement/Kinematics/HangprinterHoming")
PLANNER = ("Movement/Move", "Movement/DDA", "Movement/DDARing", "GCodes/GCodes2",
           "Movement/Kinematics/Kinematics", "Platform/Tasks", "libc/nano-mallocr")

# RRF #9 (73986bc6), Arm GNU 15.2.Rel1. Permanent allocation rounded
# each 396-byte XD DDA up to eight-byte alignment. The new nodes request
# alignof(DDA) explicitly, so their stride is exactly sizeof(DDA).
# Board: (slots, allocated stride, Move, Cartesian, Hangprinter).
BASELINE = {
    "Duet3Mini5plus": (40, 232, 7120, 976, 11960),
    "Duet3_MB6HC": (120, 408, 18408, 7536, 11968),
    "Duet3_MB6XD": (120, 400, 15380, 7536, 11968),
}


def movement_storage(board, layout, capacity):
    """Estimate live default storage, including fresh nano-malloc chunk headers."""
    slots, stride, move, cartesian, hangprinter = BASELINE[board]
    if layout["slots"] != slots:
        raise RuntimeError(f"Review changed default queue depth on {board}")
    # Header + alignment padding per allocation on 32-bit RRF. Move and the
    # selected kinematics are heap objects. DDAs use the permanent allocator.
    overhead = 8
    before = 4096 + slots * stride + move + 2 * overhead
    common = capacity + slots * layout["dda"] + layout["move"] + 2 * overhead
    history = slots * layout["transition"] + layout["rings"] * overhead
    result = dict(common=common, history=history)
    for name, old, new, limit in (
        ("cartesian", before + cartesian, common + layout["cartesian"], -40 * slots),
        ("hangprinter", before + hangprinter, common + layout["kinematics"] + history, 32),
    ):
        result[name] = dict(baseline=old, bytes=new, delta=new - old)
        if new - old > limit:
            raise RuntimeError(f"{board} {name} storage changed by {new - old} bytes, limit {limit}")
    return result


# Read target sizeof values from the symbol table. This object never gets linked.
PROBE = """
#include <Movement/Kinematics/HangprinterKinematics.h>
#include <Movement/Move.h>
#include <Movement/Kinematics/CoreKinematics.h>

extern "C" {
unsigned char hp_size_kinematics[sizeof(HangprinterKinematics)];
unsigned char hp_size_state[sizeof(hp_physics_state)];
unsigned char hp_size_dda[sizeof(DDA)];
unsigned char hp_size_transition[sizeof(hp_physics_move_transition)];
unsigned char hp_size_move[sizeof(Move)];
unsigned char hp_size_cartesian[sizeof(CoreKinematics)];
unsigned char hp_size_rings[NumMovementSystems];
unsigned char hp_size_slots[InitialDdaRingLength * NumMovementSystems];
unsigned char hp_size_task_base[sizeof(TaskBase)];
#if HANGPRINTER_DUAL_CAN
unsigned char hp_dual_can;
#endif
}
"""


def output(command):
    return subprocess.check_output(command, cwd=FIRMWARE, text=True)


def commands(board, directory, libraries, planner):
    # Ask the checked-out firmware Makefile for its real compile commands.
    # Avoid touching its build trees or executing its version and link recipes.
    units = UNITS + PLANNER if planner else UNITS
    targets = [directory / "src" / f"{name}.o" for name in units]
    dry_run = output(["make", "--no-print-directory", "--dry-run", "V=1",
                      f"{BOARDS[board]}_BUILD_DIR={directory}", f"LIBRARIES_DIR={libraries}",
                      "CROSS_COMPILE=arm-none-eabi-", *targets])
    result = {}
    for line in dry_run.splitlines():
        if line.startswith(("arm-none-eabi-g++ ", "arm-none-eabi-gcc ")):
            args = shlex.split(line)
            obj = Path(args[args.index("-o") + 1])
            required = {"-c", "-fstack-usage", "-Werror", "-Wdouble-promotion", "-Wundef"}
            if obj not in targets or not required.issubset(args):
                raise RuntimeError(f"Unexpected RRF object command in {board}: {line}")
            result[obj] = args
    if set(result) != set(targets):
        raise RuntimeError(f"Could not find all requested RRF object rules for {board}")
    return [(obj, result[obj]) for obj in targets]


def stack_frames(path):
    frames = []
    for line in path.read_text().splitlines():
        location, size, kind = line.split("\t")
        # GCC's source:line:column precedes a C++ signature containing colons.
        signature = re.sub(r"^.*?:\d+:\d+:", "", location)
        frames.append(dict(function=signature, bytes=int(size), kind=kind))
    return sorted(frames, key=lambda row: row["bytes"], reverse=True)


def measure_layout(prefix, args, directory):
    source = directory / "layout.cpp"
    source.write_text(PROBE)
    obj = directory / "layout.o"
    command = args.copy()
    command[command.index("-o") + 1] = str(obj)
    command[command.index("src/Movement/Kinematics/HangprinterKinematics.cpp")] = str(source)
    subprocess.run(command, cwd=FIRMWARE, check=True)
    symbols = output([prefix + "nm", "--defined-only", "-S", "--radix=d", obj])
    sizes = {name: int(size) for size, name in re.findall(r"^\d+\s+(\d+)\s+\w\s+hp_size_(\w+)$",
                                                           symbols, re.MULTILINE)}
    if set(sizes) != {"kinematics", "state", "dda", "transition", "task_base",
                      "move", "cartesian", "rings", "slots"}:
        raise RuntimeError("Could not read the target layout from the probe object")
    return sizes, "hp_dual_can" in symbols


def check_board(board, prefix, libraries, planner, allocator=False):
    with tempfile.TemporaryDirectory(prefix="hp-board-") as temp:
        directory = Path(temp)
        objects = {}
        for obj, args in commands(board, directory, libraries, planner):
            args[0] = prefix + args[0].removeprefix("arm-none-eabi-")
            if planner:
                args.append("-fcallgraph-info=su")
            obj.parent.mkdir(parents=True, exist_ok=True)
            subprocess.run(args, cwd=FIRMWARE, check=True)
            if obj.stem == "HangprinterKinematics":
                layout, dual_can = measure_layout(prefix, args, directory)
            fields = output([prefix + "size", "-B", obj]).splitlines()[-1].split()
            objects[obj.stem] = dict(text=int(fields[0]), data=int(fields[1]), bss=int(fields[2]),
                                     frames=stack_frames(obj.with_suffix(".su")))
        for unit, name in (("HangprinterKinematics", "PlanMove"), ("HangprinterHoming", "ContinueHoming")):
            present = any(f"HangprinterKinematics::{name}(" in f["function"] for f in objects[unit]["frames"])
            if present != (name == "PlanMove" or dual_can):
                raise RuntimeError(f"Unexpected {name} availability for {board}")
        report = dict(layout=layout, dual_can=dual_can, objects=objects)
        if planner:
            # Task<N> contains TaskBase followed by the uint32_t stack. Read
            # the real object so shrinking the firmware allocation trips CI.
            symbols = output([prefix + "nm", "-CS", "--radix=d", directory / "src/Movement/Move.o"])
            task = re.search(r"^\d+\s+(\d+)\s+B Move::moveTask$", symbols, re.MULTILINE)
            if not task:
                raise RuntimeError(f"Missing Move task in {board}")
            capacity = int(task[1]) - layout["task_base"]
            report["move_stack"] = move_stack((directory / "src").rglob("*.ci"), capacity)
            report["storage"] = movement_storage(board, layout, capacity)
            if allocator:
                if __package__:
                    from .rrf_allocator import check_allocator
                else:
                    from rrf_allocator import check_allocator
                report["allocator"] = check_allocator(directory, prefix, layout)
        return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=BOARDS, action="append", help="repeat to select boards, default all")
    parser.add_argument("--planner", action="store_true", help="also check the planner, allocator and Move stack")
    parser.add_argument("--allocator", action="store_true", help="emulate allocation boundaries (implies --planner)")
    parser.add_argument("--prefix", default="arm-none-eabi-", help="cross-tool path up to and including the last dash")
    parser.add_argument("--libraries", type=Path, default=FIRMWARE.parent, help="directory containing RRF's libraries")
    parser.add_argument("--json", type=Path, help="write the full object and stack-frame report")
    args = parser.parse_args()
    args.planner = args.planner or args.allocator
    libraries = args.libraries.resolve()
    prefix = str(Path(args.prefix).resolve()) if "/" in args.prefix else args.prefix
    try:
        version = output([prefix + "g++", "--version"]).splitlines()[0]
        print(version)
        results = {}
        for board in args.board or BOARDS:
            info = check_board(board, prefix, libraries, args.planner, args.allocator)
            results[board] = info
            print(f"{board}  " + "  ".join(f"{key}={value}" for key, value in info["layout"].items()))
            if args.planner:
                for name in ("cartesian", "hangprinter"):
                    cost = info["storage"][name]
                    print(f'  {name}: {cost["bytes"]} bytes ({cost["delta"]:+} vs RRF #9)')
                stack = info["move_stack"]
                for name, path in stack["paths"].items():
                    print(f'  {name}: {path["bytes"]}/{stack["capacity"]} bytes, {path["headroom"]} spare')
            for name, obj in info["objects"].items():
                largest = max((f["bytes"] for f in obj["frames"]), default=0)
                print(f'  {name}  text={obj["text"]}  data={obj["data"]}  bss={obj["bss"]}  largest frame={largest}')
        if args.json:
            args.json.write_text(json.dumps(dict(compiler=version, boards=results), indent=2) + "\n")
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"RRF board check failed: {error}\n")


if __name__ == "__main__":
    main()
