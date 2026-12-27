"""Check the release compiler's Move -> Hangprinter paths, including callbacks."""

from collections import defaultdict
import re

# Allow 256 for the FP exception frame, PendSV and alignment, 256 for
# external helpers (including libm), and leave another 512 bytes unused.
RESERVE = 1024


def read_graph(paths):
    """Join GCC -fcallgraph-info=su files by symbol, retaining local scopes."""
    frames = {}
    calls = defaultdict(set)
    for path in paths:
        for line in path.read_text().splitlines():
            if line.startswith("node:") and "bytes (" in line:
                symbol, label = re.findall(r'"([^"]+)"', line)[:2]
                signature, _, usage = label.split(r"\n")
                frames[symbol] = (signature, usage)
            elif line.startswith("edge:"):
                caller, callee = re.findall(r'"([^"]+)"', line)[:2]
                calls[caller].add(callee)
    return frames, calls


def move_stack(paths, capacity):
    frames, calls = read_graph(paths)

    def find(name):
        matches = [s for s, (signature, _) in frames.items()
                   if signature.split("(")[0].split()[-1] == name and "::<lambda" not in signature]
        if len(matches) != 1:
            raise RuntimeError(f"Expected one stack frame for {name}, found {len(matches)}")
        return matches[0]

    def size(symbol):
        signature, usage = frames[symbol]
        if not usage.endswith("bytes (static)"):
            raise RuntimeError(f"Non-static stack usage for {signature}: {usage}")
        return int(usage.split()[0])

    # The evaluator gets a GCC clone name in the label. Use its symbol.
    evaluators = [s for s in frames if "hp_forward_evaluate_validated" in s]
    callbacks = [s for s, (sig, _) in frames.items()
                 if "HangprinterKinematics::SolveForward(" in sig and "::_FUN(" in sig]
    if len(evaluators) != 1 or len(callbacks) != 1 or "__indirect_call" not in calls[evaluators[0]]:
        raise RuntimeError("Review forward solver callback dispatch in the ARM objects")
    evaluator, callback = evaluators[0], callbacks[0]
    calls[evaluator].add(callback)

    # Count the deepest branch, not the sum of sequential calls. Only the
    # non-Move branch allocates a WithLocalWorkspace frame.
    def deepest(symbol, parents=()):
        if symbol in parents:
            raise RuntimeError(f"Recursive solver call at {symbol}")
        branches = [[]]
        for child in sorted(calls[symbol]):
            if child in frames:
                if frames[child][0].startswith("auto WithLocalWorkspace("):
                    if "xTaskGetCurrentTaskHandle" not in calls[symbol]:
                        raise RuntimeError("Unconditional local workspace in Move path")
                    continue
                branches.append(deepest(child, (*parents, symbol)))
            elif child == "__indirect_call" and symbol in (evaluator, raw):
                # The raw endpoint IsReachable override also has a direct GCC edge.
                continue
            elif not child.startswith(("__aeabi_", "_Z9memcpyu32", "_ZN10Kinematics12RoundToInt32")) and child not in {
                "xTaskGetCurrentTaskHandle", "memcpy", "memset", "sqrt", "fmax", "atan2", "acos", "cos", "sin"
            }:
                raise RuntimeError(f"Review unmeasured solver call from {symbol} to {child}")
        return [symbol, *max(branches, key=lambda branch: sum(map(size, branch)))]

    raw = find("HangprinterKinematics::PlanRawMotorMove")
    results = {}
    for method in ("PlanRawMotorMove", "PlanMove"):
        dispatch = find("Move::" + method)
        if "__indirect_call" not in calls[dispatch]:
            raise RuntimeError(f"Review virtual dispatch in Move::{method}")
        solver = deepest(find("HangprinterKinematics::" + method))
        required = {find("HangprinterKinematics::SolveForces"), find("hp_swivel_length")}
        if method == "PlanRawMotorMove":
            required.update((evaluator, callback, find("HangprinterKinematics::SolveForward")))
        if not required.issubset(solver):
            raise RuntimeError(f"Review changed peak path in {method}: {solver}")
        for hold in (False, True):
            prefix = [find("MoveStart"), find("Move::MoveLoop")]
            if hold:
                prefix.extend([find("DDARing::AddHoldJog"), find("DDARing::InsertBeforeBarrier")])
            prefix.extend([find("DDARing::AddStandardMove"), find("DDA::InitStandardMove"), dispatch])
            for caller, child in zip(prefix, prefix[1:]):
                if child not in calls[caller]:
                    raise RuntimeError(f"Missing planner edge from {caller} to {child}")
            path = prefix + solver
            depth = sum(map(size, path))
            name = method + (" while held" if hold else "")
            results[name] = dict(bytes=depth, headroom=capacity - depth,
                                 path=[dict(function=frames[s][0], bytes=size(s)) for s in path])
            if depth + RESERVE > capacity:
                raise RuntimeError(f"{name} uses {depth} of {capacity} Move stack bytes, "
                                   f"requires {RESERVE} spare. Path: {path}")
    return dict(capacity=capacity, reserve=RESERVE, paths=results)
