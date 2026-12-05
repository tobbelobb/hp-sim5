"""Validate the Physics Completion registry and render all public views."""
import argparse
import json
import math
import re
import subprocess
import sys
from pathlib import Path

from collect_physics_sag import INPUTS, experiment_fingerprint, fingerprint
from physics_dashboard_html import render
from sync_physics_project import STAGES

ROOT = Path(__file__).resolve().parents[1]
REPO = "https://github.com/tobbelobb/hp-sim5"
LAYERS = ("sim", "flex", "fwd", "rrf", "klipper", "autocal")
VALIDATION = ("analytic_reference", "cross_layer_parity", "physical_evidence", "held_out_validation")
MAP_MARKS = {
    "●": "implemented", "◐": "gated", "◇": "diagnostic", "○": "missing",
    "≈": "mitigation", "↗": "interface", "⊘": "exception", "⊘?": "proposed-exception", "—": "not-applicable",
}
CELL_MARK = re.compile(r"(⊘\?|[●◐◇○⊘≈↗—])(?=\s|$)")
CHECK_STATES = {"missing", "partial", "verified", "not-applicable", "unknown"}
EVIDENCE_STATES = {"missing", "indirect", "literature", "measured", "unknown"}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def index(rows, name):
    result = {}
    for row in rows:
        key = row["id"]
        require(key and key not in result, f"duplicate or empty {name} ID {key}")
        result[key] = row
    return result


def file_reference(root, path):
    resolved = (root / path).resolve()
    require(not Path(path).is_absolute() and resolved.is_relative_to(root) and resolved.is_file(),
            f"missing or invalid repository file {path}")


def cell_marks(cell, map_id, layer):
    # The leading mark is required. A second clause can describe a separate
    # capability, e.g. "● cfg; ◐ fit". Keep the prose in the original map row.
    clauses = [clause.strip() for clause in cell.split(";")]
    first = CELL_MARK.match(clauses[0])
    require(first, f"{map_id} {layer}: unknown map mark in {cell!r}")
    marks = {first.group()}
    for clause in clauses[1:]:
        match = CELL_MARK.match(clause)
        if match:
            marks.add(match.group())
        elif re.match(r"[^\w\s`]+(?:\s|$)", clause):
            raise ValueError(f"{map_id} {layer}: unknown map mark in {clause!r}")
    return marks


def implementation_summary(map_ids, coverage):
    summary = {}
    for layer in LAYERS:
        marks = set().union(*(coverage[map_id][layer] for map_id in map_ids))
        summary[layer] = MAP_MARKS[next(iter(marks))] if len(marks) == 1 else "mixed"
    return summary


def map_rows(document):
    overview = document.split("## Overview matrix\n", 1)[1].split("\n## ", 1)[0]
    rows = []
    for line in overview.splitlines():
        if re.match(r"^\| [A-Z]+\d+ \|", line):
            cells = [v.strip() for v in re.split(r"(?<!\\)\|", line.strip("|"))]
            keys = ("id", "name", "evidence", *LAYERS, "tests", "links")
            require(len(cells) == len(keys), f"invalid overview row {cells[0]}")
            rows.append(dict(zip(keys, cells)))
    require(rows, "implementation map overview is empty")
    return index(rows, "map")


def load_registry(root, additional=None):
    def read(name):
        return json.loads((root / "physics" / name).read_text())

    document = (root / "PHYSICS_implementation_map.md").read_text()
    matrix = map_rows(document)
    strategy = (root / "PHYSICS.md").read_text().split("# Physical phenomena\n", 1)[1].split("\n# ", 1)[0]
    phenomena = re.findall(r"^- ([A-Z]+\d+) ", strategy, re.MULTILINE)
    require(len(phenomena) == len(set(phenomena)), "duplicate phenomenon in PHYSICS.md")
    difference = set(phenomena).symmetric_difference(matrix)
    require(not difference, f"PHYSICS.md and overview matrix disagree: {sorted(difference)}")
    coverage = {
        row["id"]: {layer: cell_marks(row[layer], row["id"], layer) for layer in LAYERS}
        for row in matrix.values()
    }
    data = {**read("status.json"), **read("evidence.json"), "history": read("history.json"),
            "map_rows": list(matrix.values())}
    for row in matrix.values():
        row["implementation"] = implementation_summary([row["id"]], coverage)
    if additional:
        data["history"].extend(json.loads(additional.read_text()))
    sources = index(data["sources"], "evidence")
    metrics = index(data["metrics"], "metric")
    packages = index(data["packages"], "package")
    for source in sources.values():
        file_reference(root, source["path"])
        require(source["kind"] and source["scope"], f"unscoped evidence {source['id']}")
    for row in [*packages.values(), *metrics.values()]:
        for field, targets in (("evidence", sources), ("map_ids", matrix)):
            require(row[field] and set(row[field]) <= targets.keys(),
                    f"{row['id']} has missing or unknown {field}: {row[field]}")
    issue_ids = [p["parent_issue"] for p in packages.values()]
    require(len(set(issue_ids)) == len(issue_ids), "packages must have distinct parent issues")
    for p in packages.values():
        require("implementation" not in p, f"{p['id']} implementation is generated from the map")
        p["implementation"] = implementation_summary(p["map_ids"], coverage)
        require(set(p["validation"]) == set(VALIDATION), f"{p['id']} validation dimensions")
        for field, value in p["validation"].items():
            allowed = EVIDENCE_STATES if field == "physical_evidence" else CHECK_STATES
            require(value in allowed, f"{p['id']} invalid {field}: {value}")
        require(all(type(n) is int and n > 0 for n in p["active_prs"]), f"{p['id']} PR references")
        require(p["next_milestone"] and p["owner"] and p["maturity"], f"{p['id']} incomplete assessment")
        require(p["stage"] in STAGES, f"{p['id']} stage")
        require(isinstance(p["parent_issue"], int) and p["parent_issue"] > 0, f"{p['id']} issue")
        file_reference(root, p["work_package"])
        for path in p["tests"]:
            file_reference(root, path)
        for group, prefix in (("exceptions", "EX"), ("open_gaps", "A")):
            for ref in p[group]:
                require(re.fullmatch(prefix + r"\d+", ref) and
                        f'<a id="{ref.lower()}"></a>{ref} |' in document, f"{p['id']} invalid {ref}")
    seen = set()
    for point in data["history"]:
        key = (point["metric"], point["series"], point["commit"], point["fingerprint"], point.get("attempt"))
        require(key not in seen and key[0] in metrics and key[1] and re.fullmatch("[0-9a-f]{40}", key[2]),
                f"duplicate or invalid benchmark point {key}")
        status, value = point["status"], point["value"]
        require(status in {"reported", "passed", "failed", "error"}, f"invalid benchmark status {key}")
        if status == "error":
            require(value is None and point.get("detail"), f"execution error requires a reason and null value {key}")
        else:
            require(type(value) in (int, float) and math.isfinite(value), f"invalid measurement {key}")
        if "exit_code" in point:
            require(type(point["exit_code"]) is int, f"invalid process exit code {key}")
        protocol = point["protocol"]
        require(isinstance(protocol, dict) and protocol and point["fingerprint"] == fingerprint(protocol)
                and point["experiment_fingerprint"] == experiment_fingerprint(point["commit"], protocol),
                f"invalid benchmark fingerprint {key}")
        if point["metric"] == "payload-sag":
            inputs = protocol["inputs_sha256"]
            require(set(INPUTS) <= inputs.keys() and all(
                (digest is None and status == "error") or re.fullmatch(r"[a-f0-9]{64}", digest or "")
                for digest in inputs.values()
            ), f"incomplete sag protocol {key}")
        file_reference(root, point["source"])
        seen.add(key)
    return data


def markdown(data, base):
    lines = ["# Physics Completion", "",
             f"[Motion transform and spaces]({base}Kinematics_spaces_lists.md#the-implemented-motion-transform) · "
             f"[Activation gates, tests and evidence]({base}PHYSICS_implementation_map.md#overview-matrix)", "",
             "## Phenomenon inventory", "",
             "| ID | Phenomenon | Sim | Flex | Fwd | RRF | Klipper | Autocal |",
             "|---|---|---|---|---|---|---|---|"]
    for row in data["map_rows"]:
        cells = [row["id"], row["name"], *(row["implementation"][k] for k in LAYERS)]
        lines.append("| " + " | ".join(cells) + " |")
    lines += ["", "## Work packages", "",
             "| Package | Sim | Flex | Fwd | RRF | Klipper | Autocal | Parity | Physical evidence | Held-out |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for p in data["packages"]:
        vals = [f"[{p['id']} · {p['name']}]({base}{p['work_package']})",
                *(p["implementation"][k] for k in LAYERS),
                *(p["validation"][k] for k in VALIDATION[1:])]
        lines.append("| " + " | ".join(vals) + " |")
    lines += ["", "## Current work", ""]
    for p in data["packages"]:
        lines.append(f"- [#{p['parent_issue']}]({REPO}/issues/{p['parent_issue']}) "
                     f"**{p['id']}** · {p['stage']} · {p['owner']} · {p['next_milestone']}")
    lines += ["", "## Scientific baselines", "", "| Metric | Reported reference | Direction | Evidence |",
              "|---|---|---|---|"]
    sources = index(data["sources"], "source")
    for m in data["metrics"]:
        refs = ", ".join(f"[{s}]({base}{sources[s]['path']})" for s in m["evidence"])
        lines.append(f"| {m['name']} | {m['baseline']} | {m['direction']} | {refs} |")
    lines += ["", "## Benchmark history", "", "| Series | Revision | Measurement | Outcome | Experiment |", "|---|---|---|---|---|"]
    metrics = index(data["metrics"], "metric")
    for p in data["history"]:
        sha = p["commit"]
        reading = "No measurement" if p["value"] is None else f"{p['value']:g} {metrics[p['metric']]['unit']}"
        lines.append(f"| {p['series']} · {metrics[p['metric']]['name']} | "
                     f"[{sha[:8]}]({REPO}/commit/{sha}) | [{reading}]({base}{p['source']}) | {p['status']} | `{p['experiment_fingerprint'][:12]}` |")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "physics")
    parser.add_argument("--additional-history", type=Path)
    parser.add_argument("--revision", help="full source commit for standalone links (defaults to HEAD)")
    args = parser.parse_args()
    data = load_registry(ROOT, args.additional_history)
    base = "../"
    if args.output_dir.resolve() != ROOT / "physics":
        revision = args.revision or subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
        require(re.fullmatch(r"[a-f0-9]{40}", revision), "standalone source revision must be a full Git SHA")
        data["revision"] = revision
        base = f"{REPO}/blob/{revision}/"
    outputs = {"dashboard.json": json.dumps(data, ensure_ascii=False, indent=2) + "\n",
               "dashboard.md": markdown(data, base), "dashboard.html": render(data, REPO, base)}
    for name, content in outputs.items():
        path = args.output_dir / name
        if args.check:
            require(path.exists() and path.read_text() == content, f"stale {name}; regenerate dashboard")
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError, IndexError, TypeError) as error:
        sys.exit(f"Physics Completion: {error}")
