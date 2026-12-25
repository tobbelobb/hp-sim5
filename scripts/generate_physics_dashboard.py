"""Validate the Physics Completion registry and render all public views."""
import argparse
import json
import math
import re
import subprocess
import sys
from pathlib import Path

from collect_physics_measurements import SAG_INPUTS, experiment_fingerprint, fingerprint
from generate_physics_map import MAP_JSON, MAP_MD, render_map
from physics_dashboard_html import render
import physics_dependencies
from physics_map import (EVIDENCE_CLASSES, LAYERS, MAP_MARKS, MODELLED_MARKS, coverage, coverage_counts, evidence_class,
                         gap_references, index, map_gaps, map_rows, phenomena, require)
import physics_progress

ROOT = Path(__file__).resolve().parents[1]
REPO = "https://github.com/tobbelobb/hp-sim5"
PAGES = "https://tobbelobb.github.io/hp-sim5/physics/"
VALIDATION = ("analytic_reference", "cross_layer_parity", "physical_evidence", "held_out_validation")
CHECK_STATES = {"missing", "partial", "verified", "not-applicable", "unknown"}
EVIDENCE_STATES = {"missing", "indirect", "literature", "measured", "unknown"}
PACKAGE_FIELDS = {"id", "name", "map_ids", "validation", "exceptions", "open_gaps", "tests", "evidence", "work_package",
                  "milestones"}
OPTIONAL_PACKAGE_FIELDS = set()
# The overview lines at the top of each work package file. They are rendered on the dashboard card.
SUMMARY_FIELDS = ("Established", "Remaining")
SUMMARY_LENGTH = 160
PLOT_TITLE_LENGTH = 80
PLOT_NOTE_LENGTH = 280
PLAIN_PLOT_TERMS = frozenset({"CI", "ISO", "PlaneA"})
EVIDENCE_LABELS = ("with real-data evidence", "with literature evidence only", "without physical evidence")
VALIDATION_LABELS = {"analytic_reference": "analytic reference", "cross_layer_parity": "cross-layer parity",
                     "physical_evidence": "physical evidence", "held_out_validation": "held-out validation"}
STATE_WORDS = {"verified": "verified", "partial": "partial", "missing": "missing", "unknown": "unknown",
               "indirect": "indirect", "literature": "from literature", "measured": "measured"}


def file_reference(root, path):
    resolved = (root / path).resolve()
    require(not Path(path).is_absolute() and resolved.is_relative_to(root) and resolved.is_file(),
            f"missing or invalid repository file {path}")


def repository_path(root):
    """Paths a milestone may touch: anything in the checkout, or inside a submodule that is not checked out."""
    modules = [line.split("=", 1)[1].strip() for line in (root / ".gitmodules").read_text().splitlines()
               if line.strip().startswith("path")] if (root / ".gitmodules").is_file() else []

    def ok(path):
        target = root / path
        if not target.resolve().is_relative_to(root.resolve()):
            return False
        if target.exists():
            return True
        # A submodule that is not checked out (as in CI) cannot be inspected.
        module = next((m for m in modules if path == m or path.startswith(m + "/")), None)
        return module is not None and not any((root / module).glob("*"))
    return ok


def coverage_confidence(ids, marks, classes):
    """Per layer, the modelled phenomena split by the strength of their physical evidence."""
    return {layer: {kind: sum(1 for pid in ids if pid in marks and marks[pid][layer] & MODELLED_MARKS
                              and classes[pid] == kind) for kind in EVIDENCE_CLASSES}
            for layer in LAYERS}


def check_plain_words(data, phenomenon_names, warnings):
    """Titles people read should explain their codes: a glossary entry, a phenomenon ID or a gap ID.
    Plain wording is an editorial goal, so unexplained codes only warn."""
    glossary = {}
    for entry in data.get("glossary", []):
        require(set(entry) == {"term", "means"} and entry["term"].strip() and entry["means"].strip(),
                f"glossary entry needs term and means: {entry}")
        require(entry["term"] not in glossary, f"duplicate glossary term {entry['term']}")
        glossary[entry["term"]] = entry["means"].strip()
    terms = {**{pid: f"{pid}: {name}" for pid, name in phenomenon_names.items()}, **glossary}
    known = set(terms) | {gap["id"] for gap in data["dependencies"]["gaps"]}
    texts = [(f"{p['id']}/{m['id']} title", m["title"]) for p in data["packages"] for m in p["milestones"]]
    texts += [(f"gap {gap['id']} title", gap["title"]) for gap in data["gaps"]]
    plot_known = known | PLAIN_PLOT_TERMS
    for where, text in texts:
        unexplained = physics_dependencies.jargon(text, known)
        if unexplained:
            warnings.append(f"{where} uses {unexplained}; consider plain words or a status.json glossary entry")
    for metric in data["metrics"]:
        items = [(f"metric {metric['id']}", metric)] + [
            (f"view {metric['id']}/{view['id']}", view) for view in metric.get("views", [])
        ]
        for where, obj in items:
            title = obj.get("title")
            if title is not None:
                unexplained = physics_dependencies.jargon(title, plot_known)
                if unexplained:
                    warnings.append(f"{where} title uses {unexplained}; consider plain words or a status.json glossary entry")
    return terms


def implementation_summary(map_ids, marks_by_id):
    summary = {}
    for layer in LAYERS:
        marks = set().union(*(marks_by_id[map_id][layer] for map_id in map_ids))
        summary[layer] = MAP_MARKS[next(iter(marks))] if len(marks) == 1 else "mixed"
    return summary


def package_label(package):
    return "/".join(package["map_ids"])


def work_package_summary(root, path):
    """Read the Established and Remaining lines that open a work package."""
    text = (root / path).read_text()
    summary = {}
    for field in SUMMARY_FIELDS:
        lines = re.findall(rf"^\*\*{field}:\*\* *(.+?) *$", text, re.MULTILINE)
        require(len(lines) == 1, f"{path} needs exactly one '**{field}:**' line")
        plain = re.sub(r"\[([^\]]+)\]\([^)]*\)", r"\1", lines[0]).replace("`", "")
        require(len(plain) <= SUMMARY_LENGTH,
                f"{path} {field} line has {len(plain)} characters; keep it under {SUMMARY_LENGTH}")
        summary[field.lower()] = plain
    return summary


def evidence_summary(validation):
    """One sentence from the validation states, grouped by state."""
    groups = {}
    for field in VALIDATION:
        state = validation[field]
        if state != "not-applicable":
            groups.setdefault(STATE_WORDS[state], []).append(VALIDATION_LABELS[field])
    order = ("verified", "measured", "from literature", "partial", "indirect", "missing", "unknown")
    parts = []
    for word in order:
        names = groups.get(word)
        if names:
            joined = names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1]
            parts.append(f"{joined} {word}")
    text = "; ".join(parts) or "not applicable"
    return text[0].upper() + text[1:] + "."


def load_registry(root, additional=None):
    def read(name):
        return json.loads((root / "physics" / name).read_text())

    document = (root / "PHYSICS_implementation_map.md").read_text()
    matrix = map_rows(document)
    ids = phenomena((root / "PHYSICS.md").read_text())
    difference = set(ids).symmetric_difference(matrix)
    require(not difference, f"PHYSICS.md and overview matrix disagree: {sorted(difference)}")
    marks = coverage(matrix)
    gaps_in_map = map_gaps(document)
    map_gap_ids = set(gaps_in_map)
    status = read("status.json")
    unknown = set(status) - {"packages", "gaps", "glossary"}
    require(not unknown, f"status.json has unknown top-level fields {sorted(unknown)}")
    require(isinstance(status.get("gaps"), list), "status.json needs a 'gaps' list naming every map gap and exception")
    classes = {row["id"]: evidence_class(row["evidence"], row["id"]) for row in matrix.values()}
    data = {**status, **read("evidence.json"), "history": read("history.json"),
            "map_rows": list(matrix.values()), "coverage": coverage_counts(ids, marks),
            "coverage_confidence": coverage_confidence(ids, marks, classes)}
    for row in matrix.values():
        for ref, _ in gap_references(row):
            require(ref in map_gap_ids, f"{row['id']} unknown map gap {ref}")
        row["implementation"] = implementation_summary([row["id"]], marks)
        row["evidence_class"] = classes[row["id"]]
    for path in ([additional] if isinstance(additional, Path) else additional or []):
        data["history"].extend(json.loads(path.read_text()))
    sources = index(data["sources"], "evidence")
    metrics = index(data["metrics"], "metric")
    packages = index(data["packages"], "package")
    for source in sources.values():
        file_reference(root, source["path"])
        require(source["kind"] and source["scope"], f"unscoped evidence {source['id']}")
    for row in [*packages.values(), *metrics.values()]:
        for field, targets in (("evidence", sources), ("map_ids", matrix)):
            # Robustness tests inject disturbances that are deliberately not phenomena.
            optional = field == "map_ids" and row.get("track") == "robustness"
            require((row[field] or optional) and set(row[field]) <= targets.keys(),
                    f"{row['id']} has missing or unknown {field}: {row[field]}")
    for metric in metrics.values():
        require(metric.get("track") in (None, *physics_progress.TRACKS), f"{metric['id']} unknown track")
        for where, obj in [(metric["id"], metric)] + [
            (f"{metric['id']}/{view['id']}", view) for view in metric.get("views", [])
        ]:
            if obj.get("title") is not None:
                title = str(obj["title"]).strip()
                require(0 < len(title) <= PLOT_TITLE_LENGTH,
                        f"{where} title has {len(title)} characters; keep human-facing plot titles to 1-{PLOT_TITLE_LENGTH}")
            if obj.get("note") is not None:
                note = str(obj["note"]).strip()
                require(0 < len(note) <= PLOT_NOTE_LENGTH,
                        f"{where} note has {len(note)} characters; keep human-facing plot notes to 1-{PLOT_NOTE_LENGTH} "
                        "(put technical detail in scope)")
    for p in packages.values():
        fields = set(p)
        require(PACKAGE_FIELDS <= fields, f"{p['id']} missing fields {sorted(PACKAGE_FIELDS - fields)}")
        for generated in ("implementation", "summary"):
            require(generated not in fields, f"{p['id']} {generated} is generated from the map and work package")
        unknown = fields - PACKAGE_FIELDS - OPTIONAL_PACKAGE_FIELDS
        require(not unknown, f"{p['id']} unknown fields {sorted(unknown)}")
        p["implementation"] = implementation_summary(p["map_ids"], marks)
        require(set(p["validation"]) == set(VALIDATION), f"{p['id']} validation dimensions")
        for field, value in p["validation"].items():
            allowed = EVIDENCE_STATES if field == "physical_evidence" else CHECK_STATES
            require(value in allowed, f"{p['id']} invalid {field}: {value}")
        file_reference(root, p["work_package"])
        p["summary"] = {**work_package_summary(root, p["work_package"]),
                        "evidence": evidence_summary(p["validation"])}
        for path in p["tests"]:
            file_reference(root, path)
        for group, prefix in (("exceptions", "EX"), ("open_gaps", "A")):
            for ref in p[group]:
                require(ref in map_gap_ids and ref.startswith(prefix), f"{p['id']} invalid {ref}")
    # Milestones, their states and needs; readiness, blocking and mm ranking are derived.
    data["dependencies"] = physics_dependencies.analyse(packages, data["gaps"], gaps_in_map, repository_path(root),
                                                        sources=sources)
    data["warnings"] = data["dependencies"].pop("warnings")
    data["terms"] = check_plain_words(data, {row["id"]: row["name"] for row in matrix.values()}, data["warnings"])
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
        if "inputs_sha256" in protocol or point["metric"] == "payload-sag":
            inputs = protocol["inputs_sha256"]
            required = set(SAG_INPUTS) if point["metric"] == "payload-sag" else set()
            require(inputs and required <= inputs.keys() and all(
                (digest is None and status == "error") or re.fullmatch(r"[a-f0-9]{64}", digest or "")
                for digest in inputs.values()
            ), f"incomplete measurement protocol {key}")
        if "recorded_at" in point:
            require(isinstance(point["recorded_at"], str) and re.fullmatch(
                r"\d{4}-\d\d-\d\dT[\d:]+(Z|[+-]\d\d:\d\d)", point["recorded_at"]), f"invalid record time {key}")
        if "date" in point:
            require(isinstance(point["date"], str) and re.fullmatch(r"\d{4}-\d\d-\d\dT[\d:]+(Z|[+-]\d\d:\d\d)", point["date"]),
                    f"invalid commit date {key}")
        file_reference(root, point["source"])
        seen.add(key)
    return data


def markdown(data, base):
    lines = ["# Physics Completion", "",
             f"[Motion transform and spaces]({base}Kinematics_spaces_lists.md#the-implemented-motion-transform) · "
             f"[Activation gates, tests and evidence]({base}PHYSICS_implementation_map.md#overview-matrix)", "",
             f"Published dashboard with progress plots: {PAGES}", "",
             *physics_dependencies.ready_markdown(index(data["packages"], "package"), data["dependencies"]),
             "## Coverage", "",
             "| Phenomena | Defined | Sim | Flex | Fwd | RRF | Klipper | Autocal |", "|---|---|---|---|---|---|---|---|",
             "| Total | " + " | ".join(str(data["coverage"][k]) for k in ("total", *LAYERS)) + " |",
             *(f"| … {label} | {sum(row['evidence_class'] == kind for row in data['map_rows'])} | "
               + " | ".join(str(data["coverage_confidence"][k][kind]) for k in LAYERS) + " |"
               for kind, label in zip(EVIDENCE_CLASSES, EVIDENCE_LABELS)), "",
             "A layer counts a phenomenon when its overview-matrix cell is implemented (●) or gated (◐). The rows "
             "below split the count by the physical evidence for the phenomenon in the matrix's Evid. column: real "
             "data is measured (M) or fitted to real data (R); simulation (S) alone is not physical evidence. This is "
             "evidence about the phenomenon, not validation of each layer's implementation.", "",
             "## Phenomenon inventory", "",
             "| ID | Phenomenon | Sim | Flex | Fwd | RRF | Klipper | Autocal | Map gaps and exceptions |",
             "|---|---|---|---|---|---|---|---|---|"]
    for row in data["map_rows"]:
        gaps = [f"[{label}]({base}PHYSICS_implementation_map.md#{anchor})" for label, anchor in gap_references(row)]
        cells = [row["id"], row["name"], *(row["implementation"][k] for k in LAYERS), ", ".join(gaps) or "—"]
        lines.append("| " + " | ".join(cells) + " |")
    lines += ["", "## Work packages", "",
             "| Package | Sim | Flex | Fwd | RRF | Klipper | Autocal | Parity | Physical evidence | Held-out |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for p in data["packages"]:
        vals = [f"[{p['id']} · {p['name']}]({base}{p['work_package']})",
                *(p["implementation"][k] for k in LAYERS),
                *(p["validation"][k] for k in VALIDATION[1:])]
        lines.append("| " + " | ".join(vals) + " |")
    lines += ["", "## Work package overview"]
    labels = {p["id"]: package_label(p) for p in data["packages"]}
    for p in data["packages"]:
        summary = p["summary"]
        lines += ["", f"### [{p['name']} · {labels[p['id']]}]({base}{p['work_package']})", "",
                  f"- **Established:** {summary['established']}", f"- **Remaining:** {summary['remaining']}"]
        for term, items in physics_dependencies.card_lines(p, data["dependencies"], labels):
            lines.append(f"- **{term}:** " + "; ".join(text for text, _ in items))
        lines.append(f"- **Evidence:** {summary['evidence']}")
    lines += ["", *physics_dependencies.markdown(index(data["packages"], "package"), data["dependencies"], base)]
    lines += ["", "## Metrics and baselines", "", "| Metric | Reported reference | Direction | Evidence |",
              "|---|---|---|---|"]
    sources = index(data["sources"], "source")
    for m in data["metrics"]:
        refs = ", ".join(f"[{s}]({base}{sources[s]['path']})" for s in m["evidence"])
        lines.append(f"| {m['name']} | {m['baseline']} | {m['direction']} | {refs} |")
    metrics = index(data["metrics"], "metric")
    latest = {}
    for p in data["history"]:
        if metrics[p["metric"]].get("track"):
            latest[(p["metric"], p["series"])] = p
    if latest:
        lines += ["", "## Latest progress measurements", "", "| Metric | Series | Revision | Value | Outcome |",
                  "|---|---|---|---|---|"]
        for (metric, series), p in latest.items():
            reading = "No measurement" if p["value"] is None else f"{p['value']:.4g} {metrics[metric]['unit']}"
            lines.append(f"| {metrics[metric]['name']} | {series} | [{p['commit'][:8]}]({REPO}/commit/{p['commit']}) "
                         f"| {reading} | {p['status']} |")
    lines += ["", "## Package benchmark history", "", "| Series | Revision | Measurement | Outcome | Experiment |", "|---|---|---|---|---|"]
    for p in data["history"]:
        if metrics[p["metric"]].get("track"):
            continue
        sha = p["commit"]
        reading = "No measurement" if p["value"] is None else f"{p['value']:g} {metrics[p['metric']]['unit']}"
        lines.append(f"| {p['series']} · {metrics[p['metric']]['name']} | "
                     f"[{sha[:8]}]({REPO}/commit/{sha}) | [{reading}]({base}{p['source']}) | {p['status']} | `{p['experiment_fingerprint'][:12]}` |")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true",
                        help="validate the registry and render in memory without writing files")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "physics",
                        help="any other directory receives a standalone dashboard.html with pinned source links")
    parser.add_argument("--additional-history", type=Path, action="append", default=[],
                        help="measurements.json from the physics-benchmark-history branch (repeatable)")
    parser.add_argument("--autocal-history", type=Path,
                        help="results.jsonl from the benchmark-history branch")
    parser.add_argument("--coverage-history", action="store_true",
                        help="replay the overview matrix over the first-parent Git history of HEAD")
    parser.add_argument("--revision", help="full source commit for standalone links (defaults to HEAD)")
    parser.add_argument("--dependencies", action="store_true",
                        help="validate the registry and print what can start now, what is blocked and why")
    args = parser.parse_args()
    data = load_registry(ROOT, args.additional_history)
    for warning in data["warnings"]:
        print(f"Physics Completion warning: {warning}", file=sys.stderr)
    if args.dependencies:
        packages = index(data["packages"], "package")
        print("\n".join([*physics_dependencies.ready_markdown(packages, data["dependencies"]),
                         *physics_dependencies.markdown(packages, data["dependencies"], "")]))
        return
    base = "../"
    standalone = args.output_dir.resolve() != ROOT / "physics"
    require(standalone or not (args.additional_history or args.autocal_history or args.coverage_history),
            "history inputs depend on branches outside the commit; write them to another --output-dir")
    if standalone:
        revision = args.revision or subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
        require(re.fullmatch(r"[a-f0-9]{40}", revision), "standalone source revision must be a full Git SHA")
        data["revision"] = revision
        base = f"{REPO}/blob/{revision}/"
    autocal = physics_progress.read_autocal_results(args.autocal_history) if args.autocal_history else None
    coverage_points = physics_progress.coverage_history(ROOT) if args.coverage_history else None
    dates = physics_progress.commit_dates(ROOT) if standalone else lambda c: None
    data["progress"] = physics_progress.build(data, autocal_rows=autocal, coverage=coverage_points,
                                              dates=dates)
    if standalone:
        data["commit_subjects"] = physics_progress.commit_subjects(ROOT, data["progress"])
        data["commit_dates"] = {row["commit"]: date for row in data["history"]
                                if (date := row.get("date") or dates(row["commit"]))}
    outputs = {"dashboard.json": json.dumps(data, ensure_ascii=False, indent=2) + "\n",
               "dashboard.md": markdown(data, base)}
    page = render(data, REPO, base)
    if standalone:
        # The published page. physics/dashboard.html in the repository is a redirect to
        # https://tobbelobb.github.io/hp-sim5/physics/.
        outputs["dashboard.html"] = page
    if args.check:
        if (ROOT / MAP_JSON).is_file():
            require((ROOT / MAP_MD).read_text(encoding="utf-8") == render_map(ROOT),
                    f"{MAP_MD} is out of date with {MAP_JSON}; run scripts/generate_physics_map.py")
        return
    # Generated output is not committed. CI renders it after each merge to main.
    for name, content in outputs.items():
        path = args.output_dir / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError, IndexError, TypeError) as error:
        sys.exit(f"Physics Completion: {error}")
