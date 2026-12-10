"""Parse PHYSICS.md and the overview matrix of PHYSICS_implementation_map.md.

Shared by the dashboard generator and the progress history, which replays the same
parser over earlier revisions of both files.
"""
import re

LAYERS = ("sim", "flex", "fwd", "rrf", "klipper", "autocal")
MAP_MARKS = {
    "●": "implemented", "◐": "gated", "◇": "diagnostic", "○": "missing",
    "≈": "mitigation", "↗": "interface", "⊘": "exception", "⊘?": "proposed-exception", "—": "not-applicable",
}
CELL_MARK = re.compile(r"(⊘\?|[●◐◇○⊘≈↗—])(?=\s|$)")
# A layer counts a phenomenon as modelled when any clause of its cell is implemented or gated.
# Mitigations, diagnostics, external interfaces, exceptions and gaps do not count.
MODELLED_MARKS = {"●", "◐"}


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


def map_rows(document):
    require("## Overview matrix\n" in document, "implementation map has no overview matrix")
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


def gap_references(row):
    """Parse the overview's Links cell, including proposed exceptions."""
    if row["links"] == "—":
        return
    for entry in row["links"].split(","):
        entry = entry.strip()
        if re.fullmatch(r"P\d+", entry):
            continue
        match = re.fullmatch(r"\[((?:A|EX)\d+)\]\(#([a-z]+\d+)\)\??", entry)
        require(match and match[2] == match[1].lower(),
                f"{row['id']} invalid map gap reference {entry!r}")
        yield match[1], match[2]


def phenomena(strategy_document):
    require("# Physical phenomena\n" in strategy_document, "PHYSICS.md has no phenomenon list")
    strategy = strategy_document.split("# Physical phenomena\n", 1)[1].split("\n# ", 1)[0]
    ids = re.findall(r"^- ([A-Z]+\d+) ", strategy, re.MULTILINE)
    require(len(ids) == len(set(ids)), "duplicate phenomenon in PHYSICS.md")
    return ids


def coverage(matrix_rows):
    """{layer: set of marks} per phenomenon ID."""
    return {row["id"]: {layer: cell_marks(row[layer], row["id"], layer) for layer in LAYERS}
            for row in matrix_rows.values()}


def coverage_counts(phenomenon_ids, marks):
    """Phenomena defined in PHYSICS.md, and per layer those the overview matrix marks as modelled."""
    counts = {"total": len(phenomenon_ids)}
    for layer in LAYERS:
        counts[layer] = sum(bool(marks[pid][layer] & MODELLED_MARKS) for pid in phenomenon_ids if pid in marks)
    return counts


# Physical evidence behind a phenomenon, from the overview matrix's Evid. column. M (measured)
# and R (fitted to real data) count as real data; L is literature or analysis; S (simulation)
# is not physical evidence.
EVIDENCE_CLASSES = ("real", "literature", "none")


def evidence_class(cell, map_id):
    letters = {clause.strip()[:1] for clause in re.split(r"[;,]", cell)} & set("MRSL—")
    require(letters, f"{map_id}: unknown evidence label in {cell!r}")
    if letters & {"M", "R"}:
        return "real"
    return "literature" if "L" in letters else "none"


def map_gaps(document):
    """Asymmetry findings (A) and explicit exceptions (EX) of the implementation map, with whether
    the map records them as closed: a finding whose text starts with **Closed, or an approved
    exception (not proposed or provisionally approved)."""
    gaps = {}
    for anchor, label, rest in re.findall(r'^\| <a id="([a-z]+\d+)"></a>((?:A|EX)\d+) \|(.*)$', document, re.MULTILINE):
        if anchor != label.lower():
            continue
        cells = [cell.strip() for cell in re.split(r"(?<!\\)\|", rest.strip().strip("|"))]
        if label.startswith("EX"):
            closed = cells[-1].startswith("Approved")
            heading = cells[0]
        else:
            closed = cells[0].startswith("**Closed")
            bold = re.match(r"\*\*(.+?)\*\*", cells[0])
            heading = bold[1] if bold else cells[0]
            heading = re.sub(r"^Closed [\d-]+: *", "", heading)
        # The map's own heading names a closed gap that has no plain title in the registry.
        heading = heading.strip().rstrip(".").replace("`", "")
        gaps[label] = {"anchor": anchor, "closed": closed, "heading": heading[:1].upper() + heading[1:]}
    return gaps
