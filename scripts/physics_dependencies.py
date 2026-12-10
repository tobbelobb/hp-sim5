"""Work-package milestones, the dependencies between them and how important each one is.

Milestones live in physics/status.json under each package. Each has a state that people and
agents maintain (done, open or deferred), the map gaps it helps close and the milestones it needs.
Optionally it lists the files it will likely change, and whether it is a maintainer decision. The
gap registry in status.json gives every open map gap and exception a plain title and an importance
from 1 (minor) to 5 (critical). Everything else is derived here: whether an open milestone is ready
(every need done) or blocked, which needs are satisfied, what each unfinished milestone holds up,
its importance, and which ready milestones may clash because they change the same files.

Importance sums the distinct open gaps a milestone helps close, directly or through open work that
waits on it. Each gap counts once, so splitting work into more milestones does not raise it. Ties go
to the milestone with more open work waiting on it. Deferred work lends nothing until it resumes.

Scientific consistency is enforced: unknown IDs, cycles, done work with unfinished needs, open gaps
without a package and a milestone. Planning and editorial quality only warns: unexplained codes in
titles, missing files, and open milestones that serve no open gap.

Ready means the results a milestone needs exist. It does not mean two ready milestones can safely
run at the same time: ready milestones that list overlapping files are flagged. Listing no shared
file does not prove independence.
"""
import posixpath
from html import escape
import re

from physics_map import require

STATES = ("done", "open", "deferred")
# Derived from the state and the needs. "ready" and "blocked" refine "open".
STATUS_LABELS = {"done": "Done", "ready": "Ready", "blocked": "Blocked", "deferred": "Deferred"}
MILESTONE_FIELDS = {"id", "title", "state"}
OPTIONAL_MILESTONE_FIELDS = {"gaps", "needs", "touches", "decision"}
GAP_FIELDS = {"id", "title"}
OPTIONAL_GAP_FIELDS = {"importance", "why"}
MILESTONE_ID = re.compile(r"[a-z0-9]+(?:-[a-z0-9]+)*")
TITLE_LENGTH = 80
GAP_TITLE_LENGTH = 70
IMPORTANCE = {5: ("Critical", "Can make a normal setup give wrong results today."),
              4: ("High", "A known error of millimetres, or it blocks a main accuracy goal."),
              3: ("Medium", "A real error or blind spot in some setups."),
              2: ("Low", "A small, bounded or unknown effect that mainly needs evidence."),
              1: ("Minor", "Needs only a recorded decision or a tidy-up.")}
IMPORTANCE_NOTE = ("Each gap has an importance from 1 (minor) to 5 (critical). A milestone scores every open gap it "
                   "helps close, directly or through open work that waits on it, counting each gap once. Ties go to "
                   "the milestone that more open work waits on. Deferred work adds nothing until it resumes.")
DECISION_NOTE = ("A maintainer decision. An agent can gather evidence and recommend, but only the maintainer decides.")
READY_NOTE = ("Ready means every input is done. It does not mean two ready milestones can safely run at the same "
              "time: they may change the same files.")
# Words that need an explanation: two capitals (EA, HP5r), a capital and a digit (M569), or an underscore.
JARGON = re.compile(r"(?<![\w/.])(?=[\w./²·-]*(?:[A-Z][\w.²·-]*[A-Z]|[A-Z]\d|_))[\w./²·-]*\w")


def package_label(package):
    return "/".join(package["map_ids"])


def resolve(reference, package_id):
    """'PKG/milestone' names a milestone in any package; a bare ID names one in the same package."""
    return reference if "/" in reference else f"{package_id}/{reference}"


def gap_word(gap):
    return "Exception" if gap.startswith("EX") else "Gap"


def gap_label(gaps):
    """'Gap A16', 'Gaps A5 · A7' or 'Gap A1 · Exception EX7'."""
    parts = []
    for word in ("Gap", "Exception"):
        mine = [g for g in gaps if gap_word(g) == word]
        if mine:
            parts.append(f"{word}{'s' if len(mine) > 1 else ''} " + " · ".join(mine))
    return " · ".join(parts)


def overlap(a, b):
    """Shared files of two 'touches' lists; a directory overlaps every file inside it."""
    shared = []
    for x in a:
        for y in b:
            x0, y0 = canonical(x), canonical(y)
            if x0 == y0 or y0.startswith(x0 + "/"):
                shared.append(y0)
            elif x0.startswith(y0 + "/"):
                shared.append(x0)
    return sorted(set(shared))


def canonical(path):
    """One spelling per repository path: 'autocal/./pose_fit.py' and 'autocal/pose_fit.py/' are the same file."""
    path = posixpath.normpath(path.strip()) if path.strip() else ""
    return "" if path == "." else path


def jargon(text, known):
    """Words in text that look like codes or abbreviations and have no explanation."""
    return [word for word in JARGON.findall(text) if word not in known]


def check_gaps(registry, map_gaps):
    """The gap registry: an entry with a plain title and an importance for every open map gap or
    exception. Closed gaps need no entry; their map heading names them."""
    gaps = {}
    for entry in registry:
        fields = set(entry)
        require(GAP_FIELDS <= fields and not fields - GAP_FIELDS - OPTIONAL_GAP_FIELDS,
                f"gap entry needs id and title, optionally importance and why: {entry}")
        gid = entry["id"]
        require(gid in map_gaps, f"gap registry names {gid}, which is not a gap or exception in the map")
        require(gid not in gaps, f"duplicate gap {gid}")
        title = entry["title"].strip()
        require(title and len(title) <= GAP_TITLE_LENGTH, f"gap {gid} title must be 1-{GAP_TITLE_LENGTH} characters")
        closed = map_gaps[gid]["closed"]
        # A gap closed in the map keeps its entry as it was; its importance no longer counts.
        require(closed or entry.get("importance") in IMPORTANCE, f"open gap {gid} needs an importance from 1 to 5")
        gaps[gid] = {"id": gid, "title": title, "importance": 0 if closed else entry["importance"],
                     "why": entry.get("why", "").strip(), **map_gaps[gid]}
    missing = [gid for gid, gap in map_gaps.items() if gid not in gaps and not gap["closed"]]
    missing.sort(key=lambda g: (g.startswith("EX"), int(re.sub(r"\D", "", g))))
    require(not missing, f"open map gaps {missing} need an entry with a title and importance in the status.json gaps list")
    for gid, gap in map_gaps.items():
        gaps.setdefault(gid, {"id": gid, "title": gap["heading"], "importance": 0, "why": "", **gap})
    return gaps


def check(packages, gaps, path_ok=lambda path: True, warnings=None):
    """Validate milestones and their needs. Return milestones by 'PKG/id' in registry order."""
    warnings = [] if warnings is None else warnings
    milestones = {}
    listed = set()
    for package in packages.values():
        items = package.get("milestones")
        require(isinstance(items, list) and items, f"{package['id']} needs a non-empty milestones list")
        for item in items:
            fields = set(item)
            require(MILESTONE_FIELDS <= fields, f"{package['id']} milestone missing {sorted(MILESTONE_FIELDS - fields)}: {item}")
            unknown = fields - MILESTONE_FIELDS - OPTIONAL_MILESTONE_FIELDS
            require(not unknown, f"{package['id']}/{item['id']} unknown milestone fields {sorted(unknown)}")
            key = f"{package['id']}/{item['id']}"
            require(MILESTONE_ID.fullmatch(item["id"]), f"{key} milestone ID must be lowercase words joined by '-'")
            require(key not in milestones, f"duplicate milestone {key}")
            title = item["title"].strip()
            require(title and len(title) <= TITLE_LENGTH,
                    f"{key} title must be 1-{TITLE_LENGTH} characters; details belong in the work package")
            require(item["state"] in STATES, f"{key} invalid state {item['state']!r}; use one of {', '.join(STATES)}")
            for gap in item.get("gaps", []):
                require(gap in gaps, f"{key} unknown map gap {gap}")
            require(len(set(item.get("gaps", []))) == len(item.get("gaps", [])), f"{key} lists a gap twice")
            require(item.get("decision", False) in (True, False), f"{key} decision must be true or false")
            # Missing: scope not yet known. []: no existing file expected to change. Paths: possible conflicts.
            touches = item.get("touches")
            require(touches is None or isinstance(touches, list), f"{key} touches must be a list of repository paths")
            paths = []
            for path in touches or []:
                require(isinstance(path, str) and canonical(path) and not posixpath.isabs(path)
                        and canonical(path) != ".." and not canonical(path).startswith("../"),
                        f"{key} touches invalid repository path {path!r}")
                paths.append(canonical(path))
                if item["state"] == "open" and not path_ok(canonical(path)):
                    warnings.append(f"{key} touches {path}, which does not exist; update or remove it")
            milestones[key] = {**item, "key": key, "package": package["id"],
                               "touches": None if touches is None else paths}
        # Every outstanding gap and exception of the package has unfinished work that addresses it.
        for gap in [*package.get("open_gaps", []), *package.get("exceptions", [])]:
            require(not gaps[gap]["closed"], f"{package['id']} lists {gap}, which the map records as closed")
            listed.add(gap)
            require(any(gap in item.get("gaps", []) and item["state"] != "done" for item in items),
                    f"{package['id']} has no unfinished milestone for {gap}; add one, or close the gap in the map "
                    "once evidence meets its acceptance criteria")
    # The graph is exhaustive: every open gap belongs to a package that plans work for it.
    unowned = [gid for gid, gap in gaps.items() if not gap["closed"] and gid not in listed]
    require(not unowned, f"open map gaps {unowned} belong to no work package; list them in a package's "
                         "open_gaps or exceptions with a milestone")
    for key, item in milestones.items():
        seen = set()
        for need in item.get("needs", []):
            require(isinstance(need, dict) and set(need) == {"milestone", "provides"} and need["provides"].strip(),
                    f"{key} need requires 'milestone' and 'provides': {need}")
            target = resolve(need["milestone"], item["package"])
            require(target in milestones and target != key, f"{key} needs unknown milestone {need['milestone']}")
            require(target not in seen, f"{key} needs {target} twice")
            seen.add(target)
            require(item["state"] != "done" or milestones[target]["state"] == "done",
                    f"{key} is done but needs unfinished {target}; reopen it or finish {target}")
    done, active = set(), []

    def visit(key):
        require(key not in active, "milestone dependency cycle: " + " -> ".join([*active, key]))
        if key in done:
            return
        active.append(key)
        for need in milestones[key].get("needs", []):
            visit(resolve(need["milestone"], milestones[key]["package"]))
        active.pop()
        done.add(key)

    for key in milestones:
        visit(key)
    return milestones


def analyse(packages, gap_registry, map_gaps, path_ok=lambda path: True):
    """The dependency view shared by the HTML page, the Markdown snapshot and dashboard.json."""
    warnings = []
    gaps = check_gaps(gap_registry, map_gaps)
    milestones = check(packages, gaps, path_ok, warnings)
    nodes = {}
    for key, item in milestones.items():
        needs = []
        for need in item.get("needs", []):
            source = resolve(need["milestone"], item["package"])
            needs.append({"milestone": source, "provides": need["provides"].strip(),
                          "satisfied": milestones[source]["state"] == "done",
                          "other_package": milestones[source]["package"] != item["package"]})
        if item["state"] == "open":
            # A deferred need blocks like any other unfinished one.
            status = "blocked" if any(not n["satisfied"] for n in needs) else "ready"
        else:
            status = item["state"]
        nodes[key] = {"key": key, "package": item["package"], "id": item["id"], "title": item["title"].strip(),
                      "state": item["state"], "status": status, "gaps": item.get("gaps", []), "needs": needs,
                      "touches": item["touches"], "decision": item.get("decision", False)}
    order = list(nodes)
    dependents = {key: [] for key in nodes}
    for key, node in nodes.items():
        for need in node["needs"]:
            dependents[need["milestone"]].append(key)

    def downstream(key, found):
        for after in dependents[key]:
            if after not in found and nodes[after]["state"] != "done":
                found.add(after)
                downstream(after, found)
        return found

    # Graph column: 0 when done, otherwise one more than the deepest unfinished need.
    step = {}

    def depth(key):
        if key not in step:
            node = nodes[key]
            unfinished = [n["milestone"] for n in node["needs"] if not n["satisfied"]]
            step[key] = 0 if node["status"] == "done" else 1 + max((depth(k) for k in unfinished), default=0)
        return step[key]

    for key, node in nodes.items():
        node["step"] = depth(key)
        finished = node["state"] == "done"
        # Everything that waits on this milestone, directly or through others.
        node["downstream"] = [] if finished else sorted(downstream(key, set()), key=order.index)
        # Open milestones whose only unfinished need is this one: they become ready when it is done.
        node["unblocks"] = [] if finished else [
            after for after in dependents[key] if nodes[after]["state"] == "open"
            and all(n["satisfied"] or n["milestone"] == key for n in nodes[after]["needs"])]
        node["own_gaps"] = [] if finished else [g for g in node["gaps"] if gaps[g]["importance"]]
        node["own_importance"] = sum(gaps[g]["importance"] for g in node["own_gaps"])
    for key, node in nodes.items():
        # Open work waiting on it, and the open gaps that work adds. Each gap counts once.
        waiting = [k for k in node["downstream"] if nodes[k]["state"] == "open"]
        node["waiting"] = len(waiting)
        later = dict.fromkeys(g for k in waiting for g in nodes[k]["own_gaps"] if g not in node["own_gaps"])
        node["later_gaps"] = list(later)
        node["importance_from"] = [k for k in waiting if set(nodes[k]["own_gaps"]) & later.keys()]
        node["importance"] = node["own_importance"] + sum(gaps[g]["importance"] for g in later)
        if node["state"] == "open" and not node["importance"]:
            warnings.append(f"{key} helps close no open gap; list the gap it serves, or remove it")

    def rank(key):
        node = nodes[key]
        return (-node["importance"], -node["waiting"], -len(node["unblocks"]), order.index(key))

    ready = sorted((key for key, node in nodes.items() if node["status"] == "ready"), key=rank)
    for key in ready:
        nodes[key]["clashes"] = [{"milestone": other, "paths": shared} for other in ready if other != key
                                 and (shared := overlap(nodes[key]["touches"] or [], nodes[other]["touches"] or []))]
    bottlenecks = sorted((key for key, node in nodes.items() if node["status"] != "done" and node["downstream"]), key=rank)
    satisfied = [{"milestone": key, "provides": need["provides"], "source": need["milestone"]}
                 for key, node in nodes.items() for need in node["needs"] if need["satisfied"]]
    gap_view = []
    for gid, gap in gaps.items():
        mine = [key for key, node in nodes.items() if gid in node["gaps"]]
        gap_view.append({**gap, "milestones": sorted(mine, key=rank),
                         "done": sum(nodes[k]["state"] == "done" for k in mine),
                         "packages": sorted({nodes[k]["package"] for k in mine}, key=list(packages).index)})
    gap_view.sort(key=lambda g: (g["closed"], -g["importance"], g["id"].startswith("EX"), int(re.sub(r"\D", "", g["id"]))))
    return {
        "milestones": list(nodes.values()),
        "ready": ready,
        "blocked": sorted((key for key, node in nodes.items() if node["status"] == "blocked"), key=rank),
        "waiting_on_other_packages": [key for key in sorted(nodes, key=rank) if nodes[key]["status"] != "done" and any(
            n["other_package"] and not n["satisfied"] for n in nodes[key]["needs"])],
        "deferred": sorted((key for key, node in nodes.items() if node["status"] == "deferred"), key=rank),
        "bottlenecks": bottlenecks,
        "satisfied": satisfied,
        "gaps": gap_view,
        "warnings": warnings,
    }


def lane_order(packages, view):
    """Packages that provide results to others come first; ties go to the most important work."""
    order = list(packages)
    upstream = {pid: set() for pid in order}
    weight = {pid: 0 for pid in order}
    for node in view["milestones"]:
        weight[node["package"]] = max(weight[node["package"]], node["importance"])
        for need in node["needs"]:
            source = need["milestone"].split("/", 1)[0]
            if source != node["package"]:
                upstream[node["package"]].add(source)
    order.sort(key=lambda pid: -weight[pid])
    placed = []
    while len(placed) < len(order):
        # Any cross-package cycles (milestones may still be acyclic) fall back to importance order.
        candidates = [pid for pid in order if pid not in placed and upstream[pid] <= set(placed)]
        placed.append(candidates[0] if candidates else next(pid for pid in order if pid not in placed))
    return placed


def card_lines(package, view, labels):
    """Ready and Waiting on lines for a package card: (term, [(text, linked package or None)])."""
    nodes = {n["key"]: n for n in view["milestones"]}
    mine = [nodes[k] for k in view["ready"] if nodes[k]["package"] == package["id"]]
    lines = []
    if mine:
        lines.append(("Ready", [(n["title"], None) for n in mine]))
    waiting = {}
    for node in view["milestones"]:
        if node["package"] != package["id"] or node["status"] in ("done", "deferred"):
            continue
        for need in node["needs"]:
            if need["other_package"] and not need["satisfied"]:
                waiting.setdefault((need["provides"], need["milestone"]), None)
    if waiting:
        lines.append(("Waiting on", [(f"{provides} from {labels[nodes[source]['package']]}"
                                      + (" (deferred)" if nodes[source]["status"] == "deferred" else ""),
                                      nodes[source]["package"]) for provides, source in waiting]))
    return lines


def _impact(node, name, nodes):
    """'Makes ready: …; N waiting on it' for an unfinished milestone."""
    parts = []
    if node["unblocks"]:
        parts.append("makes ready: " + "; ".join(name(k) for k in node["unblocks"]))
    if node["downstream"]:
        deferred = sum(nodes[k]["status"] == "deferred" for k in node["downstream"])
        parts.append(f"{len(node['downstream'])} waiting on it" + (f", {deferred} of them deferred" if deferred else ""))
    return parts


def importance_text(node, nodes, gaps):
    """Plain explanation of a milestone's importance score."""
    if node["state"] == "done":
        return "Done"
    lines = [f"Importance {node['importance']}"]
    if node["own_gaps"]:
        lines.append("Its own gaps: " + ", ".join(f"{g} adds {gaps[g]['importance']}" for g in node["own_gaps"]))
    else:
        lines.append("No open gap of its own")
    if node["later_gaps"]:
        lines.append("Gaps of work waiting on it: " + ", ".join(f"{g} adds {gaps[g]['importance']}" for g in node["later_gaps"]))
    if node["waiting"]:
        lines.append(f"{node['waiting']} open milestone{'s' if node['waiting'] > 1 else ''} wait on it")
    lines.append("Each gap counts once.")
    return "\n".join(lines)


# --- Markdown -------------------------------------------------------------------------------

def _mermaid_id(key):
    return re.sub(r"[^A-Za-z0-9]", "_", key)


def ready_split(view):
    """Ready work an agent can take, and ready maintainer decisions, both most important first."""
    nodes = {n["key"]: n for n in view["milestones"]}
    return ([k for k in view["ready"] if not nodes[k]["decision"]], [k for k in view["ready"] if nodes[k]["decision"]])


def ready_markdown(packages, view):
    """The ready list for the top of the snapshot and the --dependencies printout."""
    nodes = {n["key"]: n for n in view["milestones"]}
    work, decisions = ready_split(view)
    lines = ["## Ready to work on", "", "Most important first. " + IMPORTANCE_NOTE, "", READY_NOTE, ""]
    if decisions:
        lines += ["### Needs your decision", "", DECISION_NOTE, ""]
        lines += [f"- {nodes[k]['importance']} · {nodes[k]['title']} ({gap_label(nodes[k]['gaps'])}) `{k}`" for k in decisions]
        lines.append("")
    if not work:
        return lines + ["Nothing else: every other open milestone waits for another.", ""]
    lines += ["| # | Importance | Milestone | Addresses | Full ID | Shares files with |", "|---|---|---|---|---|---|"]
    rank = {key: i + 1 for i, key in enumerate(work)}
    for key in work:
        node = nodes[key]
        clashes = "; ".join(f"#{rank[c['milestone']]} ({', '.join(c['paths'])})" for c in node["clashes"]
                            if c["milestone"] in rank)
        if node["touches"] is None:
            clashes = (clashes + "; " if clashes else "") + "files not yet known"
        lines.append(f"| {rank[key]} | {node['importance']} | {node['title']} | {gap_label(node['gaps']) or '—'} "
                     f"| `{key}` | {clashes or '—'} |")
    return lines + [""]


def markdown(packages, view, base):
    labels = {pid: package_label(p) for pid, p in packages.items()}
    nodes = {n["key"]: n for n in view["milestones"]}

    def name(key):
        node = nodes[key]
        return f"`{key}` {node['title']}"

    lines = ["## Dependencies", "",
             "Each lane is a work package, each box a milestone, and each arrow a dependency. Gap and exception IDs "
             f"name the problems being addressed. Milestones come from [status.json]({base}physics/status.json). "
             "Solid arrows are unfinished needs; dotted arrows are satisfied.", "",
             "```mermaid", "flowchart LR"]
    for pid in lane_order(packages, view):
        lines.append(f'  subgraph {_mermaid_id(pid)}["{packages[pid]["name"]} · {labels[pid]}"]')
        for node in view["milestones"]:
            if node["package"] == pid:
                title = node["title"].replace('"', "'")
                lines.append(f'    {_mermaid_id(node["key"])}["{STATUS_LABELS[node["status"]]}: {title}"]:::{node["status"]}')
        lines.append("  end")
    for node in view["milestones"]:
        for need in node["needs"]:
            arrow = "-.->" if need["satisfied"] else "-->"
            lines.append(f"  {_mermaid_id(need['milestone'])} {arrow} {_mermaid_id(node['key'])}")
    lines += ["  classDef done fill:#1c2b27,stroke:#4f7f6f,color:#b0beb6",
              "  classDef ready fill:#14302a,stroke:#8be3c5,stroke-width:2px,color:#f2f5ee",
              "  classDef blocked fill:#2b2618,stroke:#e6c997,stroke-dasharray:5 4,color:#f2f5ee",
              "  classDef deferred fill:#192321,stroke:#5a6b64,stroke-dasharray:2 3,color:#b0beb6",
              "```", ""]
    lines += ["### Gaps and exceptions", "",
              "A gap stays open until its evidence meets the closing criteria in the map, even when its milestones are done.", "",
              "| Gap | Importance | Problem | Milestones done | Packages |", "|---|---|---|---|---|"]
    for gap in view["gaps"]:
        level = "closed" if gap["closed"] else f"{gap['importance']} · {IMPORTANCE[gap['importance']][0]}"
        lines.append(f"| [{gap['id']}]({base}PHYSICS_implementation_map.md#{gap['anchor']}) | {level} | {gap['title']} "
                     f"| {gap['done']} of {len(gap['milestones'])} | {', '.join(gap['packages']) or '—'} |")
    lines += ["", "### Waiting on other packages", ""]
    if view["waiting_on_other_packages"]:
        for key in view["waiting_on_other_packages"]:
            waits = [f"{n['provides']} ({name(n['milestone'])}, {STATUS_LABELS[nodes[n['milestone']]['status']].lower()})"
                     for n in nodes[key]["needs"] if n["other_package"] and not n["satisfied"]]
            lines.append(f"- {name(key)} waits for " + "; ".join(waits))
    else:
        lines.append("No unfinished milestone waits for another package.")
    lines += ["", "### Holding up other work", ""]
    if view["bottlenecks"]:
        for key in view["bottlenecks"]:
            node = nodes[key]
            why = "; ".join(f"{name(after)} needs {next(n['provides'] for n in nodes[after]['needs'] if n['milestone'] == key)}"
                            for after in node["downstream"] if any(n["milestone"] == key for n in nodes[after]["needs"]))
            lines.append(f"- {name(key)} ({STATUS_LABELS[node['status']].lower()}, importance {node['importance']}; "
                         f"{'; '.join(_impact(node, lambda k: f'`{k}`', nodes))}). Needed by: {why}")
    else:
        lines.append("No unfinished milestone holds up another.")
    lines += ["", "### Dependencies already met", ""]
    if view["satisfied"]:
        lines += [f"- {name(s['milestone'])}: {s['provides']}, done in {name(s['source'])}" for s in view["satisfied"]]
    else:
        lines.append("None yet.")
    if view["deferred"]:
        lines += ["", "### Deferred", ""] + [
            f"- {name(key)}" + (" (still needs " + "; ".join(f"`{n['milestone']}`" for n in nodes[key]["needs"] if not n["satisfied"]) + ")"
                                if any(not n["satisfied"] for n in nodes[key]["needs"]) else "")
            for key in view["deferred"]]
    return lines


# --- HTML -----------------------------------------------------------------------------------

STYLE = """
.term{border-bottom:1px dotted currentColor;cursor:help;position:relative;outline:none}
.term:hover::after,.term:focus::after{content:attr(data-tip);position:absolute;left:0;top:calc(100% + .35rem);z-index:5;
width:max-content;max-width:min(24rem,80vw);background:#0d1412;border:1px solid var(--line);border-radius:.45rem;
padding:.45rem .6rem;font:400 .8rem/1.4 "Inter",system-ui,sans-serif;color:var(--ink);white-space:pre-line;text-align:left;
text-transform:none;letter-spacing:0;box-shadow:0 6px 24px rgba(0,0,0,.45)}
.ready{margin-top:2rem}
.ready h2{margin:0 0 .35rem}
.ready .intro{margin:0 0 .8rem}
.ready-list{list-style:none;margin:0;padding:0;background:var(--panel);border:1px solid var(--line);border-radius:.7rem}
.ready-list li{display:grid;grid-template-columns:2.2rem 3rem 1fr auto;gap:.2rem .8rem;align-items:start;padding:.6rem 1rem}
.ready-list li+li{border-top:1px solid var(--line)}
.ready-list li:target{background:#1d2926}
.ready-sub{font-size:.95rem;font-weight:600;margin:.9rem 0 .4rem;color:var(--muted)}
.ready-sub .term{font-size:.8rem}
.ready-list.decisions{border-color:rgba(230,201,151,.45)}
.ready-list .rank{color:var(--muted);font-size:.8rem;padding-top:.2rem;font-variant-numeric:tabular-nums}
.imp{display:inline-block;min-width:2.3rem;text-align:center;font-weight:650;font-variant-numeric:tabular-nums;
border-radius:.4rem;padding:.05rem .4rem;color:var(--ink);border:1px solid rgba(240,144,108,calc(.3 + .7 * var(--heat,0)));
background:rgba(240,144,108,calc(.08 + .55 * var(--heat,0)))}
.imp.term{border-bottom-style:solid}
.ready-list .title{display:block;font-weight:550;line-height:1.35}
.ready-list .meta{display:block;color:var(--muted);font-size:.82rem;margin-top:.15rem}
.ready-list .meta a{color:var(--muted)}.ready-list .meta a:hover{color:var(--accent)}
.ready-list .clash{display:block;color:var(--amber);font-size:.82rem;margin-top:.15rem}
.ready-list .clash code{font-size:.78rem}
.copy{font:inherit;font-size:.75rem;color:var(--muted);background:none;border:1px solid var(--line);border-radius:.35rem;
padding:.1rem .45rem;cursor:pointer;white-space:nowrap}
.copy:hover,.copy:focus-visible{color:var(--accent);border-color:var(--accent)}
.ready-foot{color:var(--muted);font-size:.85rem;margin:.6rem 0 0}
.ready-more>summary{color:var(--muted);font-size:.85rem;margin:.5rem 0}
.ready-more>summary:hover{color:var(--accent)}
.ready-more .ready-list{margin-top:.3rem}
.deps-head{display:flex;flex-wrap:wrap;align-items:baseline;gap:.2rem 1rem;margin:2.6rem 0 .8rem}
.deps-head h2{margin:0}.deps-head p{color:var(--muted);margin:0;font-size:.95rem}
.deps{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;padding:1rem 1.1rem .8rem}
.deps svg{min-width:60rem}
.deps svg text{font:11.5px "Inter",system-ui,sans-serif;fill:var(--ink)}
.deps svg .colhead{font-size:11px;fill:var(--muted);letter-spacing:.05em;text-transform:uppercase}
.deps svg .lane-kind{font-size:9.5px;fill:var(--muted);letter-spacing:.08em;text-transform:uppercase}
.deps svg .lane-name{font-size:13px;font-weight:600}
.deps svg .lane-code{font-size:10.5px;fill:var(--muted)}
.deps svg .lane{fill:#141d1b}
.deps svg .tag{font-size:9.5px;letter-spacing:.06em;font-weight:600;text-transform:uppercase}
.deps svg .gap-ids{font-size:10.5px;fill:var(--muted)}
.deps svg .gap-ids a text,.deps svg a.gap{fill:var(--ink)}
.deps svg a.gap:hover,.deps svg a.gap:focus{fill:var(--accent);text-decoration:underline}
.deps svg a.gap.closed{fill:#7fbfa8}
.deps svg .node rect.box{fill:#141d1b;stroke:var(--line);stroke-width:1.2}
.deps svg .node .heat{fill:rgb(240,144,108)}
.deps svg .node .score{font-size:10.5px;font-weight:650;fill:rgb(240,144,108)}
.deps svg .node.done rect.box{fill:#18241f;stroke:#4f7f6f}
.deps svg .node.done text{fill:var(--muted)}
.deps svg .node.done .tag{fill:#7fbfa8}
.deps svg .node.ready rect.box{fill:#14302a;stroke:var(--accent);stroke-width:2}
.deps svg .node.ready .tag{fill:var(--accent)}
.deps svg .node.blocked rect.box{fill:#2b2618;stroke:var(--amber);stroke-width:1.5;stroke-dasharray:5 4}
.deps svg .node.blocked .tag{fill:var(--amber)}
.deps svg .node.deferred rect.box{stroke:#5a6b64;stroke-dasharray:2 3}
.deps svg .node.deferred text{fill:var(--muted)}
.deps svg .edge{fill:none;stroke-width:1.4}
.deps svg .edge.satisfied{stroke:#4f7f6f;stroke-dasharray:4 4}
.deps svg .edge.unsatisfied{stroke:var(--amber);stroke-width:2}
.deps svg.focus .edge,.deps svg.focus .node{opacity:.25}
.deps svg.focus .edge.on,.deps svg.focus .node.on{opacity:1}
.deps svg a:focus-visible rect.box{outline:none;stroke:var(--ink);stroke-width:2.5}
.dep-keys{display:flex;flex-wrap:wrap;gap:.3rem 1.2rem;font-size:.78rem;color:var(--muted);margin:.6rem 0 0}
.dep-keys span{display:flex;align-items:center;gap:.4rem}
.dep-keys i{display:inline-block;width:18px;height:11px;border-radius:3px;border:1.5px solid}
.dep-keys .k-done{border-color:#4f7f6f;background:#18241f}.dep-keys .k-ready{border:2px solid var(--accent);background:#14302a}
.dep-keys .k-blocked{border:1.5px dashed var(--amber);background:#2b2618}.dep-keys .k-deferred{border:1.5px dotted #5a6b64}
.dep-keys .k-need,.dep-keys .k-met{width:22px;height:0;border-radius:0;border-width:2px 0 0}
.dep-keys .k-need{border-color:var(--amber)}.dep-keys .k-met{border-color:#4f7f6f;border-top-style:dashed}
.dep-keys .k-heat{width:5px;height:13px;border:0;border-radius:1px;background:linear-gradient(rgba(240,144,108,1),rgba(240,144,108,.2))}
.gaps-wrap>.scroll{margin-top:.3rem}
.gaps-wrap>p{color:var(--muted);font-size:.88rem;margin:.6rem 0 .4rem;max-width:52rem}
table.gaps{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;border-collapse:separate;border-spacing:0;
font-size:.88rem}
table.gaps th{font-weight:550;color:var(--muted);font-size:.75rem;letter-spacing:.04em;text-transform:uppercase}
table.gaps th,table.gaps td{padding:.5rem .7rem;vertical-align:top}
table.gaps tr:last-child td{border-bottom:0}
table.gaps tr:target td{background:#1d2926}
table.gaps td:first-child{white-space:nowrap}
table.gaps .level{display:block;color:var(--muted);font-size:.75rem;margin-top:.2rem}
table.gaps .gap-id{white-space:nowrap;font-weight:600}
table.gaps .gap-id small{display:block;font-weight:400;font-size:.75rem}
table.gaps .why{display:block;color:var(--muted);font-size:.82rem;margin-top:.1rem}
table.gaps ul{list-style:none;margin:0;padding:0;font-size:.82rem}
table.gaps li{margin:.1rem 0}
table.gaps li b{font-weight:600;font-size:.7rem;letter-spacing:.05em;text-transform:uppercase;margin-right:.35rem}
table.gaps li.done b{color:#7fbfa8}table.gaps li.ready b{color:var(--accent)}table.gaps li.blocked b{color:var(--amber)}
table.gaps li.deferred b{color:var(--muted)}
table.gaps tr.closed td{color:var(--muted)}
.dep-details>summary{margin-top:.9rem;font-size:.85rem;color:var(--muted)}
.dep-details>summary:hover{color:var(--accent)}
.dep-lists{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,21rem),1fr));gap:.85rem;margin-top:.85rem}
.dep-lists section{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;padding:.9rem 1.1rem}
.dep-lists h3{font-size:1.02rem;margin-bottom:.2rem}
.dep-lists p{color:var(--muted);font-size:.84rem;margin:.15rem 0 .5rem}
.dep-lists ul{margin:0;padding-left:1.1rem;font-size:.9rem}
.dep-lists li{margin:.3rem 0}
.dep-lists li small{display:block;color:var(--muted);font-size:.8rem;line-height:1.35}
.dep-lists .pkg{color:var(--muted);margin-right:.35rem;font-size:.85em}
"""

SCRIPT = """
(() => {
  const svg = document.querySelector('.deps svg');
  if (!svg) return;
  const nodes = [...svg.querySelectorAll('.node')];
  const edges = [...svg.querySelectorAll('.edge')];
  const focus = key => {
    if (!key) { svg.classList.remove('focus'); nodes.concat(edges).forEach(e => e.classList.remove('on')); return; }
    const near = new Set([key]);
    edges.forEach(e => { const on = e.dataset.from === key || e.dataset.to === key;
      e.classList.toggle('on', on); if (on) { near.add(e.dataset.from); near.add(e.dataset.to); } });
    nodes.forEach(n => n.classList.toggle('on', near.has(n.dataset.key)));
    svg.classList.add('focus');
  };
  nodes.forEach(n => {
    n.addEventListener('pointerenter', () => focus(n.dataset.key));
    n.addEventListener('focusin', () => focus(n.dataset.key));
    n.addEventListener('pointerleave', () => focus(null));
    n.addEventListener('focusout', () => focus(null));
  });
})();
(() => {
  // A gap link opens the folded gap list and scrolls to its row.
  const open = () => { const el = location.hash && document.getElementById(location.hash.slice(1));
    const fold = el && el.closest('details');
    if (fold && !fold.open) { fold.open = true; el.scrollIntoView(); } };
  window.addEventListener('hashchange', open); open();
})();
document.querySelectorAll('button.copy').forEach(button => button.addEventListener('click', () => {
  const done = text => { button.textContent = text; setTimeout(() => { button.textContent = 'Copy ID'; }, 1500); };
  if (navigator.clipboard) navigator.clipboard.writeText(button.dataset.id).then(() => done('Copied'), () => done(button.dataset.id));
  else done(button.dataset.id);
}));
"""

NODE_W, NODE_H, ROW_GAP = 236, 78, 10
LABEL_W, COL_GAP, HEAD_H, LANE_PAD = 176, 56, 30, 12
CHARS_PER_LINE = 36


def _wrap(text, width, lines):
    words, out = text.split(), [""]
    for word in words:
        candidate = f"{out[-1]} {word}".strip()
        if len(candidate) <= width or not out[-1]:
            out[-1] = candidate
        else:
            out.append(word)
    if len(out) > lines:
        out = out[:lines]
        out[-1] = out[-1][:width - 1].rstrip() + "…"
    return out


def _heat(node, top):
    return round(node["importance"] / top, 2) if top and node["state"] != "done" else 0


def explain(text, terms):
    """Escape text and wrap each known term in a span that explains it on hover or click."""
    if not terms:
        return escape(text)
    pattern = re.compile(r"(?<![\w/])(" + "|".join(re.escape(t) for t in sorted(terms, key=len, reverse=True)) + r")(?![\w])")
    out, last = [], 0
    for match in pattern.finditer(text):
        out.append(escape(text[last:match.start()]))
        out.append(f'<span class="term" tabindex="0" data-tip="{escape(terms[match[1]], quote=True)}">{escape(match[1])}</span>')
        last = match.end()
    return "".join(out) + escape(text[last:])


def svg(packages, view, phenomena=None):
    """Swimlanes per package; columns by what a milestone waits for; arrows from need to dependent."""
    phenomena = phenomena or {}
    nodes = {n["key"]: n for n in view["milestones"]}
    gaps = {g["id"]: g for g in view["gaps"]}
    top = max((n["importance"] for n in nodes.values()), default=0)
    deepest = max((n["step"] for n in nodes.values()), default=1)
    columns = ["Done", "Inputs ready"]
    columns += [f"Waits on {s - 1} step{'s' if s > 2 else ''}" for s in range(2, deepest + 1)]

    def x(col):
        return LABEL_W + col * (NODE_W + COL_GAP)

    width = x(len(columns)) - COL_GAP + 4
    lanes, positions, y = [], {}, HEAD_H
    for pid in lane_order(packages, view):
        mine = [n for n in view["milestones"] if n["package"] == pid]
        # Most important first within a column; done work keeps registry order.
        mine.sort(key=lambda n: -n["importance"])
        slots = {}
        for node in mine:
            col = node["step"]
            row = slots.get(col, 0)
            slots[col] = row + 1
            positions[node["key"]] = (x(col), y + LANE_PAD + row * (NODE_H + ROW_GAP))
        name_lines = _wrap(packages[pid]["name"], 24, 3)
        code_lines = _wrap("Phenomena: " + " · ".join(packages[pid]["map_ids"]), 30, 3)
        rows = max(slots.values(), default=1)
        height = max(2 * LANE_PAD + rows * NODE_H + (rows - 1) * ROW_GAP, 36 + 16 * len(name_lines) + 14 * len(code_lines))
        lanes.append((pid, y, height, name_lines, code_lines))
        y += height + 8
    total = y
    parts = [f'<defs><marker id="dep-arrow-need" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
             f'orient="auto-start-reverse"><path d="M0,0L10,5L0,10z" fill="var(--amber)"/></marker>'
             f'<marker id="dep-arrow-met" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" '
             f'orient="auto-start-reverse"><path d="M0,0L10,5L0,10z" fill="#4f7f6f"/></marker></defs>']
    for col, title in enumerate(columns):
        parts.append(f'<text class="colhead" x="{x(col) + 2}" y="18">{escape(title)}</text>')
    for pid, lane_top, height, name_lines, code_lines in lanes:
        package = packages[pid]
        parts.append(f'<rect class="lane" x="0" y="{lane_top}" width="{width}" height="{height}" rx="8"/>')
        block = 13 + len(name_lines) * 16 + len(code_lines) * 14
        text_top = lane_top + height / 2 - block / 2 + 9
        spans = "".join(f'<tspan x="12" y="{text_top + 15 + i * 16:.1f}">{escape(line)}</tspan>' for i, line in enumerate(name_lines))
        code_top = text_top + 15 + len(name_lines) * 16
        codes = "".join(f'<tspan x="12" y="{code_top + i * 14:.1f}">{escape(line)}</tspan>' for i, line in enumerate(code_lines))
        names = "\n".join(f"{m} · {phenomena[m]}" for m in package["map_ids"] if m in phenomena)
        parts.append(f'<a href="#{escape(pid, quote=True)}"><title>Work package {escape(package["name"])}\n{escape(names)}</title>'
                     f'<text class="lane-kind" x="12" y="{text_top:.1f}">Work package</text>'
                     f'<text class="lane-name">{spans}</text><text class="lane-code">{codes}</text></a>')
    # Spread the ends of several arrows on one box side, ordered by the other end's height.
    links = [(need["milestone"], node["key"], need) for node in view["milestones"] for need in node["needs"]]
    leaving = {key: sorted((l for l in links if l[0] == key), key=lambda l: positions[l[1]][1]) for key in positions}
    arriving = {key: sorted((l for l in links if l[1] == key), key=lambda l: positions[l[0]][1]) for key in positions}

    def spread(items, link, box_top):
        n, i = len(items), items.index(link)
        return box_top + NODE_H * (.5 + (i - (n - 1) / 2) * min(.2, .6 / n))

    for link in links:
        source, target, need = link
        node = nodes[target]
        sx, sy = positions[source]
        tx, ty = positions[target]
        y1 = spread(leaving[source], link, sy)
        y2 = spread(arriving[target], link, ty)
        if tx > sx:
            x1, x2 = sx + NODE_W, tx - 2
            bend = max(28, (x2 - x1) / 2)
            d = f"M{x1:.1f},{y1:.1f}C{x1 + bend:.1f},{y1:.1f} {x2 - bend:.1f},{y2:.1f} {x2:.1f},{y2:.1f}"
        else:  # Same column: leave and re-enter on the right.
            x1 = x2 = sx + NODE_W
            d = f"M{x1:.1f},{y1:.1f}C{x1 + 40:.1f},{y1:.1f} {x2 + 40:.1f},{y2:.1f} {x2 + 2:.1f},{y2:.1f}"
        kind = "satisfied" if need["satisfied"] else "unsatisfied"
        marker = "met" if need["satisfied"] else "need"
        state = "done" if need["satisfied"] else f"not yet ({STATUS_LABELS[nodes[need['milestone']]['status']].lower()})"
        about = (f"{node['title']} needs: {need['provides']}\nFrom: {nodes[need['milestone']]['title']} — {state}")
        parts.append(f'<path class="edge {kind}" data-from="{escape(need["milestone"], quote=True)}" '
                     f'data-to="{escape(node["key"], quote=True)}" d="{d}" marker-end="url(#dep-arrow-{marker})">'
                     f'<title>{escape(about)}</title></path>')
    for node in view["milestones"]:
        nx, ny = positions[node["key"]]
        tag = STATUS_LABELS[node["status"]]
        if node["status"] == "done":
            tag = "✓ " + tag
        elif node["decision"]:
            tag += " · your decision"
        title_lines = _wrap(node["title"], CHARS_PER_LINE, 3)
        spans = "".join(f'<tspan x="{nx + 12}" y="{ny + 32 + i * 14}">{escape(line)}</tspan>' for i, line in enumerate(title_lines))
        about = [node["key"], node["title"], f"Status: {STATUS_LABELS[node['status']].lower()}"]
        if node["state"] == "open":
            about.append(importance_text(node, nodes, gaps).replace("\n", ". "))
        about += [f"{'Has' if n['satisfied'] else 'Needs'}: {n['provides']} (from {n['milestone']})" for n in node["needs"]]
        if node["unblocks"]:
            about.append("Makes ready when done: " + "; ".join(nodes[k]["title"] for k in node["unblocks"]))
        heat = _heat(node, top)
        # Only open work is ranked; deferred work lends no importance until it resumes.
        scored = node["state"] == "open"
        stripe = (f'<rect class="heat" x="{nx + 1.5}" y="{ny + 6}" width="4" height="{NODE_H - 12}" rx="2" '
                  f'opacity="{.15 + .85 * heat:.2f}"/>' if scored else "")
        score = (f'<text class="score" x="{nx + NODE_W - 10}" y="{ny + NODE_H - 8}" text-anchor="end" '
                 f'opacity="{.45 + .55 * heat:.2f}">{node["importance"]}</text>' if scored else "")
        # Gap labels are links of their own, so they sit beside the box link rather than inside it.
        gap_links = []
        for i, gid in enumerate(node["gaps"]):
            word = gap_word(gid)
            first = i == 0 or gap_word(node["gaps"][i - 1]) != word
            prefix = ("" if i == 0 else " · ") + (f"{word}{'s' if sum(gap_word(g) == word for g in node['gaps']) > 1 else ''} " if first else "")
            closed = " closed" if gaps[gid]["closed"] else ""
            state = "closed" if gaps[gid]["closed"] else "still open"
            gap_links.append(f'{escape(prefix)}<a class="gap{closed}" href="#gap-{gid.lower()}"><title>{word} {gid}: '
                             f'{escape(gaps[gid]["title"])} ({state}). Click for details.</title>{gid}</a>')
        parts.append(f'<g class="node {node["status"]}" data-key="{escape(node["key"], quote=True)}">'
                     f'<a href="#{escape(node["package"], quote=True)}"><title>{escape(chr(10).join(about))}</title>'
                     f'<rect class="box" x="{nx}" y="{ny}" width="{NODE_W}" height="{NODE_H}" rx="7"/>{stripe}'
                     f'<text class="tag" x="{nx + 12}" y="{ny + 16}">{escape(tag)}</text>'
                     f'<text>{spans}</text>{score}</a>'
                     f'<text class="gap-ids" x="{nx + NODE_W - 10}" y="{ny + 16}" text-anchor="end">{"".join(gap_links)}</text></g>')
    return (f'<svg viewBox="0 0 {width} {total}" role="img" aria-labelledby="deps-title">'
            f'<title id="deps-title">Work-package milestones by package, with arrows from each prerequisite to the '
            f'milestone that needs it</title>{"".join(parts)}</svg>')


READY_SHOWN = 8


def ready_html(packages, view, terms, full_note):
    """The 'Ready to work on' list at the top of the page: maintainer decisions, then the most
    important work, with the rest folded."""
    nodes = {n["key"]: n for n in view["milestones"]}
    gaps = {g["id"]: g for g in view["gaps"]}
    top = max((n["importance"] for n in nodes.values()), default=0)
    work, decisions = ready_split(view)
    rank = {key: i + 1 for i, key in enumerate(work)}

    def gap_links(ids):
        return " · ".join(f'<a href="#gap-{g.lower()}" title="{escape(gaps[g]["title"], quote=True)}">{gap_word(g)} {g}</a>'
                          for g in ids)

    def item(key):
        node = nodes[key]
        meta = []
        if node["gaps"]:
            meta.append(gap_links(node["gaps"]))
        elif node["later_gaps"]:  # Work that serves gaps only through what waits on it.
            meta.append("Prepares " + gap_links(node["later_gaps"]))
        meta.append(f'<a href="#{escape(node["package"], quote=True)}" title="Work package">{escape(packages[node["package"]]["name"])}</a>')
        if node["unblocks"]:
            count = len(node["unblocks"])
            tip = "Finishing it makes these ready:\n" + "\n".join(nodes[k]["title"] for k in node["unblocks"])
            meta.append(f'<span class="term" tabindex="0" data-tip="{escape(tip, quote=True)}">Unlocks {count} more</span>')
        if node["touches"] is None and not node["decision"]:
            meta.append('<span title="No files listed yet, so possible conflicts with other work are unknown.">Files not yet known</span>')
        clash = ""
        others = sorted((c for c in node["clashes"] if c["milestone"] in rank), key=lambda c: rank[c["milestone"]])
        if others and not node["decision"]:
            files = sorted({p for c in others for p in c["paths"]})
            clash = ('<span class="clash">Shares files with '
                     + ", ".join(f'<a href="#ready-{rank[c["milestone"]]}" title="{escape(nodes[c["milestone"]]["title"], quote=True)}">'
                                 f'#{rank[c["milestone"]]}</a>' for c in others)
                     + ": " + ", ".join(f'<code title="{escape(p, quote=True)}">{escape(p.rsplit("/", 1)[-1])}</code>' for p in files)
                     + "</span>")
        anchor = f'ready-{rank[key]}' if key in rank else f'decision-{key.replace("/", "-")}'
        label = f'#{rank[key]}' if key in rank else ''
        return (f'<li id="{anchor}" style="--heat:{_heat(node, top)}"><span class="rank">{label}</span>'
                f'<span class="imp term" tabindex="0" data-tip="{escape(importance_text(node, nodes, gaps), quote=True)}">{node["importance"]}</span>'
                f'<span><span class="title">{explain(node["title"], terms)}</span>'
                f'<span class="meta">{" · ".join(meta)}</span>{clash}</span>'
                f'<button type="button" class="copy" data-id="{escape(key, quote=True)}" title="Copy the full ID: {escape(key, quote=True)}">Copy ID</button></li>')

    body = ""
    if decisions:
        body += (f'<h3 class="ready-sub">Needs your decision <span class="term" tabindex="0" '
                 f'data-tip="{escape(DECISION_NOTE, quote=True)}">?</span></h3>'
                 f'<ol class="ready-list decisions">{"".join(item(k) for k in decisions)}</ol>'
                 f'<h3 class="ready-sub">Ready for an agent</h3>')
    items = [item(k) for k in work]
    if not items:
        body += '<p>Nothing: every open milestone waits for another.</p>'
    else:
        body += f'<ol class="ready-list">{"".join(items[:READY_SHOWN])}</ol>'
        if len(items) > READY_SHOWN:
            body += (f'<details class="ready-more"><summary>Show all {len(items)} ready milestones</summary>'
                     f'<ol class="ready-list">{"".join(items[READY_SHOWN:])}</ol></details>')
    blocked, deferred = len(view["blocked"]), len(view["deferred"])
    open_gaps = sum(not g["closed"] for g in view["gaps"])
    return (f'<section id="ready" class="ready"><h2>Ready to work on</h2>'
            f'<p class="intro">Milestones that need nothing unfinished, most important first. Hover the '
            f'<span class="term" tabindex="0" data-tip="{escape(full_note, quote=True)}">importance number</span> to see '
            f'where it comes from. Milestones that share files may conflict if worked on at the same time.</p>{body}'
            f'<p class="ready-foot">{blocked} more milestones wait on unfinished work and {deferred} are deferred. '
            f'All {open_gaps} open gaps have at least one milestone. <a href="#dependencies">See all dependencies</a></p></section>')


def html(packages, view, status_url, map_url, phenomena=None):
    labels = {pid: package_label(p) for pid, p in packages.items()}
    nodes = {n["key"]: n for n in view["milestones"]}
    top = max((n["importance"] for n in nodes.values()), default=0)

    def name(key):
        node = nodes[key]
        return (f'<span class="pkg">{escape(packages[node["package"]]["name"])} ·</span>'
                f'<span title="{escape(key, quote=True)}">{escape(node["title"])}</span>')

    def title(key):
        return f'<span title="{escape(key, quote=True)}">{escape(nodes[key]["title"])}</span>'

    def provides_from(after, key):
        return next(n["provides"] for n in nodes[after]["needs"] if n["milestone"] == key)

    def impact(node):
        return ". ".join(part[0].upper() + part[1:] for part in _impact(node, title, nodes))

    waiting = "".join(
        f'<li>{name(key)}<small>Waits for '
        + "; ".join(f'{escape(n["provides"])} from <a href="#{escape(nodes[n["milestone"]]["package"], quote=True)}">'
                    f'{escape(packages[nodes[n["milestone"]]["package"]]["name"])}</a> '
                    f'({STATUS_LABELS[nodes[n["milestone"]]["status"]].lower()})'
                    for n in nodes[key]["needs"] if n["other_package"] and not n["satisfied"])
        + '</small></li>' for key in view["waiting_on_other_packages"])
    blocking = "".join(
        f'<li>{name(key)} <small>{STATUS_LABELS[nodes[key]["status"]]}, importance {nodes[key]["importance"]}. '
        f'{impact(nodes[key])}.</small><small>Needed by: '
        + "; ".join(f'{title(after)} needs {escape(provides_from(after, key))}'
                    for after in nodes[key]["downstream"] if any(n["milestone"] == key for n in nodes[after]["needs"]))
        + '</small></li>' for key in view["bottlenecks"])
    satisfied = "".join(
        f'<li>{name(item["milestone"])}<small>{escape(item["provides"])}: done in {title(item["source"])}</small></li>'
        for item in view["satisfied"])
    deferred = "".join(
        f'<li>{name(key)}'
        + ('<small>Still needs ' + "; ".join(title(n["milestone"]) for n in nodes[key]["needs"] if not n["satisfied"]) + '</small>'
           if any(not n["satisfied"] for n in nodes[key]["needs"]) else '')
        + '</li>' for key in view["deferred"])

    def panel(heading, note, items, empty):
        body = f'<ul>{items}</ul>' if items else f'<p>{escape(empty)}</p>'
        return f'<section><h3>{escape(heading)}</h3><p>{escape(note)}</p>{body}</section>'

    lists = "".join([
        panel(f"Waiting on another package · {len(view['waiting_on_other_packages'])}",
              "Milestones that need unfinished work from another package.",
              waiting, "No unfinished milestone waits for another package."),
        panel(f"Holding up other work · {len(view['bottlenecks'])}",
              "Unfinished milestones that other work needs, most important first.",
              blocking, "No unfinished milestone holds up another."),
        panel(f"Dependencies already met · {len(view['satisfied'])}",
              "Needs whose providing milestone is done.", satisfied, "None yet."),
        *([panel(f"Deferred · {len(view['deferred'])}", "Postponed by decision. Open work that needs them stays blocked.",
                 deferred, "")] if view["deferred"] else []),
    ])
    rows = []
    for gap in view["gaps"]:
        word = gap_word(gap["id"])
        steps = "".join(f'<li class="{nodes[k]["status"]}" title="{escape(k, quote=True)}"><b>{STATUS_LABELS[nodes[k]["status"]]}</b>'
                        f'{escape(nodes[k]["title"])}</li>' for k in gap["milestones"])
        if gap["closed"]:
            level, count = '<span class="level">Closed</span>', ""
        else:
            heat = gap["importance"] / 5
            level = (f'<span class="imp" style="--heat:{heat}">{gap["importance"]}</span>'
                     f'<span class="level">{IMPORTANCE[gap["importance"]][0]}</span>')
            total = len(gap["milestones"])
            count = f'<small>{gap["done"]} of {total} milestone{"s" if total > 1 else ""} done</small>'
        rows.append(f'<tr id="gap-{gap["id"].lower()}"{" class=closed" if gap["closed"] else ""}><td>{level}</td>'
                    f'<td class="gap-id">{word} {gap["id"]}<small><a href="{escape(map_url, quote=True)}#{gap["anchor"]}">Full text ↗</a></small></td>'
                    f'<td><b>{escape(gap["title"])}</b><span class="why">{escape(gap["why"])}</span></td>'
                    f'<td>{count}<ul>{steps}</ul></td></tr>')
    scale = "\n".join(f"{level} {word}: {text}" for level, (word, text) in IMPORTANCE.items())
    open_count = sum(not g["closed"] for g in view["gaps"])
    gap_table = (f'<details class="dep-details gaps-wrap" id="gaps"><summary>Show gaps and exceptions · '
                 f'{open_count} open, {len(view["gaps"]) - open_count} closed</summary>'
                 f'<p>The problems the milestones work on. A gap stays open until its evidence meets the closing '
                 f'criteria in the map, even when all its milestones are done. '
                 f'<span class="term" tabindex="0" data-tip="{escape(scale, quote=True)}">Importance levels</span></p>'
                 f'<div class="scroll"><table class="gaps"><thead><tr><th>Importance</th><th>ID</th><th>Problem</th>'
                 f'<th>Milestones</th></tr></thead><tbody>{"".join(rows)}</tbody></table></div></details>')
    keys = ('<p class="dep-keys"><span><i class="k-done"></i>Done</span><span><i class="k-ready"></i>Ready: inputs done</span>'
            '<span><i class="k-blocked"></i>Blocked by unfinished work</span><span><i class="k-deferred"></i>Deferred</span>'
            '<span><i class="k-need"></i>Unfinished need</span><span><i class="k-met"></i>Met need</span>'
            '<span><i class="k-heat"></i>Importance: brighter bar, higher number</span>'
            '<span>A done milestone does not close its gap</span>'
            '<span>Hover a box for its full ID and needs · click it to open its package</span></p>')
    return (f'<section id="dependencies"><div class="deps-head"><h2>Dependencies</h2>'
            f'<p>Each lane is a work package, each box a milestone, and each arrow a dependency. '
            f'Gap IDs name the problems being addressed.</p></div>'
            f'<div class="deps"><div class="scroll">{svg(packages, view, phenomena)}</div>{keys}</div>'
            f'{gap_table}'
            f'<details class="dep-details"><summary>Show waiting, holding-up, met and deferred lists</summary>'
            f'<div class="dep-lists">{lists}</div></details>'
            f'<p class="ready-foot">Milestones and their needs are kept in <a href="{escape(status_url, quote=True)}">status.json</a>.</p></section>')
