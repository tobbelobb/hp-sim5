"""Work-package milestones and the dependencies between them.

Milestones live in physics/status.json under each package. Each has a state that people and
agents maintain (done, open or deferred) and a list of the milestones it needs. Everything else
is derived here: whether an open milestone is ready (every need done) or blocked, which needs are
satisfied, what each unfinished milestone holds up and which milestones it would make ready.

Ready means the results a milestone needs exist. It does not mean two ready milestones can safely
run at the same time: they may change the same code or contract. Ready milestones that address
the same map gap are flagged for coordination; sharing no gap does not prove independence.
"""
from html import escape
import re

from physics_map import require

STATES = ("done", "open", "deferred")
# Derived from the state and the needs. "ready" and "blocked" refine "open".
STATUS_LABELS = {"done": "Done", "ready": "Ready", "blocked": "Blocked", "deferred": "Deferred"}
MILESTONE_FIELDS = {"id", "title", "state"}
OPTIONAL_MILESTONE_FIELDS = {"gaps", "needs"}
MILESTONE_ID = re.compile(r"[a-z0-9]+(?:-[a-z0-9]+)*")
TITLE_LENGTH = 80
READY_NOTE = ("Every need is done, so none waits for another milestone's result. Ready is not a promise that "
              "they can safely run at the same time: two may change the same code or contract.")


def package_label(package):
    return "/".join(package["map_ids"])


def resolve(reference, package_id):
    """'PKG/milestone' names a milestone in any package; a bare ID names one in the same package."""
    return reference if "/" in reference else f"{package_id}/{reference}"


def check(packages, map_gap_ids):
    """Validate milestones and their needs. Return milestones by 'PKG/id' in registry order."""
    milestones = {}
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
                require(gap in map_gap_ids, f"{key} unknown map gap {gap}")
            milestones[key] = {**item, "key": key, "package": package["id"]}
        # Every outstanding gap and exception of the package has unfinished work that addresses it.
        for gap in [*package.get("open_gaps", []), *package.get("exceptions", [])]:
            require(any(gap in item.get("gaps", []) and item["state"] != "done" for item in items),
                    f"{package['id']} has no unfinished milestone for {gap}; add one, or close the gap in the map "
                    "once evidence meets its acceptance criteria")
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


def analyse(packages, map_gap_ids):
    """The dependency view shared by the HTML page, the Markdown snapshot and dashboard.json."""
    milestones = check(packages, map_gap_ids)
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
                      "state": item["state"], "status": status, "gaps": item.get("gaps", []), "needs": needs}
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
    def weight(key):
        # Open work held up counts before deferred work held up.
        held = nodes[key]["downstream"]
        return (-sum(nodes[k]["status"] != "deferred" for k in held), -len(held))

    ready = sorted((key for key, node in nodes.items() if node["status"] == "ready"), key=weight)
    for key in ready:
        nodes[key]["shares_gap_with"] = [other for other in ready if other != key
                                         and set(nodes[key]["gaps"]) & set(nodes[other]["gaps"])]
    bottlenecks = [key for key, node in nodes.items() if node["status"] != "done" and node["downstream"]]
    bottlenecks.sort(key=lambda key: (*weight(key), -len(nodes[key]["unblocks"]), order.index(key)))
    satisfied = [{"milestone": key, "provides": need["provides"], "source": need["milestone"]}
                 for key, node in nodes.items() for need in node["needs"] if need["satisfied"]]
    return {
        "milestones": list(nodes.values()),
        "ready": ready,
        "blocked": [key for key, node in nodes.items() if node["status"] == "blocked"],
        "waiting_on_other_packages": [key for key, node in nodes.items() if node["status"] != "done" and any(
            n["other_package"] and not n["satisfied"] for n in node["needs"])],
        "deferred": [key for key, node in nodes.items() if node["status"] == "deferred"],
        "bottlenecks": bottlenecks,
        "satisfied": satisfied,
    }


def lane_order(packages, view):
    """Packages that provide results to others come first, then registry order."""
    order = list(packages)
    upstream = {pid: set() for pid in order}
    for node in view["milestones"]:
        for need in node["needs"]:
            source = need["milestone"].split("/", 1)[0]
            if source != node["package"]:
                upstream[node["package"]].add(source)
    placed = []
    while len(placed) < len(order):
        # Ties and any cross-package cycles (milestones may still be acyclic) fall back to registry order.
        candidates = [pid for pid in order if pid not in placed and upstream[pid] <= set(placed)]
        placed.append(candidates[0] if candidates else next(pid for pid in order if pid not in placed))
    return placed


def card_lines(package, view, labels):
    """Ready and Waiting on lines for a package card: (term, [(text, linked package or None)])."""
    mine = [n for n in view["milestones"] if n["package"] == package["id"]]
    lines = []
    ready = [n["title"] for n in mine if n["status"] == "ready"]
    if ready:
        lines.append(("Ready", [(title, None) for title in ready]))
    waiting = {}
    nodes = {n["key"]: n for n in view["milestones"]}
    for node in mine:
        if node["status"] in ("done", "deferred"):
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
    """'Makes ready: …; N downstream' for an unfinished milestone."""
    parts = []
    if node["unblocks"]:
        parts.append("makes ready: " + "; ".join(name(k) for k in node["unblocks"]))
    if node["downstream"]:
        deferred = sum(nodes[k]["status"] == "deferred" for k in node["downstream"])
        parts.append(f"{len(node['downstream'])} downstream" + (f", {deferred} of them deferred" if deferred else ""))
    return parts


# --- Markdown -------------------------------------------------------------------------------

def _mermaid_id(key):
    return re.sub(r"[^A-Za-z0-9]", "_", key)


def markdown(packages, view, base):
    labels = {pid: package_label(p) for pid, p in packages.items()}
    nodes = {n["key"]: n for n in view["milestones"]}

    def name(key):
        node = nodes[key]
        return f"{labels[node['package']]} · {node['title']}"

    lines = ["## Dependencies", "",
             "Milestones and their needs come from `milestones` in [status.json]"
             f"({base}physics/status.json). Solid arrows are unfinished needs; dotted arrows are satisfied.", "",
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
    lines += ["### Ready", ""]
    if view["ready"]:
        lines += [READY_NOTE + " Milestones that address the same map gap are marked.", ""]
        for key in view["ready"]:
            node = nodes[key]
            notes = _impact(node, name, nodes)
            if node["shares_gap_with"]:
                notes.append("coordinate with " + "; ".join(name(k) for k in node["shares_gap_with"]))
            lines.append(f"- {name(key)}" + (f" ({'; '.join(notes)})" if notes else ""))
    else:
        lines.append("Nothing: every open milestone waits for another.")
    lines += ["", "### Waiting on other packages", ""]
    if view["waiting_on_other_packages"]:
        for key in view["waiting_on_other_packages"]:
            waits = [f"{n['provides']} ({name(n['milestone'])}, {STATUS_LABELS[nodes[n['milestone']]['status']].lower()})"
                     for n in nodes[key]["needs"] if n["other_package"] and not n["satisfied"]]
            lines.append(f"- {name(key)} waits for " + "; ".join(waits))
    else:
        lines.append("No unfinished milestone waits for another package.")
    lines += ["", "### Blocking progress", ""]
    if view["bottlenecks"]:
        for key in view["bottlenecks"]:
            node = nodes[key]
            why = "; ".join(f"{name(after)} needs {next(n['provides'] for n in nodes[after]['needs'] if n['milestone'] == key)}"
                            for after in node["downstream"] if any(n["milestone"] == key for n in nodes[after]["needs"]))
            lines.append(f"- {name(key)} ({STATUS_LABELS[node['status']].lower()}; {'; '.join(_impact(node, name, nodes))}). "
                         f"Needed by: {why}")
    else:
        lines.append("No unfinished milestone holds up another.")
    lines += ["", "### Satisfied dependencies", ""]
    if view["satisfied"]:
        lines += [f"- {name(s['milestone'])}: {s['provides']}, done in {name(s['source'])}"
                  for s in view["satisfied"]]
    else:
        lines.append("None yet.")
    if view["deferred"]:
        lines += ["", "### Deferred", ""] + [
            f"- {name(key)}" + (" (still needs " + "; ".join(name(n["milestone"]) for n in nodes[key]["needs"] if not n["satisfied"]) + ")"
                                if any(not n["satisfied"] for n in nodes[key]["needs"]) else "")
            for key in view["deferred"]]
    return lines


# --- HTML -----------------------------------------------------------------------------------

STYLE = """
.deps{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;padding:1rem 1.1rem .8rem}
.deps svg{min-width:58rem}
.deps svg text{font:11.5px "Inter",system-ui,sans-serif;fill:var(--ink)}
.deps svg .colhead{font-size:11px;fill:var(--muted);letter-spacing:.05em;text-transform:uppercase}
.deps svg .lane-name{font-size:13px;font-weight:600}
.deps svg .lane-code{font:11px ui-monospace,monospace;fill:var(--muted)}
.deps svg .lane{fill:#141d1b}
.deps svg .tag{font-size:9.5px;letter-spacing:.06em;font-weight:600;text-transform:uppercase}
.deps svg .gap-ids{font:10px ui-monospace,monospace;fill:var(--muted)}
.deps svg .node rect{fill:#141d1b;stroke:var(--line);stroke-width:1.2}
.deps svg .node.done rect{fill:#18241f;stroke:#4f7f6f}
.deps svg .node.done text{fill:var(--muted)}
.deps svg .node.done .tag{fill:#7fbfa8}
.deps svg .node.ready rect{fill:#14302a;stroke:var(--accent);stroke-width:2}
.deps svg .node.ready .tag{fill:var(--accent)}
.deps svg .node.blocked rect{fill:#2b2618;stroke:var(--amber);stroke-width:1.5;stroke-dasharray:5 4}
.deps svg .node.blocked .tag{fill:var(--amber)}
.deps svg .node.deferred rect{stroke:#5a6b64;stroke-dasharray:2 3}
.deps svg .node.deferred text{fill:var(--muted)}
.deps svg .edge{fill:none;stroke-width:1.4}
.deps svg .edge.satisfied{stroke:#4f7f6f;stroke-dasharray:4 4}
.deps svg .edge.unsatisfied{stroke:var(--amber);stroke-width:2}
.deps svg.focus .edge,.deps svg.focus .node{opacity:.25}
.deps svg.focus .edge.on,.deps svg.focus .node.on{opacity:1}
.deps svg a:focus-visible rect{outline:none;stroke:var(--ink);stroke-width:2.5}
.dep-keys{display:flex;flex-wrap:wrap;gap:.3rem 1.2rem;font-size:.78rem;color:var(--muted);margin:.6rem 0 0}
.dep-keys span{display:flex;align-items:center;gap:.4rem}
.dep-keys i{display:inline-block;width:18px;height:11px;border-radius:3px;border:1.5px solid}
.dep-keys .k-done{border-color:#4f7f6f;background:#18241f}.dep-keys .k-ready{border:2px solid var(--accent);background:#14302a}
.dep-keys .k-blocked{border:1.5px dashed var(--amber);background:#2b2618}.dep-keys .k-deferred{border:1.5px dotted #5a6b64}
.dep-keys .k-need,.dep-keys .k-met{width:22px;height:0;border-radius:0;border-width:2px 0 0}
.dep-keys .k-need{border-color:var(--amber)}.dep-keys .k-met{border-color:#4f7f6f;border-top-style:dashed}
.dep-details>summary{margin-top:.7rem;font-size:.85rem;color:var(--muted)}
.dep-details>summary:hover{color:var(--accent)}
.dep-lists{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,21rem),1fr));gap:.85rem;margin-top:.85rem}
.dep-lists section{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;padding:.9rem 1.1rem}
.dep-lists h3{font-size:1.02rem;margin-bottom:.2rem}
.dep-lists p{color:var(--muted);font-size:.84rem;margin:.15rem 0 .5rem}
.dep-lists ul{margin:0;padding-left:1.1rem;font-size:.9rem}
.dep-lists li{margin:.3rem 0}
.dep-lists li small{display:block;color:var(--muted);font-size:.8rem;line-height:1.35}
.dep-lists .coord{color:var(--amber)}
.dep-lists .pkg{font:11px ui-monospace,monospace;color:var(--muted);margin-right:.35rem}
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
"""

NODE_W, NODE_H, ROW_GAP = 232, 70, 10
LABEL_W, COL_GAP, HEAD_H, LANE_PAD = 168, 58, 30, 12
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


def svg(packages, view):
    """Swimlanes per package; columns by what a milestone waits for; arrows from need to dependent."""
    labels = {pid: package_label(p) for pid, p in packages.items()}
    nodes = {n["key"]: n for n in view["milestones"]}
    # Deferred milestones sit with the open ones at the depth of their unfinished needs, so a
    # deferred prerequisite of open work stays to its left.
    deepest = max((n["step"] for n in nodes.values()), default=1)
    columns = ["Done", "No unfinished needs"]
    columns += [f"Behind {s - 1} unfinished step{'s' if s > 2 else ''}" for s in range(2, deepest + 1)]

    def column(node):
        return node["step"]

    def x(col):
        return LABEL_W + col * (NODE_W + COL_GAP)

    width = x(len(columns)) - COL_GAP + 4
    lanes, positions, y = [], {}, HEAD_H
    for pid in lane_order(packages, view):
        mine = [n for n in view["milestones"] if n["package"] == pid]
        slots = {}
        for node in mine:
            col = column(node)
            row = slots.get(col, 0)
            slots[col] = row + 1
            positions[node["key"]] = (x(col), y + LANE_PAD + row * (NODE_H + ROW_GAP))
        rows = max(slots.values(), default=1)
        height = 2 * LANE_PAD + rows * NODE_H + (rows - 1) * ROW_GAP
        lanes.append((pid, y, height))
        y += height + 8
    total = y
    parts = [f'<defs><marker id="dep-arrow-need" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
             f'orient="auto-start-reverse"><path d="M0,0L10,5L0,10z" fill="var(--amber)"/></marker>'
             f'<marker id="dep-arrow-met" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" '
             f'orient="auto-start-reverse"><path d="M0,0L10,5L0,10z" fill="#4f7f6f"/></marker></defs>']
    for col, title in enumerate(columns):
        parts.append(f'<text class="colhead" x="{x(col) + 2}" y="18">{escape(title)}</text>')
    for pid, top, height in lanes:
        package = packages[pid]
        parts.append(f'<rect class="lane" x="0" y="{top}" width="{width}" height="{height}" rx="8"/>')
        name_lines = _wrap(package["name"], 22, 3)
        text_top = top + height / 2 - (len(name_lines) * 16 + 14) / 2 + 12
        spans = "".join(f'<tspan x="12" y="{text_top + i * 16:.1f}">{escape(line)}</tspan>' for i, line in enumerate(name_lines))
        parts.append(f'<a href="#{escape(pid, quote=True)}"><text class="lane-name">{spans}</text>'
                     f'<text class="lane-code" x="12" y="{text_top + len(name_lines) * 16 + 2:.1f}">{escape(labels[pid])}</text></a>')
    # Spread the ends of several arrows on one box side, ordered by the other end's height.
    links = [(need["milestone"], node["key"], need) for node in view["milestones"] for need in node["needs"]]
    leaving = {key: sorted((l for l in links if l[0] == key), key=lambda l: positions[l[1]][1]) for key in positions}
    arriving = {key: sorted((l for l in links if l[1] == key), key=lambda l: positions[l[0]][1]) for key in positions}

    def spread(items, link, top):
        n, i = len(items), items.index(link)
        return top + NODE_H * (.5 + (i - (n - 1) / 2) * min(.2, .6 / n))

    edges = []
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
        state = "satisfied" if need["satisfied"] else f"not yet ({STATUS_LABELS[nodes[need['milestone']]['status']].lower()})"
        about = (f"{labels[node['package']]} · {node['title']} needs {need['provides']} from "
                 f"{labels[nodes[need['milestone']]['package']]} · {nodes[need['milestone']]['title']}: {state}")
        edges.append(f'<path class="edge {kind}" data-from="{escape(need["milestone"], quote=True)}" '
                     f'data-to="{escape(node["key"], quote=True)}" d="{d}" marker-end="url(#dep-arrow-{marker})">'
                     f'<title>{escape(about)}</title></path>')
    parts += edges
    for node in view["milestones"]:
        nx, ny = positions[node["key"]]
        tag = STATUS_LABELS[node["status"]]
        if node["status"] == "done":
            tag = "✓ " + tag
        gaps = " ".join(node["gaps"])
        title_lines = _wrap(node["title"], CHARS_PER_LINE, 3)
        spans = "".join(f'<tspan x="{nx + 10}" y="{ny + 30 + i * 14}">{escape(line)}</tspan>' for i, line in enumerate(title_lines))
        about = [f"{labels[node['package']]} · {node['title']}", f"Status: {STATUS_LABELS[node['status']].lower()}"]
        about += [f"{'Has' if n['satisfied'] else 'Needs'} {n['provides']} from {labels[nodes[n['milestone']]['package']]}"
                  f" · {nodes[n['milestone']]['title']}" for n in node["needs"]]
        if node["unblocks"]:
            about.append("Makes ready when done: " + "; ".join(nodes[k]["title"] for k in node["unblocks"]))
        if node["downstream"]:
            about.append(f"Downstream: {len(node['downstream'])} unfinished milestone{'s' if len(node['downstream']) > 1 else ''}")
        parts.append(f'<a href="#{escape(node["package"], quote=True)}"><g class="node {node["status"]}" '
                     f'data-key="{escape(node["key"], quote=True)}"><title>{escape(chr(10).join(about))}</title>'
                     f'<rect x="{nx}" y="{ny}" width="{NODE_W}" height="{NODE_H}" rx="7"/>'
                     f'<text class="tag" x="{nx + 10}" y="{ny + 15}">{escape(tag)}</text>'
                     f'<text class="gap-ids" x="{nx + NODE_W - 10}" y="{ny + 15}" text-anchor="end">{escape(gaps)}</text>'
                     f'<text>{spans}</text></g></a>')
    return (f'<svg viewBox="0 0 {width} {total}" role="img" aria-labelledby="deps-title">'
            f'<title id="deps-title">Work-package milestones by package, with arrows from each prerequisite to the '
            f'milestone that needs it</title>{"".join(parts)}</svg>')


def html(packages, view, status_url, map_url):
    labels = {pid: package_label(p) for pid, p in packages.items()}
    nodes = {n["key"]: n for n in view["milestones"]}

    def name(key):
        node = nodes[key]
        return f'<span class="pkg">{escape(labels[node["package"]])}</span>{escape(node["title"])}'

    def gaps(node):
        return "".join(f' <a href="{escape(map_url, quote=True)}#{gap.lower()}">{escape(gap)}</a>' for gap in node["gaps"])

    def provides_from(after, key):
        return next(n["provides"] for n in nodes[after]["needs"] if n["milestone"] == key)

    def title(key):
        return f'{escape(nodes[key]["title"])} ({escape(labels[nodes[key]["package"]])})'

    def impact(node):
        return ". ".join(part[0].upper() + part[1:] for part in _impact(node, title, nodes))

    def ready_item(key):
        node = nodes[key]
        notes = [impact(node)] if node["downstream"] else []
        if node["shares_gap_with"]:
            notes.append('<span class="coord">Same gap as ' + "; ".join(title(k) for k in node["shares_gap_with"])
                         + ': coordinate before running together</span>')
        return f'<li>{name(key)}{gaps(node)}' + "".join(f'<small>{n}</small>' for n in notes) + '</li>'

    ready = "".join(ready_item(key) for key in view["ready"])
    waiting = "".join(
        f'<li>{name(key)}<small>Waits for '
        + "; ".join(f'{escape(n["provides"])} from <a href="#{escape(nodes[n["milestone"]]["package"], quote=True)}">'
                    f'{escape(labels[nodes[n["milestone"]]["package"]])}</a> '
                    f'({STATUS_LABELS[nodes[n["milestone"]]["status"]].lower()})'
                    for n in nodes[key]["needs"] if n["other_package"] and not n["satisfied"])
        + '</small></li>' for key in view["waiting_on_other_packages"])
    blocking = "".join(
        f'<li>{name(key)} <small>{STATUS_LABELS[nodes[key]["status"]]}. {impact(nodes[key])}.</small><small>Needed by: '
        + "; ".join(f'{title(after)} needs {escape(provides_from(after, key))}'
                    for after in nodes[key]["downstream"] if any(n["milestone"] == key for n in nodes[after]["needs"]))
        + '</small></li>' for key in view["bottlenecks"])
    satisfied = "".join(
        f'<li>{name(item["milestone"])}<small>{escape(item["provides"])}: done in '
        f'{escape(labels[nodes[item["source"]]["package"]])} · {escape(nodes[item["source"]]["title"])}</small></li>'
        for item in view["satisfied"])
    deferred = "".join(
        f'<li>{name(key)}{gaps(nodes[key])}'
        + ('<small>Still needs ' + "; ".join(title(n["milestone"]) for n in nodes[key]["needs"] if not n["satisfied"]) + '</small>'
           if any(not n["satisfied"] for n in nodes[key]["needs"]) else '')
        + '</li>' for key in view["deferred"])

    def panel(title, note, items, empty):
        body = f'<ul>{items}</ul>' if items else f'<p>{escape(empty)}</p>'
        return f'<section><h3>{escape(title)}</h3><p>{escape(note)}</p>{body}</section>'

    lists = "".join([
        panel(f"Ready · {len(view['ready'])}", READY_NOTE + " Milestones that address the same map gap are marked; "
              "sharing no gap does not prove they are independent.",
              ready, "Nothing: every open milestone waits for another."),
        panel(f"Waiting on other packages · {len(view['waiting_on_other_packages'])}",
              "Milestones that need unfinished work owned by another package.",
              waiting, "No unfinished milestone waits for another package."),
        panel(f"Blocking progress · {len(view['bottlenecks'])}",
              "Unfinished milestones that other work needs, most downstream work first. Makes ready lists the open "
              "milestones whose only unfinished need it is; downstream counts everything that waits on it.",
              blocking, "No unfinished milestone holds up another."),
        panel(f"Satisfied dependencies · {len(view['satisfied'])}",
              "Needs whose providing milestone is done.", satisfied, "None yet."),
        *([panel(f"Deferred · {len(view['deferred'])}", "Postponed by decision; not ready. Open work that needs them is blocked.", deferred, "")]
          if view["deferred"] else []),
    ])
    keys = ('<p class="dep-keys"><span><i class="k-done"></i>Done</span><span><i class="k-ready"></i>Ready: every need done</span>'
            '<span><i class="k-blocked"></i>Blocked by unfinished work</span><span><i class="k-deferred"></i>Deferred</span>'
            '<span><i class="k-need"></i>Unfinished need</span><span><i class="k-met"></i>Satisfied need</span>'
            '<span>Hover a milestone to trace its needs · click to open its package</span></p>')
    return (f'<section id="dependencies"><h2>Dependencies</h2>'
            f'<p class="intro">Each lane is a work package and each box a milestone. An arrow runs from a milestone to '
            f'the milestone that needs its result. Milestones, their state and their needs are kept in '
            f'<a href="{escape(status_url, quote=True)}">status.json</a>; readiness and blocking are derived from them.</p>'
            f'<div class="deps"><div class="scroll">{svg(packages, view)}</div>{keys}</div>'
            f'<details class="dep-details"><summary>Show ready, waiting, blocking and deferred lists</summary>'
            f'<div class="dep-lists">{lists}</div></details></section>')
