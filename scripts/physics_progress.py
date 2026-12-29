"""Progress tracks for the Physics Completion dashboard.

Each track answers one of the project's success criteria:

  iso9283     How closely the simulator reproduces COPacabana's ISO 9283 runs (DaRUS-4614).
  coverage    How many phenomena PHYSICS.md defines, and how many each layer models.
  accuracy    How close autocal's applied firmware parameters are to the simulated truth.
  robustness  How autocal behaves under injected disturbances and unmodelled physics.
  speed       How long a full autocal takes once it is good enough.

Inputs, all optional so the committed registry snapshot stays reproducible:

  physics measurements  rows of physics/history.json plus measurements.json on the
                        physics-benchmark-history branch (metrics with a "track")
  autocal results       results.jsonl on the benchmark-history branch (Node.js CI)
  coverage history      the overview matrix replayed over the Git history of main

This module only arranges data into charts. Measurements are made by the producers named in
scripts/collect_physics_measurements.py and autocal/tools/benchmark_history.py.
"""
from collections import defaultdict
import re
from datetime import datetime
from functools import lru_cache
import hashlib
import json
from pathlib import Path, PurePosixPath
from statistics import median
import subprocess
import sys

from physics_map import coverage, coverage_counts, map_rows, phenomena

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, MACHINES, observation_protocol  # noqa: E402

TRACKS = ("iso9283", "robustness")
LABELS = {"slideprinter": "Slideprinter", "hangprinter_3": "HP3", "hangprinter_4": "HP4", "hangprinter_5": "HP5",
          "hangprinter_5_pulley_reduced": "HP5r",
          "hangprinter_3_hyst_stickslip": "HP3 stress",
          "hangprinter_5_pulley_reduced_hyst_stickslip": "HP5r stress"}
# Layers in display order. The development repos are hidden unless the page shows them.
COVERAGE_SERIES = (("total", "Defined in PHYSICS.md", False), ("sim", "Simulator", False),
                   ("rrf", "ReprapFirmware", False), ("klipper", "Klipper", False),
                   ("autocal", "Autocal", False), ("flex", "Flex compensation dev", True),
                   ("fwd", "Forward transform dev", True))


def when(date):
    """Sort key for ISO dates written with different UTC offsets."""
    return datetime.fromisoformat(date.replace("Z", "+00:00")).timestamp()


def label(name):
    """Readable series names: machines, and CircPath cases such as 40_Apc_Load13900_V25."""
    if name in LABELS:
        return LABELS[name]
    case = re.fullmatch(r"\d+_(Std|Apc)_Load(\d+)(?:_V(\d+))?", name)
    if case:
        preload = "standard preload" if case[1] == "Std" else f"adaptive preload {case[3]} %"
        return f"{int(case[2]) / 1000:g} kg, {preload}"
    return name


def point(date, commit, value, status="ok", note=None, protocol=None):
    return {"date": date, "commit": commit, "value": value, "status": status, **({"note": note} if note else {}),
            **({"protocol": protocol} if protocol else {})}


def chart(chart_id, title, unit, points_by_series, *, note="", direction="Lower is better", hidden=(), zero=True,
          menu=None, references=(), scale="linear", events=(), development=(), details=None):
    """A chart spec. Series keep a fixed colour slot in their given order; references (baselines a
    series should beat, or a ceiling such as the number of defined phenomena) draw as neutral
    dashed lines outside the categorical palette. Detail series (name -> the summary line they
    belong to) start hidden behind a toggle and share that line's colour."""
    details = details or {}
    series, colour, slots = [], 0, {}
    for name, points in points_by_series.items():
        if not points:
            continue
        detail = name in details
        entry = {"name": name, "hidden": detail or name in hidden, "reference": name in references, "points": points,
                 **({"dev": True} if name in development else {}), **({"detail": True} if detail else {})}
        if detail and details[name] in slots:
            entry["colour"] = slots[details[name]]
        elif not entry["reference"]:
            entry["colour"] = slots[name] = colour
            colour += 1
        series.append(entry)
    return {"id": chart_id, "title": title, "menu": menu or title, "unit": unit, "note": note,
            "direction": direction, "zero": zero, "scale": scale, "series": series, "events": list(events)}


# --- Coverage ------------------------------------------------------------------------------

def _git(root, *args):
    return subprocess.run(["git", *args], cwd=root, check=True, capture_output=True, text=True).stdout


def coverage_history(root=ROOT, ref="HEAD"):
    """Counts at every first-parent commit that changed PHYSICS.md or the map. Revisions the
    current parser cannot read (before the overview matrix existed) are skipped and counted."""
    log = _git(root, "log", "--first-parent", "--reverse", "--format=%H %cI", ref, "--",
               "PHYSICS.md", "PHYSICS_implementation_map.md")
    history, skipped = [], 0
    for line in log.splitlines():
        commit, date = line.split()
        try:
            ids = phenomena(_git(root, "show", f"{commit}:PHYSICS.md"))
            counts = coverage_counts(ids, coverage(map_rows(_git(root, "show", f"{commit}:PHYSICS_implementation_map.md"))))
        except (subprocess.CalledProcessError, ValueError, KeyError):
            skipped += 1
            continue
        history.append({"commit": commit, "date": date, "counts": counts})
    return {"points": history, "skipped_revisions": skipped}


def coverage_chart(history, current):
    rows = list(history["points"]) if history else []
    series = {}
    for key, name, _ in COVERAGE_SERIES:
        series[name] = [point(row["date"], row["commit"], row["counts"][key]) for row in rows]
    skipped = history.get("skipped_revisions", 0) if history else 0
    note = ("A layer counts a phenomenon when its overview-matrix cell is implemented (●) or gated (◐) in any "
            "clause. Mitigations (≈), diagnostics (◇), interfaces (↗), exceptions and gaps do not count. "
            "Autocal therefore excludes disturbances it only tolerates. Coverage is not confidence: the "
            "panel above the phenomenon inventory shows which effects have real-data evidence.")
    if skipped:
        note += (f" {skipped} earlier revision{'s' if skipped > 1 else ''} predate{'' if skipped > 1 else 's'} "
                 "the current matrix format and are not plotted.")
    return chart("coverage", "Phenomena defined and modelled per layer", "phenomena", series, note=note,
                 menu="Phenomena modelled per layer", references={"Defined in PHYSICS.md"},
                 direction="Higher is more coverage", hidden={n for _, n, h in COVERAGE_SERIES if h},
                 development={n for _, n, h in COVERAGE_SERIES if h})


# --- Physics measurements -----------------------------------------------------------------

def protocol_change(before, after):
    """What differs between two measurement protocols, as readable names: an edited input file
    by its file name, any other protocol entry by its key."""
    changed = []
    for key in sorted(set(before) | set(after)):
        old, new = before.get(key), after.get(key)
        if old == new:
            continue
        if isinstance(old, dict) and isinstance(new, dict):
            changed += [PurePosixPath(name).name for name in sorted(set(old) | set(new)) if old.get(name) != new.get(name)]
        else:
            changed.append(key.replace("_", " "))
    return changed


def protocol_events(series, protocols):
    """Revisions where a series' measurement protocol differs from its previous measured revision.
    Lines break there (the renderer never joins points of different protocols) and the chart marks
    the revision, naming what changed. Revisions where several series change together share one event."""
    events = {}
    for entry in series:
        previous, seen = None, set()
        for p in entry["points"]:
            fp = p.get("protocol")
            if fp is None:
                continue
            if previous is not None and fp != previous:
                event = events.setdefault(p["commit"], {"commit": p["commit"], "date": p["date"], "series": [],
                                                        "changed": [], "returning": True})
                event["series"].append(entry["name"])
                for name in protocol_change(protocols.get(previous, {}), protocols.get(fp, {})):
                    if name not in event["changed"]:
                        event["changed"].append(name)
                event["returning"] &= fp in seen
            seen.add(fp)
            previous = fp
    result = []
    for event in events.values():
        names = event["series"]
        who = names[0] if len(names) == 1 else f"{len(names)} series"
        what = ", ".join(event["changed"]) or "protocol inputs"
        text = f"Measurement protocol changed for {who}: {what} differs."
        if event["returning"]:
            text += " Same protocol as an earlier revision."
        result.append({"commit": event["commit"], "date": event["date"], "text": text})
    return result


def merged_protocol(names, protocols):
    """One protocol for a summary line, built from its members' protocols. Entries all members share
    stay as they are, input files are pooled, and anything else that differs is kept per member, so a
    change in any member shows as a change of the summary line."""
    merged = {}
    for key in sorted({key for protocol in protocols for key in protocol}):
        values = [protocol.get(key) for protocol in protocols]
        if all(isinstance(value, dict) for value in values):
            pooled = {}
            for name, value in zip(names, values):
                for item, digest in value.items():
                    pooled[item if pooled.get(item, digest) == digest else f"{item} ({name})"] = digest
            merged[key] = pooled
        elif all(value == values[0] for value in values):
            merged[key] = values[0]
        else:
            merged[key] = dict(zip(names, values))
    return merged


def mean_points(members, names, protocols):
    """One summary line across all member revisions. Take the mean when every member has
    a value and mark a gap with the number missing otherwise. A revision is over its limit
    when any member is. Combine the protocols when all members reported an attempt."""
    by_commit = [{p["commit"]: p for p in points} for points in members]
    revisions = {p["commit"]: p["date"] for points in members for p in points}
    commits = sorted(revisions, key=lambda commit: when(revisions[commit])) if all(revisions.values()) else revisions
    result = []
    for commit in commits:
        points = [table.get(commit) for table in by_commit]
        present = [(name, p) for name, p in zip(names, points) if p is not None]
        prints = [p.get("protocol") for _, p in present]
        protocol = None
        if len(present) == len(members) and any(prints):
            protocol = hashlib.sha256("\n".join(f"{name} {fp}" for (name, _), fp in zip(present, prints)).encode()).hexdigest()
            protocols.setdefault(protocol, merged_protocol([name for name, _ in present],
                                                           [protocols.get(fp) or {} for fp in prints]))
        values = [p["value"] for _, p in present if p["value"] is not None]
        statuses = {p["status"] for _, p in present}
        if len(values) == len(members):
            status = "failed" if "failed" in statuses else "ok"
            result.append(point(revisions[commit], commit, sum(values) / len(values), status, protocol=protocol))
        else:
            missing = len(members) - len(values)
            status = "error" if not values and statuses <= {"error"} else "unavailable"
            result.append(point(revisions[commit], commit, None, status, f"{missing} of {len(members)} runs have no value",
                                protocol=protocol))
    return result


def select_attempt(attempts):
    """The attempt a chart shows for one commit and series: a measured value beats an execution
    error, then the latest record time wins, then the later position in the history (rows recorded
    before record times existed). Superseded failures and values measured under another protocol
    are named in its note."""
    position, chosen = max(attempts, key=lambda item: (item[1]["value"] is not None,
                                                       item[1].get("recorded_at") or "", item[0]))
    notes = []
    failed = sum(1 for _, row in attempts if row is not chosen and row["status"] in ("error", "failed"))
    if failed:
        notes.append(f"{failed} other failed attempt{'s' if failed > 1 else ''} on this commit")
    others = sorted({row["value"] for _, row in attempts
                     if row["fingerprint"] != chosen["fingerprint"] and row["value"] is not None})
    if others:
        notes.append("another protocol measured " + ", ".join(f"{v:.4g}" for v in others))
    if notes:
        note = "; ".join(notes)
        chosen = dict(chosen, detail=f"{chosen['detail']}; {note}" if chosen.get("detail") else note)
    return chosen


def measurement_charts(data, track, dates):
    """Charts for the metrics of one track: one line per observable, broken and marked where its
    measurement protocol changes. A metric may split into several views, each naming its series and
    the reference lines they should beat. Package metrics (track None) keep undated points, which
    plot in recorded order; tracks plot by commit date and drop undated points."""
    metrics = [m for m in data["metrics"] if m.get("track") == track]
    attempts = defaultdict(list)
    protocols = {}
    for position, row in enumerate(data["history"]):
        attempts[(row["metric"], row["series"], row["commit"])].append((position, row))
        protocols[row["fingerprint"]] = row.get("protocol") or {}
    latest = {key: select_attempt(rows) for key, rows in attempts.items()}
    charts = []
    for metric in metrics:
        by_series = defaultdict(list)
        for (metric_id, name, commit), row in latest.items():
            if metric_id != metric["id"]:
                continue
            date = row.get("date") or dates(commit)
            if date is None and track is not None:
                continue
            status = {"passed": "ok", "reported": "ok"}.get(row["status"], row["status"])
            by_series[name].append(point(date, commit, row["value"], status, row.get("detail"), row["fingerprint"]))
        for points in by_series.values():
            if all(p["date"] for p in points):
                points.sort(key=lambda p: when(p["date"]))
        views = metric.get("views") or [{"id": metric["id"]}]
        groups = {name: members for view in views for name, members in view.get("means", {}).items()}
        for name, members in groups.items():
            by_series[name] = mean_points([by_series.get(member, []) for member in members], members, protocols)
        assigned = {name for view in views for name in (*view.get("series", {}), *view.get("references", {}),
                                                         *view.get("means", {}),
                                                         *(m for ms in view.get("means", {}).values() for m in ms))}
        for index, view in enumerate(views):
            names = {**view.get("series", {}), **view.get("references", {})}
            means = view.get("means", {})
            if means:
                # Summary lines first; their members follow as hidden detail lines.
                names = {name: name for name in means}
                names.update({member: label(member) for members in means.values() for member in members})
            elif not names:
                names = {name: label(name) for name in by_series if name not in groups}
            elif index == 0:
                # Series no view names still appear, under their own names.
                names.update({name: label(name) for name in by_series if name not in assigned})
            ordered = {names[name]: by_series[name] for name in names if name in by_series}
            references = {names[name] for name in view.get("references", {})}
            hidden = {label(name) for name in metric.get("hidden_series", ())}
            details = {label(member): name for name, members in means.items() for member in members}
            spec = chart(view["id"], view.get("title", metric.get("title", metric["name"])), metric["unit"], ordered,
                         note=view.get("note", metric.get("note", metric["scope"])), direction=metric["direction"],
                         menu=view.get("menu", metric.get("menu", metric["name"])), hidden=hidden,
                         references=references, scale=view.get("scale", metric.get("scale", "linear")),
                         details=details)
            if details:
                spec["details_label"] = view.get("details_label", "Show each line")
            spec["events"] = protocol_events(spec["series"], protocols)
            charts.append(spec)
    return charts


# --- Autocal benchmark history ------------------------------------------------------------

def _aggregate(rows, value, missing="not recorded"):
    """Median of successful repeats per (machine, commit). Every revision keeps a point:
    a failed run is an "error" gap and a run without this value an "unavailable" gap,
    each with its reason, so lines never bridge them."""
    groups = defaultdict(list)
    for row in rows:
        groups[(row["machine"], row["commit"], observation_protocol(row))].append(row)
    result = defaultdict(list)
    for (machine, commit, protocol), group in groups.items():
        successes = [r for r in group if r["status"] == "ok"]
        rejected = [r for r in group if r["status"] == "rejected"]
        found = [v for v in (value(r) for r in successes) if v is not None]
        date = group[0]["date"]
        notice = None
        if rejected:
            notice = f"{len(rejected)} of {len(group)} calibrations rejected. No parameters applied."
            if fit := rejected[-1].get("rejected_fit_mm"):
                notice += (f" Last rejected fit in mm, uncertainty {fit['uncertainty']:.4f}, "
                           f"prediction error {fit['prediction']:.4f}, coordinate error {fit['coordinate_error']:.4f}.")
        if found:
            result[machine].append(point(date, commit, median(found), note=notice, protocol=protocol))
        elif successes:
            reason = missing(successes[0]) if callable(missing) else missing
            if notice:
                reason += ". " + notice
            result[machine].append(point(date, commit, None, "unavailable", reason, protocol))
        elif len(rejected) == len(group):
            result[machine].append(point(date, commit, None, "rejected", notice, protocol))
        else:
            reasons = ", ".join(sorted({r["status"] for r in group}))
            result[machine].append(point(date, commit, None, "error", f"run failed: {reasons}", protocol))
    for points in result.values():
        points.sort(key=lambda p: when(p["date"]))
    return result


def _per_machine(rows, machines, value, missing="not recorded"):
    aggregated = _aggregate([r for r in rows if r["machine"] in machines], value, missing)
    return {label(m): aggregated.get(m, []) for m in machines}


def _anchor_distance(name):
    def value(row):
        errors = row.get("anchor_errors_mm", {}).get(name)
        return None if errors is None else sum(v * v for v in errors) ** 0.5
    return value


def _minutes(key):
    return lambda row: None if row.get(key) is None else row[key] / 60


def _stiffness(row):
    return (row.get("line_stiffness") or {}).get("error_pct")


def _stiffness_missing(row):
    if "line_stiffness" in row:
        return row["line_stiffness"].get("note") or "stiffness truth unknown"
    if "anchor_errors_mm" in row:
        return "autocal left M666 S at its configured value"
    return "not scored: before the per-parameter scorer and not backfilled"


AUTOCAL_PROTOCOLS = {
    "earlier": "Earlier calibration inputs",
    "firmware-anchor": "Calibration used stored anchor positions to estimate rope loads",
    "simulator-force": "Calibration could use rope forces from the simulator",
    "command-filtered": "Calibration used commanded forces and stored anchor positions",
    "hardware-v1": "Calibration uses firmware replies and encoder-based estimates",
    "unknown": "Calibration inputs could not be verified",
}
AUTOCAL_BREAKS_NOTE = "Breaks mark changes in the inputs used for calibration."


ANCHORS_MISSING = "no per-anchor score: before the per-parameter scorer and not backfilled"
CONVERGENCE_MISSING = "selected fit never reached 2 mm, or the run's log cannot date it"


def autocal_charts(rows):
    scenario_machines = tuple(machine for machine, scenario in BENCHMARK_SCENARIOS.items()
                              if not scenario.get("planar_scene"))
    accuracy = []
    for machine in MACHINES:
        mine = [r for r in rows if r["machine"] == machine]
        anchors = sorted({name for r in mine for name in r.get("anchor_errors_mm", {})})
        series = {"Largest coordinate error": _aggregate(mine, lambda r: r.get("accuracy_mm")).get(machine, [])}
        for name in anchors:
            series[f"Anchor {name}"] = _aggregate(mine, _anchor_distance(name), ANCHORS_MISSING).get(machine, [])
        accuracy.append(chart(f"accuracy-{machine}", f"{label(machine)} anchor error", "mm", series,
                              menu=f"{label(machine)}: anchor positions", scale="log",
                              note="How far each anchor ends up from its true position. \"Largest coordinate error\" "
                                   "is the older one-number summary."))
    accuracy.append(chart("accuracy-stiffness", "Line stiffness M666 S error", "%", menu="All machines: line stiffness (M666 S)",
                          points_by_series=
                          _per_machine(rows, MACHINES, _stiffness, _stiffness_missing), zero=True,
                          direction="Toward zero",
                          note="How far the calibrated line stiffness is from the true one. "
                               "Gaps where autocal didn't change it."))
    robustness = [
        chart("robustness-autocal-anchors", "Full autocal with injected unmodelled physics: anchor error", "mm",
              menu="Unmodelled physics: anchor positions", points_by_series=
              _per_machine(rows, scenario_machines, lambda r: r.get("accuracy_mm")),
              note="These machines have softer lines, lingering stretch and extra friction. The reeved machine also has bearing friction."),
        chart("robustness-autocal-stiffness", "Full autocal with injected unmodelled physics: M666 S error", "%",
              menu="Unmodelled physics: line stiffness (M666 S)", points_by_series=
              _per_machine(rows, scenario_machines, _stiffness, _stiffness_missing), direction="Toward zero",
              note="Calibrated line stiffness on those machines. Hysteresis that autocal mistakes for stiffness shows up here."),
    ]
    speed = [
        chart("speed-total", "Simulated machine time for a full autocal", "min", menu="Machine time for a full calibration",
              points_by_series=_per_machine(rows, MACHINES, _minutes("total_sim_s")),
              note="Simulated machine time from start until the calibration is applied."),
        chart("speed-converged", "Simulated time until every anchor coordinate is within 2 mm", "min",
              menu="Machine time until anchors are within 2 mm", points_by_series=
              _per_machine(rows, MACHINES, _minutes("convergence_sim_s"), CONVERGENCE_MISSING),
              note="Simulated time until every anchor coordinate is within 2 mm. Gaps mean it never got there, "
                   "or the run's timing wasn't recorded."),
        chart("speed-wall", "Computer time for a full calibration", "min", menu="Computer time in CI",
              points_by_series=_per_machine(rows, MACHINES, _minutes("wall_s")), scale="log",
              note="Computer time varies with runner load. A doubling of time takes the same space "
                   "anywhere on the chart."),
        chart("speed-sweeps", "Measurement sweeps per calibration", "sweeps", menu="Measurement sweeps",
              points_by_series=_per_machine(rows, MACHINES, lambda row: row.get("sweeps")),
              note="A sweep is a path for measuring cable lengths. This counts paths used in the fit, including initial paths when reused."),
        chart("speed-points", "Measured positions used in each calibration", "positions", menu="Measured positions",
              points_by_series=_per_machine(rows, MACHINES, lambda row: row.get("points")),
              note="A path can contain many readings or just a few. Each settled position counts once, even when several cables are measured there."),
    ]
    for spec in (*accuracy, *robustness, *speed):
        changes = protocol_events(spec["series"], {})
        for event in changes:
            protocols = {p["protocol"] for series in spec["series"] for p in series["points"]
                         if p["commit"] == event["commit"]}
            event["text"] = ". ".join(AUTOCAL_PROTOCOLS.get(name, AUTOCAL_PROTOCOLS["unknown"])
                                      for name in sorted(protocols)) + "."
        spec["events"] = changes
    return accuracy, robustness, speed


def build(data, *, autocal_rows=None, coverage=None, dates=lambda commit: None):
    """Sections of charts. Tracks without inputs keep a placeholder explaining where data comes from."""
    accuracy, robustness, speed = autocal_charts(autocal_rows) if autocal_rows is not None else ([], [], [])
    current = data["coverage"]
    return [
        {"id": "iso9283", "title": "Simulator vs COPacabana ISO 9283 runs", "tab": "Simulator vs real robot",
         "intro": "How closely the simulator matches the real COPacabana robot. The headline fits frame and home "
                  "geometry on one PlaneA run, then scores the simulator blind on 7 unseen PlaneA runs and 8 circle "
                  "paths so physics changes stand out. Lower is better.",
         "charts": measurement_charts(data, "iso9283", dates)},
        {"id": "coverage", "title": "Phenomenon coverage", "tab": "Physics coverage",
         "intro": "How many physical effects PHYSICS.md lists, and how many each part of the software models.",
         "charts": [coverage_chart(coverage, current)] if coverage else [],
         "current": current},
        {"id": "accuracy", "title": "Autocal accuracy", "tab": "Calibration accuracy",
         "intro": "How close are the calibrated values to the simulated machine? " + AUTOCAL_BREAKS_NOTE,
         "charts": accuracy},
        {"id": "robustness", "title": "Autocal robustness", "tab": "Calibration robustness",
         "intro": "How much worse does calibration get with bad data, or on a machine with physics autocal "
                  "doesn't know about?",
         "charts": measurement_charts(data, "robustness", dates) + robustness},
        {"id": "speed", "title": "Autocal speed", "tab": "Calibration speed",
         "intro": AUTOCAL_BREAKS_NOTE + " In stress cases, lines stay stretched after unloading, "
                  "winches can stick and slip, and HP5r adds pulley friction.",
         "charts": speed},
    ]


def read_autocal_results(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]


@lru_cache(maxsize=1)
def _archived_labels(root):
    """Reuse labels from the last dashboard before main was rewritten.

    Full clones carry this snapshot on physics-benchmark-history. Do not fetch
    old source trees or change the commit IDs in experimental fingerprints.
    """
    snapshot = "e77c3892a46e2e0775a5a1f9f4091b9b6951d283:dashboard.json"
    try:
        archived = json.loads(_git(root, "show", snapshot))
    except subprocess.CalledProcessError:
        return {}, {}
    return archived["commit_dates"], archived["commit_subjects"]


def commit_subjects(root, sections):
    """First lines of the commit messages behind every plotted revision, for hover text. Use archived
    labels for revisions that disappeared from the local clone in the rewrite."""
    commits = sorted({p["commit"] for section in sections for spec in section["charts"]
                      for s in spec["series"] for p in s["points"] if re.fullmatch("[0-9a-f]{40}", p["commit"])})
    if not commits:
        return {}
    subjects = {commit: subject for commit, (_, subject) in commit_info(root, commits).items()}
    if len(subjects) < len(commits):
        _, old = _archived_labels(root)
        subjects.update({sha: old[sha] for sha in commits if sha not in subjects and sha in old})
    return subjects


def commit_info(root, commits):
    """Commit date and subject for each commit present in the local clone."""
    commits = sorted(set(commits))
    if not commits:
        return {}
    log = subprocess.run(["git", "log", "--no-walk=unsorted", "--ignore-missing", "--stdin", "--format=%H %cI %s"],
                         cwd=root, input="\n".join(commits) + "\n", capture_output=True, text=True).stdout
    return {sha: (date, subject) for sha, date, subject in
            (line.split(" ", 2) for line in log.splitlines() if line.count(" ") >= 2)}


def commit_dates(root=ROOT):
    cache = {}

    def lookup(commit):
        if commit not in cache:
            try:
                cache[commit] = _git(root, "show", "-s", "--format=%cI", commit).strip() or None
            except subprocess.CalledProcessError:
                cache[commit] = _archived_labels(root)[0].get(commit)
        return cache[commit]
    return lookup
