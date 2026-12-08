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
import json
from pathlib import Path
from statistics import median
import subprocess
import sys

from physics_map import coverage, coverage_counts, map_rows, phenomena

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, MACHINES  # noqa: E402

TRACKS = ("iso9283", "robustness")
BASE_MACHINES = tuple(m for m in MACHINES if m not in BENCHMARK_SCENARIOS)
LABELS = {"hangprinter_3": "HP3", "hangprinter_4": "HP4", "hangprinter_5": "HP5",
          "hangprinter_5_pulley_reduced": "HP5r",
          "hangprinter_3_hyst_stickslip": "HP3 + hysteresis, stick-slip",
          "hangprinter_5_pulley_reduced_hyst_stickslip": "HP5r + hysteresis, stick-slip, bearings"}
# Layers in display order. The development repos are hidden until selected.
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


def point(date, commit, value, status="ok", note=None):
    return {"date": date, "commit": commit, "value": value, "status": status, **({"note": note} if note else {})}


def chart(chart_id, title, unit, points_by_series, *, note="", direction="Lower is better", hidden=(), zero=True,
          menu=None):
    series = [{"name": name, "hidden": name in hidden, "points": points}
              for name, points in points_by_series.items() if points]
    return {"id": chart_id, "title": title, "menu": menu or title, "unit": unit, "note": note,
            "direction": direction, "zero": zero, "series": series}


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
            "Autocal therefore excludes disturbances it only tolerates. "
            f"Currently {current['total']} defined: simulator {current['sim']}, RRF {current['rrf']}, "
            f"Klipper {current['klipper']}, autocal {current['autocal']}, flex {current['flex']}, "
            f"forward {current['fwd']}.")
    if skipped:
        note += (f" {skipped} earlier revision{'s' if skipped > 1 else ''} predate{'' if skipped > 1 else 's'} "
                 "the current matrix format and are not plotted.")
    return chart("coverage", "Phenomena defined and modelled per layer", "phenomena", series, note=note,
                 menu="Phenomena modelled per layer",
                 direction="Higher is more coverage", hidden={n for _, n, h in COVERAGE_SERIES if h})


# --- Physics measurements -----------------------------------------------------------------

def protocol_series(name, by_protocol):
    """One series per protocol of a named observable, oldest first. Lines never join
    measurements made under different protocols: each keeps its fingerprint, shares the
    observable's colour, and all but the newest are dashed."""
    order = sorted(by_protocol, key=lambda fp: min((when(p["date"]) for p in by_protocol[fp] if p["date"]),
                                                   default=0))
    series = []
    for index, fp in enumerate(order):
        points = by_protocol[fp]
        if len(order) > 1:
            start = min((p["date"] for p in points if p["date"]), default=None, key=when)
            since = f", from {start[:10]}" if start else ""
            title = f"{name} · protocol {index + 1}/{len(order)} ({fp[:8]}{since})"
        else:
            title = name
        # A protocol that never produced a value keeps its legend entry and data-table column,
        # so its failures stay visible next to the protocols that did measure.
        if not any(p["value"] is not None for p in points):
            title += " · no successful measurement"
        series.append({"name": title, "protocol": fp, "dashed": index < len(order) - 1, "points": points})
    return series


def select_attempt(attempts):
    """The attempt a chart shows for one commit, series and protocol: a measured value beats an
    execution error, then the latest record time wins, then the later position in the history
    (rows recorded before record times existed). Superseded failures are named in its note."""
    position, chosen = max(attempts, key=lambda item: (item[1]["value"] is not None,
                                                       item[1].get("recorded_at") or "", item[0]))
    failed = sum(1 for _, row in attempts if row is not chosen and row["status"] in ("error", "failed"))
    if failed:
        note = f"{failed} other failed attempt{'s' if failed > 1 else ''} on this commit"
        chosen = dict(chosen, detail=f"{chosen['detail']}; {note}" if chosen.get("detail") else note)
    return chosen


def measurement_charts(data, track, dates):
    """Charts for the metrics of one track. Package metrics (track None) keep undated points,
    which plot in recorded order; tracks plot by commit date and drop undated points."""
    metrics = [m for m in data["metrics"] if m.get("track") == track]
    attempts = defaultdict(list)
    for position, row in enumerate(data["history"]):
        attempts[(row["metric"], row["series"], row["commit"], row["fingerprint"])].append((position, row))
    latest = {key: select_attempt(rows) for key, rows in attempts.items()}
    charts = []
    for metric in metrics:
        grouped = defaultdict(lambda: defaultdict(list))
        for (metric_id, name, commit, fp), row in latest.items():
            if metric_id != metric["id"]:
                continue
            date = row.get("date") or dates(commit)
            if date is None and track is not None:
                continue
            status = {"passed": "ok", "reported": "ok"}.get(row["status"], row["status"])
            grouped[label(name)][fp].append(point(date, commit, row["value"], status, row.get("detail")))
        series = []
        for colour, (name, by_protocol) in enumerate(grouped.items()):
            for points in by_protocol.values():
                if all(p["date"] for p in points):
                    points.sort(key=lambda p: when(p["date"]))
            for entry in protocol_series(name, by_protocol):
                entry["colour"] = colour
                entry["hidden"] = name in set(metric.get("hidden_series", ()))
                series.append(entry)
        charts.append({"id": metric["id"], "title": metric["name"], "menu": metric.get("menu", metric["name"]),
                       "unit": metric["unit"], "note": metric["scope"],
                       "direction": metric["direction"], "zero": True, "series": series})
    return charts


# --- Autocal benchmark history ------------------------------------------------------------

def _aggregate(rows, value, missing="not recorded"):
    """Median of successful repeats per (machine, commit). Every revision keeps a point:
    a failed run is an "error" gap and a run without this value an "unavailable" gap,
    each with its reason, so lines never bridge them."""
    groups = defaultdict(list)
    for row in rows:
        groups[(row["machine"], row["commit"])].append(row)
    result = defaultdict(list)
    for (machine, commit), group in groups.items():
        successes = [r for r in group if r["status"] == "ok"]
        found = [v for v in (value(r) for r in successes) if v is not None]
        date = group[0]["date"]
        if found:
            result[machine].append(point(date, commit, median(found)))
        elif successes:
            reason = missing(successes[0]) if callable(missing) else missing
            result[machine].append(point(date, commit, None, "unavailable", reason))
        else:
            reasons = ", ".join(sorted({r["status"] for r in group}))
            result[machine].append(point(date, commit, None, "error", f"run failed: {reasons}"))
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


ANCHORS_MISSING = "no per-anchor score: before the per-parameter scorer and not backfilled"
CONVERGENCE_MISSING = "selected fit never reached 2 mm, or the run's log cannot date it"


def autocal_charts(rows):
    scenario_machines = tuple(BENCHMARK_SCENARIOS)
    accuracy = []
    for machine in BASE_MACHINES:
        mine = [r for r in rows if r["machine"] == machine]
        anchors = sorted({name for r in mine for name in r.get("anchor_errors_mm", {})})
        series = {"Largest coordinate error": _aggregate(mine, lambda r: r.get("accuracy_mm")).get(machine, [])}
        for name in anchors:
            series[f"Anchor {name}"] = _aggregate(mine, _anchor_distance(name), ANCHORS_MISSING).get(machine, [])
        accuracy.append(chart(f"accuracy-{machine}", f"{label(machine)} anchor error", "mm", series,
                              menu=f"{label(machine)}: anchor positions",
                              note="Largest coordinate error is the long-running accuracy_mm. Anchor lines are each "
                                   "anchor's distance from truth, available from the per-parameter scorer onward."))
    accuracy.append(chart("accuracy-stiffness", "Line stiffness M666 S error", "%", menu="All machines: line stiffness (M666 S)",
                          points_by_series=
                          _per_machine(rows, BASE_MACHINES, _stiffness, _stiffness_missing), zero=True,
                          direction="Toward zero",
                          note="Applied M666 S minus the scene's elastic EA (L1), relative to that EA. "
                               "Missing where autocal left S at its configured value."))
    robustness = [
        chart("robustness-autocal-anchors", "Full autocal with injected unmodelled physics: anchor error", "mm",
              menu="Unmodelled physics: anchor positions", points_by_series=
              _per_machine(rows, scenario_machines, lambda r: r.get("accuracy_mm")),
              note="Seeded imperfect machines with 0.9 × EA, line hysteresis (35 %, 90 s), 4 × motor friction and "
                   "stick-slip, plus 0.002 N·m wheel bearings on HP5r. Largest anchor coordinate error in the "
                   "top-anchor frame."),
        chart("robustness-autocal-stiffness", "Full autocal with injected unmodelled physics: M666 S error", "%",
              menu="Unmodelled physics: line stiffness (M666 S)", points_by_series=
              _per_machine(rows, scenario_machines, _stiffness, _stiffness_missing), direction="Toward zero",
              note="Applied S against the scene's elastic EA. Hysteresis absorbed into S appears here."),
    ]
    speed = [
        chart("speed-total", "Simulated machine time for a full autocal", "min", menu="Machine time for a full calibration",
              points_by_series=
              _per_machine(rows, BASE_MACHINES, _minutes("total_sim_s")),
              note="Time the machine spends from start to applied calibration, in simulated minutes."),
        chart("speed-converged", "Simulated time until every anchor coordinate is within 2 mm", "min",
              menu="Machine time until anchors are within 2 mm", points_by_series=
              _per_machine(rows, BASE_MACHINES, _minutes("convergence_sim_s"), CONVERGENCE_MISSING),
              note="Gaps where the selected fit never reached 2 mm."),
        chart("speed-wall", "CI wall time for a full autocal", "min", menu="Computer time in CI",
              points_by_series=
              _per_machine(rows, BASE_MACHINES, _minutes("wall_s")),
              note="Single-threaded GitHub runner time including simulation; varies with runner load."),
    ]
    return accuracy, robustness, speed


def build(data, *, autocal_rows=None, coverage=None, dates=lambda commit: None):
    """Sections of charts. Tracks without inputs keep a placeholder explaining where data comes from."""
    accuracy, robustness, speed = autocal_charts(autocal_rows) if autocal_rows is not None else ([], [], [])
    current = data["coverage"]
    return [
        {"id": "iso9283", "title": "Simulator vs COPacabana ISO 9283 runs", "tab": "Simulator vs real robot",
         "intro": "Does the simulator put the robot where the real COPacabana robot actually went? Each plot "
                  "compares the simulated reflector with FARO laser-tracker measurements (DaRUS-4614): circle "
                  "paths for path accuracy, PlaneA for the ISO 9283 test poses. Lower is closer.",
         "charts": measurement_charts(data, "iso9283", dates)},
        {"id": "coverage", "title": "Phenomenon coverage", "tab": "Physics coverage",
         "intro": "How many physical phenomena PHYSICS.md defines, and how many each implementation models.",
         "charts": [coverage_chart(coverage, current)] if coverage else [],
         "current": current},
        {"id": "accuracy", "title": "Autocal accuracy", "tab": "Calibration accuracy",
         "intro": "After a full simulated calibration, how far are the firmware parameters autocal applied from "
                  "the simulator's true values? Four benchmark machines, measured by Node.js CI on main.",
         "charts": accuracy},
        {"id": "robustness", "title": "Autocal robustness", "tab": "Calibration robustness",
         "intro": "How much worse does calibration get when the data or the machine misbehaves? Recorded sweeps "
                  "with pushed lines, outliers or encoder noise, and full calibrations on machines with physics "
                  "autocal does not model.",
         "charts": measurement_charts(data, "robustness", dates) + robustness},
        {"id": "speed", "title": "Autocal speed", "tab": "Calibration speed",
         "intro": "How long a full calibration takes on the machine, once it is accurate enough. Shorter is better.",
         "charts": speed},
    ]


def read_autocal_results(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]


def commit_dates(root=ROOT):
    cache = {}

    def lookup(commit):
        if commit not in cache:
            try:
                cache[commit] = _git(root, "show", "-s", "--format=%cI", commit).strip() or None
            except subprocess.CalledProcessError:
                cache[commit] = None
        return cache[commit]
    return lookup
