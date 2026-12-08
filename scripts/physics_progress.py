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


def label(machine):
    return LABELS.get(machine, machine)


def point(date, commit, value, status="ok", note=None):
    return {"date": date, "commit": commit, "value": value, "status": status, **({"note": note} if note else {})}


def chart(chart_id, title, unit, points_by_series, *, note="", direction="Lower is better", hidden=(), zero=True):
    series = [{"name": name, "hidden": name in hidden, "points": points}
              for name, points in points_by_series.items() if points]
    return {"id": chart_id, "title": title, "unit": unit, "note": note, "direction": direction,
            "zero": zero, "series": series}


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
                 direction="Higher is more coverage", hidden={n for _, n, h in COVERAGE_SERIES if h})


# --- Physics measurements -----------------------------------------------------------------

def measurement_charts(data, track, dates):
    """Charts for the metrics of one track. Package metrics (track None) keep undated points,
    which plot in recorded order; tracks plot by commit date and drop undated points."""
    metrics = [m for m in data["metrics"] if m.get("track") == track]
    latest = {}
    for row in data["history"]:
        # Repeated attempts on one commit: keep the last attempt per series and protocol.
        latest[(row["metric"], row["series"], row["commit"], row["fingerprint"])] = row
    charts = []
    for metric in metrics:
        series = defaultdict(list)
        for (metric_id, name, commit, _), row in latest.items():
            if metric_id != metric["id"]:
                continue
            date = row.get("date") or dates(commit)
            if date is None and track is not None:
                continue
            status = {"passed": "ok", "reported": "ok"}.get(row["status"], row["status"])
            series[label(name)].append(point(date, commit, row["value"], status, row.get("detail")))
        for name in series:
            if all(p["date"] for p in series[name]):
                series[name].sort(key=lambda p: when(p["date"]))
        charts.append(chart(metric["id"], metric["name"], metric["unit"], series,
                            note=metric["scope"], direction=metric["direction"],
                            hidden=set(metric.get("hidden_series", ()))))
    return charts


# --- Autocal benchmark history ------------------------------------------------------------

def _aggregate(rows, value):
    """Median of successful repeats per (machine, commit); failures become gaps."""
    groups = defaultdict(list)
    for row in rows:
        groups[(row["machine"], row["commit"])].append(row)
    result = defaultdict(list)
    for (machine, commit), group in groups.items():
        ok = [v for v in (value(r) for r in group if r["status"] == "ok") if v is not None]
        date = group[0]["date"]
        if ok:
            result[machine].append(point(date, commit, median(ok)))
        elif not any(r["status"] == "ok" for r in group):
            reasons = sorted({r["status"] for r in group})
            result[machine].append(point(date, commit, None, "error", ", ".join(reasons)))
    for points in result.values():
        points.sort(key=lambda p: when(p["date"]))
    return result


def _per_machine(rows, machines, value):
    aggregated = _aggregate([r for r in rows if r["machine"] in machines], value)
    return {label(m): aggregated.get(m, []) for m in machines}


def _anchor_distance(name):
    def value(row):
        errors = row.get("anchor_errors_mm", {}).get(name)
        return None if errors is None else sum(v * v for v in errors) ** 0.5
    return value


def _minutes(key):
    return lambda row: None if row.get(key) is None else row[key] / 60


def _stiffness(row):
    return row.get("line_stiffness", {}).get("error_pct")


def autocal_charts(rows):
    scenario_machines = tuple(BENCHMARK_SCENARIOS)
    accuracy = []
    for machine in BASE_MACHINES:
        mine = [r for r in rows if r["machine"] == machine]
        anchors = sorted({name for r in mine for name in r.get("anchor_errors_mm", {})})
        series = {"Largest coordinate error": _aggregate(mine, lambda r: r.get("accuracy_mm")).get(machine, [])}
        for name in anchors:
            series[f"Anchor {name}"] = _aggregate(mine, _anchor_distance(name)).get(machine, [])
        accuracy.append(chart(f"accuracy-{machine}", f"{label(machine)} anchor error", "mm", series,
                              note="Largest coordinate error is the long-running accuracy_mm. Anchor lines are each "
                                   "anchor's distance from truth, available from the per-parameter scorer onward."))
    accuracy.append(chart("accuracy-stiffness", "Line stiffness M666 S error", "%",
                          _per_machine(rows, BASE_MACHINES, _stiffness), zero=True, direction="Toward zero",
                          note="Applied M666 S minus the scene's elastic EA (L1), relative to that EA. "
                               "Missing where autocal left S at its configured value."))
    robustness = [
        chart("robustness-autocal-anchors", "Full autocal with injected unmodelled physics: anchor error", "mm",
              _per_machine(rows, scenario_machines, lambda r: r.get("accuracy_mm")),
              note="Seeded imperfect machines with 0.9 × EA, line hysteresis (35 %, 90 s), 4 × motor friction and "
                   "stick-slip, plus 0.002 N·m wheel bearings on HP5r. Largest anchor coordinate error in the "
                   "top-anchor frame."),
        chart("robustness-autocal-stiffness", "Full autocal with injected unmodelled physics: M666 S error", "%",
              _per_machine(rows, scenario_machines, _stiffness), direction="Toward zero",
              note="Applied S against the scene's elastic EA. Hysteresis absorbed into S appears here."),
    ]
    speed = [
        chart("speed-total", "Simulated machine time for a full autocal", "min",
              _per_machine(rows, BASE_MACHINES, _minutes("total_sim_s")),
              note="Time the machine spends from start to applied calibration, in simulated minutes."),
        chart("speed-converged", "Simulated time until every anchor coordinate is within 2 mm", "min",
              _per_machine(rows, BASE_MACHINES, _minutes("convergence_sim_s")),
              note="Gaps where the selected fit never reached 2 mm."),
        chart("speed-wall", "CI wall time for a full autocal", "min",
              _per_machine(rows, BASE_MACHINES, _minutes("wall_s")),
              note="Single-threaded GitHub runner time including simulation; varies with runner load."),
    ]
    return accuracy, robustness, speed


def build(data, *, autocal_rows=None, coverage=None, dates=lambda commit: None):
    """Sections of charts. Tracks without inputs keep a placeholder explaining where data comes from."""
    accuracy, robustness, speed = autocal_charts(autocal_rows) if autocal_rows is not None else ([], [], [])
    current = data["coverage"]
    return [
        {"id": "iso9283", "title": "Simulator vs COPacabana ISO 9283 runs",
         "intro": "Reflector position predicted by hp-sim-3d against FARO laser-tracker measurements of the "
                  "COPacabana cable robot (DaRUS-4614). CircPath covers path accuracy, PlaneA covers the ISO "
                  "9283 poses P1–P5. Lower is closer.",
         "charts": measurement_charts(data, "iso9283", dates)},
        {"id": "coverage", "title": "Phenomenon coverage",
         "intro": "How many phenomena we define, and how many each implementation layer models.",
         "charts": [coverage_chart(coverage, current)] if coverage else [],
         "current": current},
        {"id": "accuracy", "title": "Autocal accuracy",
         "intro": "Applied firmware parameters against the simulated truth on the four benchmark machines "
                  "(Node.js CI on main, benchmark-history branch). Lower is better.",
         "charts": accuracy},
        {"id": "robustness", "title": "Autocal robustness",
         "intro": "Recorded benchmark sweeps refitted with injected disturbances and encoder noise, and full "
                  "autocal on machines with injected unmodelled physics.",
         "charts": measurement_charts(data, "robustness", dates) + robustness},
        {"id": "speed", "title": "Autocal speed",
         "intro": "Once accuracy is good enough, shorter is better.",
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
