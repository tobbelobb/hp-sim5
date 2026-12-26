# Calibration actions

These two small C99 controllers choose the next measurement from encoder
observations. The same code runs in Python replay and, optionally, behind
the G-code collector. Neither controller opens a device, sleeps, sends a
command, fits anchors or writes machine settings.

## Host use

Run `make -C hp_kinematics check` for C99 and C++17 tests. Run this
offline example from the repository root with `.venv/bin/python`.

```python
from hp_kinematics.bindings import EdgeSearch, ProbeReading, SpoolProbe

search = EdgeSearch(start_n=1, cap_n=16, factor=2)
for commanded_n, travel in [(1, 100), (2, 200), (4, 200.3), (8, 200.1)]:
    assert search.report.request_n == commanded_n
    search.update(travel, moved=True, fixed_drift_deg=0)
assert search.report.action == "found" and search.report.edge_n == 2

probe = SpoolProbe(start_mm=100, away_mm=120, toward_mm=50,
                   drive_mm_per_deg=.5, sigma_floor_deg=.01)
for target, sensor in [(100, 300), (120, 280), (100, 300), (50, 310), (100, 300)]:
    assert probe.report.target_mm == target
    probe.update(ProbeReading(2 * target, sensor, .01, .01))
assert probe.report.action == "accept"
```

For the Node collector, the default is the independent JavaScript policy.
Set `HP_KINEMATICS_CALIBRATION=native` in the process environment to run
both decisions in C. The loader calls `make -C hp_kinematics calibration-node`
at startup. It needs a C99 compiler, Make and the matching Node headers.
Set `NODE_INCLUDE` to the directory containing `node_api.h` if Node stores
its headers outside its installation prefix. A failed build stops startup.
The host still runs the usual G-code trials, settling checks, timeouts,
force limits and reserve checks. The estimator receives the same fields.

Run `.venv/bin/python -m pytest -q tests/python/test_calibration_controllers.py`
to compare the two collector paths and replay each action in Python.
The fixture supplies recorded or synthetic observations without a transport.

## C adapter contract

Compile `edge_force.c` and `spool_probe.c` with the declarations in
[calibration.h](calibration.h) and link the standard math library. Each
session has its own caller-owned state. Start it with an approved config,
handle just the current request and call `update` once per completed
measurement. Use `hp_edge_cancel` or `hp_probe_cancel` on interruption.
Terminal states ignore further updates. Starting again resets all state.

* **Force search** — Only `HP_EDGE_TRIAL` requests a force, in newtons.
  Supply angular travel, the motion detector result and fixed-anchor drift
  for the same observation window. Two consecutive slopes below the
  configured fraction of the peak confirm a knee. Only `HP_EDGE_FOUND`
  confirms `edge.force_n`. An isolated decline at the trial or force
  limit gives no result. On slip or a bad reading the G-code driver keeps
  its previous usable force as a fallback and records the reason. Python
  reports a terminal failure with `edge_n=None` in those cases.
* **Coupling probe** — The caller approves both sides of a drive interval
  in millimetres and holds one preload throughout. Supply drive and sensor
  means and standard deviations in motor degrees. An optional fresh start
  sample can save a repositioning move. While `hp_probe_pending` is true,
  `target_mm` is the next absolute drive target. A completed excursion
  requires a return to the start, even with an unresolved sensor response.
  A failed drive return is an error. Only `HP_PROBE_ACCEPT` permits the
  tested interval from start to toward at this preload. This measures local
  reversible coupling. It cannot determine the amount of rope on a spool.

The adapter must enforce travel limits, motion interlocks, timing, a safe
stop and recovery on failed transport. Cancellation schedules no further
motion. The current firmware exports omit these experimental controllers.
An embedded adapter still needs validation of those responsibilities on
its target board.
