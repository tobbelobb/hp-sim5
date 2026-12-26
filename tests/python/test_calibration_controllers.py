"""Drive C99, JS and Python calibration paths with the same encoder reports."""
import json
import math
import os
from pathlib import Path
import subprocess

import pytest

from hp_kinematics.bindings import EdgeSearch, ProbeReading, SpoolProbe

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "tests/fixtures/kinematics/calibration_replay.mjs"


def edge(travel, *, slipped=None, stuck=None, **options):
    return dict(forceStart=1., capForceLimit=32., bracketFactor=2.,
                readings=[[d, i != stuck, -2. if i == slipped else 0.] for i, d in enumerate(travel)],
                **options)


EDGES = [
    # First ten trials from find_edge_force.test.mjs's recorded HP3 curve.
    {**edge([1.14, 17.41, 54.69, 110.45, 194.05, 289.79, 412.23, 529.61, 639.22, 831.35]),
     "forceStart": .22727151462399986, "bracketFactor": 1.4, "capForceLimit": 20.},
    edge([100, 200, 200.3, 200.1]),
    edge([100, 200, 200.3, 400, 800, 1600]),
    edge([100, 200, 200.3, 200.1], slipped=2),
    edge([1, 100, 120, 110, 108, 104], stuck=2),
    edge([10, 20], maxBracketSteps=2),
    edge([10, None]),
    edge([], maxBracketSteps=0),
]


def probe(*readings, initial=200., tolerance=0.):
    return dict(start=100., away=120., toward=50., sigmaFloorDeg=.01,
                driveToleranceMm=tolerance,
                initial=None if initial is None else [initial, 300., .01, .01],
                readings=[[*r, .01, .01] if len(r) == 2 else list(r) for r in readings])


BASE, AWAY, TOWARD = (200., 300.), (240., 280.), (100., 310.)
PROBES = [
    probe(BASE, AWAY, BASE, TOWARD, BASE, initial=None),
    probe(AWAY, BASE, TOWARD, BASE),
    probe(BASE, AWAY, BASE, TOWARD, BASE, initial=200.2),
    probe(AWAY, BASE, TOWARD, BASE, initial=200.2, tolerance=.2),
    probe(AWAY, (200., 301.)),
    probe(AWAY, (201., 300.)),
    probe((240., 300.01), BASE),
    probe(AWAY, BASE, (100., 270.), BASE),
    probe(AWAY, BASE, TOWARD, (201., 300.)),
    probe(AWAY),
    probe((190., 300.), initial=None),
    probe((200., None), initial=None),
    probe((240., None), BASE),
    probe((*AWAY, .01, -.01), BASE),
    probe(AWAY, BASE, (100., None), BASE),
    probe(AWAY, (*BASE, None, .01)),
    probe(AWAY, BASE, TOWARD, (*BASE, .01, -.1)),
]


def collect(backend):
    process = subprocess.run(
        ["node", DRIVER], cwd=ROOT, text=True, capture_output=True, timeout=60, check=True,
        input=json.dumps({"edges": EDGES, "probes": PROBES}),
        env={**os.environ, "HP_KINEMATICS_CALIBRATION": backend},
    )
    result = json.loads(process.stdout)
    assert result.pop("backend") == backend
    return result


@pytest.fixture(scope="module")
def decisions():
    reference = collect("javascript")
    native = collect("native")
    assert native == reference
    return native


def test_edge_reports_match_the_collection_driver(decisions):
    assert decisions["edges"][0]["forceEdge"] == pytest.approx(2.39574867159)
    for case, actual in zip(EDGES, decisions["edges"], strict=True):
        if not case.get("maxBracketSteps", 120):
            assert actual["samples"] == [] and actual["forceEdge"] is None
            continue
        search = EdgeSearch(start_n=case["forceStart"], cap_n=case["capForceLimit"],
                            factor=case["bracketFactor"], max_trials=case.get("maxBracketSteps", 120))
        for (travel, moved, drift), sample in zip(case["readings"], actual["samples"]):
            assert search.report.request_n == sample["force"]
            report = search.update(math.nan if travel is None else travel, moved=moved, fixed_drift_deg=drift)
            assert report.slope_deg_per_n == sample.get("complianceDegPerN")
        assert report.request_n is None and report.trials == len(actual["samples"])
        if report.action in ("bad_reading", "slip"):
            # The collector reports the previous usable trial as a fallback.
            # Offline callers can distinguish it from a confirmed edge.
            assert report.edge_n is None
            assert "fixed-anchor slip" in actual["reason"]
        else:
            assert report.edge_n == actual["forceEdge"]
        assert report.maximum_travel_deg == actual["dMax"]


def test_spool_probe_matches_every_requested_move_and_return(decisions):
    for case, actual in zip(PROBES, decisions["probes"], strict=True):
        probe_run = SpoolProbe(start_mm=100, away_mm=120, toward_mm=50, drive_mm_per_deg=.5,
                               sigma_floor_deg=.01, drive_tolerance_mm=case["driveToleranceMm"],
                               initial=ProbeReading(*case["initial"]) if case["initial"] else None)
        for i, target in enumerate(actual["targets"]):
            assert probe_run.report.target_mm == target
            if i == len(case["readings"]):
                probe_run.cancel()
            else:
                row = [math.nan if v is None else v for v in case["readings"][i]]
                probe_run.update(ProbeReading(*row))
        report = probe_run.report
        assert report.target_mm is None
        if "error" in actual:
            assert report.action == {
                "Interrupted": "cancelled",
                "Invalid spool probe reading": "invalid",
                "Spool probe did not restore the held drive": "drive_lost",
            }[actual["error"]]
        else:
            assert (report.action == "accept") == actual["result"]["accepted"]
            assert report.sensor_response_deg == actual["result"].get("sensor_response_deg")


def test_no_excursion_from_an_untracked_baseline_or_retry_after_missing_coupling(decisions):
    untracked, invalid, missing, negative_sigma = decisions["probes"][10:14]
    assert untracked["targets"] == invalid["targets"] == [100.]
    assert not untracked["result"]["accepted"] and "error" in invalid
    for rejected in (missing, negative_sigma):
        assert rejected["targets"] == [120., 100.]
        assert not rejected["result"]["accepted"]


def test_independent_sessions_cancellation_and_force_caps():
    a, b = EdgeSearch(start_n=3., cap_n=2.), EdgeSearch(start_n=1., cap_n=4.)
    assert a.report.request_n == 2.
    assert b.cancel().action == "cancelled"
    assert a.update(20., moved=True, fixed_drift_deg=0).action == "limit"
    assert b.update(20., moved=True, fixed_drift_deg=0).trials == 0
    assert a.report.edge_n is None and b.report.request_n is None
    with pytest.raises(ValueError):
        EdgeSearch(start_n=0., cap_n=5.)
    with pytest.raises(ValueError):
        SpoolProbe(start_mm=1., away_mm=0., toward_mm=-1., drive_mm_per_deg=.5, sigma_floor_deg=.01)


def test_return_is_checked_before_relaxing_the_reserve():
    state = SpoolProbe(start_mm=0, away_mm=-20, toward_mm=10, drive_mm_per_deg=1,
                       initial=ProbeReading(0, 0, .01, .01), sigma_floor_deg=.01)
    assert state.report.target_mm == -20
    assert state.update(ProbeReading(-20, 2, .01, .01)).target_mm == 0
    assert state.update(ProbeReading(0, 0, .01, .01)).target_mm == 10
    assert state.update(ProbeReading(10, -1, .01, .01)).target_mm == 0
    assert state.report.action == "restore"
    assert state.update(ProbeReading(0, .5, .01, .01)).action == "hysteresis"
    assert state.update(ProbeReading(0, 0, .01, .01)).target_mm is None
