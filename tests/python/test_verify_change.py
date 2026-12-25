import json
import subprocess

import pytest

from scripts import verify_change as verify


def sag(commit, value=5., attempt="1", status="passed", exit_code=0):
    data = {pose: dict(value=value, accepted=True) for pose in ("P0", "P1")}
    return [dict(row, commit=commit, status=status, exit_code=exit_code,
                 fingerprint=verify.metrics.fingerprint(row["protocol"]),
                 attempt=attempt, recorded_at=f"2026-01-0{attempt}")
            for row in verify.metrics.sag_observations(data, verify.ROOT)]


def compare(rows):
    return verify.compare(["sag"], "base", "head", sag("base"), rows)


def test_failed_threshold_is_comparable_but_fails():
    result = compare(sag("head", 6., status="failed"))
    assert result["complete"] and result["failed"]
    assert [r["delta"] for r in result["rows"]] == [1., 1.]


def test_latest_incomplete_attempt_does_not_inherit_older_success():
    result = compare(sag("head", 3., "2")[:1] + sag("head"))
    assert not result["complete"] and result["failed"]
    assert [r["delta"] for r in result["rows"]] == [-2., None]


def test_archived_comparison_accepts_legacy_history_rows():
    base, head = "a" * 40, "b" * 40
    rows = sag(base) + sag(head, 4.)
    for row in rows:
        row["attempt"] = "47357621528.1"
        row["experiment_fingerprint"] = verify.metrics.experiment_fingerprint(row["commit"], row["protocol"])
        del row["accepted"]
        del row["recorded_at"]

    result = verify.compare(["sag"], base, head, rows, rows)
    assert result["complete"] and not result["failed"]
    assert [r["delta"] for r in result["rows"]] == [-1., -1.]


@pytest.mark.parametrize("has_timestamp", [(False, False), (False, True), (True, False), (True, True)])
def test_latest_failed_attempt_wins_in_history_order(has_timestamp):
    rows = sag("head")
    failed = sag("head", None, status="error", exit_code=1)[:1]
    for attempt_rows, attempt, timed in zip((rows, failed), ("47357621528.9", "47357621528.10"), has_timestamp):
        for row in attempt_rows:
            row["attempt"] = attempt
            if timed:
                row["recorded_at"] = "2026-01-02T00:00:00+00:00"
            else:
                del row["recorded_at"]

    result = compare(rows + failed)
    assert not result["complete"] and result["failed"]
    assert [r["candidate"] for r in result["rows"]] == [failed[0], None]


@pytest.mark.parametrize("change", [{"value": float("inf")}, {"status": "error"}, {"exit_code": 1},
                                    {"fingerprint": "bad"}])
def test_bad_candidate_never_passes(change):
    rows = sag("head")
    rows[0].update(change)
    assert compare(rows)["failed"]


def test_protocol_change_and_missing_baseline_are_inconclusive():
    rows = sag("head")
    rows[0]["protocol"]["simulation_pose"] = "P2"
    rows[0]["fingerprint"] = verify.metrics.fingerprint(rows[0]["protocol"])
    result = verify.compare(["sag"], "base", "head", sag("base")[:1], rows)
    assert not result["complete"] and not result["failed"]
    assert [r["comparison"] for r in result["rows"]] == ["protocol-mismatch", "missing-baseline"]
    assert all(r["delta"] is None for r in result["rows"])


def test_crashed_measurement_keeps_log_and_error_rows(monkeypatch, tmp_path):
    def fail(command, **kwargs):
        print("compiler failed", file=kwargs["stdout"])
        return subprocess.CompletedProcess(command, 1)

    monkeypatch.setattr(verify.subprocess, "run", fail)
    monkeypatch.setattr(verify.metrics, "commit_date", lambda *args: None)
    verify.measure("sag", tmp_path, "head")
    assert "compiler failed" in (tmp_path / "sag.log").read_text()
    rows = json.loads((tmp_path / "measurements.json").read_text())
    assert len(rows) == 2 and compare(rows)["failed"]


@pytest.mark.parametrize("failure", [None, "crash", "truncated", "wrong-machine"])
def test_split_fits_cover_each_recording_once_and_propagate_failures(tmp_path, monkeypatch, failure):
    from autocal.tools.robustness_cases import ROBUSTNESS_MACHINES, VARIANTS

    calls = []

    def fit(command, **kwargs):
        assert command[1] == verify.metrics.ROBUSTNESS_SOURCE
        machines = command[4::2]
        calls.extend(machines)
        data = {m: {v: {"max_anchor_error_mm": 1.0, "accepted": True} for v in VARIANTS} for m in machines}
        inject = ROBUSTNESS_MACHINES[0] in machines
        if inject and failure == "wrong-machine":
            data["other"] = data.pop(machines[0])
        command[2].write_text("{" if inject and failure == "truncated" else json.dumps(data))
        return subprocess.CompletedProcess(command, 1 if inject and failure == "crash" else 0)

    monkeypatch.setattr(verify.subprocess, "run", fit)
    monkeypatch.setattr(verify.metrics, "commit_date", lambda *args: None)
    verify.measure_suite(verify.SUITES["recorded"], tmp_path, "head")
    assert sorted(calls) == sorted(ROBUSTNESS_MACHINES)
    rows = json.loads((tmp_path / "measurements.json").read_text())
    assert len(rows) == len(ROBUSTNESS_MACHINES) * len(VARIANTS)
    assert all(verify.usable(row) for row in rows) == (failure is None)
    assert all(row["exit_code"] != 0 for row in rows) == (failure is not None)
    assert (tmp_path / "robustness.1.json").exists()


def test_combined_suite_overlaps_independent_fits_and_keeps_failed_attempts(monkeypatch, tmp_path):
    import threading

    barrier = threading.Barrier(2)
    calls = []

    def run(command, **kwargs):
        calls.append(command[0])
        if command[0] in ("cargo", verify.sys.executable):
            barrier.wait(timeout=5)
        return subprocess.CompletedProcess(command, 1)

    monkeypatch.setattr(verify.subprocess, "run", run)
    monkeypatch.setattr(verify.metrics, "commit_date", lambda *args: None)
    kinds = verify.SUITES["all"]
    times = verify.measure_suite(kinds, tmp_path, "head")
    assert set(times) == set(kinds)
    assert calls[-1] == "npm"  # Never replay a stale Wasm after a failed build.
    rows = json.loads((tmp_path / "measurements.json").read_text())
    assert len(rows) == sum(len(list(verify.metrics.PRODUCERS[k]({}, verify.ROOT))) for k in kinds)
    assert all(row["status"] == "error" for row in rows)


def test_archived_evidence_survives_history_rewrite():
    sha = "1234567" + "a" * 33
    rows = [{"commit": sha}, {"commit": sha}]
    assert verify.evidence_revision(sha[:8], rows) == sha
    assert verify.evidence_revision(sha, rows) == sha
    with pytest.raises(ValueError, match="Ambiguous"):
        verify.evidence_revision(sha[:7], [*rows, {"commit": "1234567" + "b" * 33}])
