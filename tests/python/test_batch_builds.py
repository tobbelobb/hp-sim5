"""Batch build reuse without launching simulations or compiling real firmware."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import threading

import pytest

from hp_sim5_sim import ExperimentSpec, LocalScheduler
from scripts import build_test_artifacts as artifacts


def test_competing_workers_recheck_output_after_lock(tmp_path, monkeypatch):
    monkeypatch.setenv("HP_SIM5_BATCH_BUILD_DIR", str(tmp_path))
    monkeypatch.setattr(artifacts, "ROOT", tmp_path)
    output = tmp_path / "physics.node"
    monkeypatch.setitem(artifacts.ARTIFACT_PATHS, "native", output)
    calls = []
    barrier = threading.Barrier(2)

    def fake_build(name, **kwargs):
        calls.append(name)
        output.write_bytes(b"fresh")

    def worker(_):
        barrier.wait(timeout=5)
        artifacts.build("native")

    monkeypatch.setattr(artifacts, "_build", fake_build)
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(worker, range(2)))
    assert calls == ["native"]
    output.write_bytes(b"replaced")
    artifacts.build("native")
    assert calls == ["native", "native"]
    assert output.read_bytes() == b"fresh"


def test_failed_build_is_never_reused(tmp_path, monkeypatch):
    monkeypatch.setenv("HP_SIM5_BATCH_BUILD_DIR", str(tmp_path))
    monkeypatch.setattr(artifacts, "ROOT", tmp_path)
    output = tmp_path / "rrf"
    monkeypatch.setitem(artifacts.ARTIFACT_PATHS, "rrf", output)
    calls = []

    def interrupted(name, **kwargs):
        output.write_bytes(b"incomplete")
        calls.append(name)
        raise subprocess.CalledProcessError(1, ["cmake"])

    monkeypatch.setattr(artifacts, "_build", interrupted)
    for _ in range(2):
        with pytest.raises(subprocess.CalledProcessError):
            artifacts.build("rrf")
    assert calls == ["rrf", "rrf"]


@pytest.mark.parametrize("workers", [1, 2])
def test_scope_is_private_to_one_batch(tmp_path, monkeypatch, workers):
    scheduler = LocalScheduler(tmp_path)
    specs = [ExperimentSpec(kind="autocal"), ExperimentSpec(kind="sweep_collection", solver="wasm")]

    def probe(spec, **kwargs):
        directory = kwargs.get("batch_build_dir")
        assert not directory or Path(directory).is_dir()
        return directory

    monkeypatch.setattr(scheduler, "run", probe)
    first, second = scheduler.run_batch(specs, max_workers=workers)
    assert first and first == second and not Path(first).exists()
    assert scheduler.run_batch(specs, max_workers=workers)[0] != first
    assert all(not spec.env for spec in specs)
    specs[1].env["RUSTFLAGS"] = "-C opt-level=1"
    assert scheduler.run_batch(specs, max_workers=workers) == [None, None]
    specs[1] = ExperimentSpec(kind="command", command=["true"])
    assert scheduler.run_batch(specs, max_workers=workers) == [None, None]


def test_headless_children_share_one_preparation_without_changing_specs(tmp_path, monkeypatch):
    from hp_sim5_sim import runner

    def probe(root, spec, scratch, python):
        return [python, "-c", """
from pathlib import Path
import sys
from scripts import build_test_artifacts as builds
base = Path(sys.argv[1])
binary = base / "fake.node"
builds.ROOT = base
builds.ARTIFACT_PATHS["native"] = binary
def prepare(artifact, **kwargs):
    with (base / "calls").open("a") as log:
        print(artifact, file=log)
    binary.write_bytes(b"compiled")
builds._build = prepare
builds.build("native")
""", str(tmp_path)]

    monkeypatch.setattr(runner, "_build_command", probe)
    scheduler = LocalScheduler(Path(__file__).resolve().parents[2], scratch_base=tmp_path)
    specs = [ExperimentSpec(kind="autocal"), ExperimentSpec(kind="sweep_collection")]
    results = scheduler.run_batch(specs, max_workers=2, keep_scratch=True)
    assert [r.status for r in results] == ["ok", "ok"]
    assert (tmp_path / "calls").read_text().splitlines() == ["native"]
    for result in results:
        assert "HP_SIM5_BATCH_BUILD_DIR" not in (Path(result.scratch_dir) / "spec.json").read_text()


@pytest.mark.parametrize("artifact", ["native", "wasm", "rrf"])
def test_concurrent_batches_certify_only_their_own_build(tmp_path, monkeypatch, artifact):
    from hp_sim5_sim import runner

    def probe(root, spec, scratch, python):
        return [python, "-c", """
import fcntl
import hashlib
import os
from pathlib import Path
import sys
import time
from scripts import build_test_artifacts as builds

base, artifact = Path(sys.argv[1]), sys.argv[2]
output = base / "binary"
builds.ROOT = base
builds.ARTIFACT_PATHS[artifact] = output
environment = os.environ["RUSTFLAGS"].encode()
first_published = base / "first-published"
second_attempted = base / "second-attempted"

def wait_for(path):
    deadline = time.monotonic() + 10
    while not path.exists():
        if time.monotonic() > deadline:
            raise TimeoutError(path)
        time.sleep(0.01)

# Batch B signals either that it is excluded by A or that it has overwritten A.
flock = fcntl.flock
def observe_lock(fd, operation):
    try:
        flock(fd, operation | fcntl.LOCK_NB)
    except BlockingIOError:
        if environment == b"-C opt-level=2":
            second_attempted.touch()
        flock(fd, operation)
fcntl.flock = observe_lock

def prepare(name, **kwargs):
    output.write_bytes(environment)
    if environment == b"-C opt-level=2":
        second_attempted.touch()
    else:
        first_published.touch()
        wait_for(second_attempted)

builds._build = prepare
if environment == b"-C opt-level=2":
    wait_for(first_published)
builds.build(artifact)
stamp = Path(os.environ["HP_SIM5_BATCH_BUILD_DIR"]) / f"{artifact}.sha256"
assert stamp.read_text() == hashlib.sha256(environment).hexdigest(), environment
""", str(tmp_path), artifact]

    monkeypatch.setattr(runner, "_build_command", probe)
    scheduler = LocalScheduler(Path(__file__).resolve().parents[2], scratch_base=tmp_path)
    with ThreadPoolExecutor(max_workers=2) as pool:
        batches = [
            pool.submit(scheduler.run_batch, [
                ExperimentSpec(kind="autocal", env={"RUSTFLAGS": f"-C opt-level={level}"})
                for _ in range(2)
            ], max_workers=1)
            for level in (1, 2)
        ]
    for batch in batches:
        for result in batch.result():
            assert result.status == "ok", result.error
