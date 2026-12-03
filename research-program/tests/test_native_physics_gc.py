import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import pytest

from conftest import ROOT

sys.path.insert(0, str(ROOT))
from scripts import native_physics_gc
from scripts.native_physics_gc import GRACE_SECONDS, RETIREMENT, STORES, build_lock_path, collect


def make_generation(repo, name, *, store=STORES[0]):
    generation = repo / store / f'.physics-{name}'
    generation.mkdir(parents=True)
    (generation / 'physics.node').write_text(name)
    return generation


def test_gc_keeps_current_worktree_and_archived_generations(repo, launcher, tmp_path):
    pinned = make_generation(repo, 'Pinned')
    current = make_generation(repo, 'Latest')
    legacy = make_generation(repo, 'Digest')
    archived = make_generation(repo, 'ByPath')
    linked = make_generation(repo, 'Linked', store=STORES[1])
    unused = make_generation(repo, 'Unused')
    external = tmp_path / '.physics-Unsafe'
    external.mkdir()
    (current.parent / external.name).symlink_to(external, target_is_directory=True)
    reference = current.parent / '.physics.node.current'
    reference.symlink_to(pinned.name)
    (current.parent / 'physics.node').symlink_to('.physics.node.current/physics.node')
    (repo / '.venv/bin').mkdir(parents=True)
    (repo / '.venv/bin/python').touch()
    worktree = launcher.create_worktree('keeps older build', tmp_path / 'work trees')['path']
    assert build_lock_path(worktree) == build_lock_path(repo)
    assert (worktree / STORES[0] / 'physics.node').resolve() == pinned / 'physics.node'
    reference.unlink()
    reference.symlink_to(current.name)

    run = worktree / 'research/output/run'
    run.mkdir()
    (run / 'reference.node').symlink_to(linked / 'physics.node')
    (run / 'manifest.json').write_text(json.dumps({
        'physics_artifact': {'path': str(current.parent / 'physics.node'),
                             'sha256': hashlib.sha256(b'Digest').hexdigest()},
        'previous': str(archived / 'physics.node'),
    }))
    now = int(time.time())
    assert collect(worktree, now=now) == []
    assert collect(repo, now=now + GRACE_SECONDS) == [unused]
    assert all(path.is_dir() for path in (current, pinned, legacy, archived, linked, external))

    subprocess.run(['git', 'worktree', 'remove', '--force', str(worktree)], cwd=repo, check=True)
    assert collect(repo, now=now + 2 * GRACE_SECONDS) == []
    assert set(collect(repo, now=now + 3 * GRACE_SECONDS)) == {pinned, legacy, archived, linked}
    assert current.is_dir()


def test_gc_waits_for_live_users_and_restarts_the_grace_period(repo):
    generation = make_generation(repo, 'InUse1')
    now = int(time.time())
    collect(repo, now=now)
    marker = generation / f'.gc-user-{os.getpid()}'
    marker.touch()
    assert collect(repo, now=now + GRACE_SECONDS) == []
    assert not (generation / RETIREMENT).exists()
    marker.unlink()
    assert collect(repo, now=now + 2 * GRACE_SECONDS) == []
    assert collect(repo, now=now + 3 * GRACE_SECONDS) == [generation]


def test_gc_preserves_lease_registered_during_archive_scan(repo, monkeypatch):
    generation = make_generation(repo, 'Racing')
    lease = generation / f'.gc-user-{os.getpid()}'
    now = int(time.time())
    collect(repo, now=now)

    def register_during_scan(*_):
        lease.touch()

    monkeypatch.setattr(native_physics_gc, 'run_references', register_during_scan)
    assert collect(repo, now=now + GRACE_SECONDS) == []
    assert lease.is_file()
    assert not (generation / native_physics_gc.SWEEPING).exists()


@pytest.mark.parametrize('operation', ['run_references', 'reference_tokens'])
def test_gc_skips_sweep_when_cleanup_times_out(repo, monkeypatch, operation):
    generation = make_generation(repo, 'SlowIO')
    now = int(time.time())
    collect(repo, now=now)
    monkeypatch.setattr(native_physics_gc, 'ARCHIVE_SCAN_SECONDS', 0.02)
    monkeypatch.setattr(native_physics_gc, operation, lambda *_: time.sleep(1))
    with pytest.raises(TimeoutError, match='native cleanup'):
        collect(repo, now=now + GRACE_SECONDS)
    assert (generation / 'physics.node').is_file()
    assert (generation / RETIREMENT).is_file()


def test_gc_resumes_large_records_and_reuses_binary_hashes(repo, monkeypatch):
    protected = make_generation(repo, 'Pinned')
    unused = make_generation(repo, 'Unused')
    manifest = repo / 'output/manifest.json'
    manifest.parent.mkdir()
    digest = hashlib.sha256(b'Pinned').hexdigest().encode()
    manifest.write_bytes(b' ' * 100 + digest)
    monkeypatch.setattr(native_physics_gc, 'CHUNK_SIZE', 128)
    now = int(time.time())
    collect(repo, now=now)

    pattern = native_physics_gc.REFERENCE

    class InterruptedScan:
        def finditer(self, data):
            if digest[-16:] in data:
                raise TimeoutError('cleanup budget used')
            return pattern.finditer(data)

    with monkeypatch.context() as patch:
        patch.setattr(native_physics_gc, 'REFERENCE', InterruptedScan())
        with pytest.raises(TimeoutError, match='budget used'):
            collect(repo, now=now + GRACE_SECONDS)
    assert unused.is_dir() and protected.is_dir()

    original_open = Path.open
    reads = []
    scanned = []

    def track_reads(path, *args, **kwargs):
        stream = original_open(path, *args, **kwargs)
        if path.suffix == '.node':
            reads.append(path)
        return stream

    monkeypatch.setattr(Path, 'open', track_reads)
    with monkeypatch.context() as patch:
        class TrackScan:
            findall = pattern.findall

            def finditer(self, data):
                if digest[-16:] in data:
                    scanned.append(len(data))
                return pattern.finditer(data)

        patch.setattr(native_physics_gc, 'REFERENCE', TrackScan())
        assert collect(repo, now=now + GRACE_SECONDS) == [unused]
    # Only the unread portion plus overlap is scanned on the second build.
    assert scanned == [len(manifest.read_bytes()) - 128 + native_physics_gc.REFERENCE_OVERLAP]
    assert protected.is_dir()
    assert not reads

    manifest.write_text('{}')
    collect(repo, now=now + 2 * GRACE_SECONDS)
    assert collect(repo, now=now + 3 * GRACE_SECONDS) == [protected]


def test_gc_finds_runs_in_registered_external_research_sessions(repo, launcher, tmp_path):
    generation = make_generation(repo, 'Extern')
    directory = tmp_path / 'external research'
    launcher.Sessions(repo).open(directory=directory)
    directory.mkdir()
    (directory / 'manifest.json').write_text(json.dumps({'binary': str(generation / 'physics.node')}))
    now = int(time.time())
    collect(repo, now=now)
    assert collect(repo, now=now + GRACE_SECONDS) == []
    assert generation.is_dir()


def test_gc_follows_linked_archives_once_without_sweeping_their_directories(repo, tmp_path, monkeypatch):
    protected = make_generation(repo, 'Pinned')
    unused = make_generation(repo, 'Unused')
    archive = tmp_path / 'external archive'
    external_generation = make_generation(archive, 'Extern')
    manifest = archive / 'manifest.json'
    manifest.write_text(json.dumps({'binary': str(protected / 'physics.node')}))
    output = repo / 'output'
    output.mkdir()
    (output / 'first').symlink_to(archive, target_is_directory=True)
    (output / 'second').symlink_to(archive, target_is_directory=True)
    (archive / 'cycle').symlink_to(output, target_is_directory=True)
    manifest_reads = []
    original_open = Path.open

    def track_manifest(path, *args, **kwargs):
        if path.resolve() == manifest:
            manifest_reads.append(path)
        return original_open(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', track_manifest)
    now = int(time.time())
    collect(repo, now=now)
    assert collect(repo, now=now + GRACE_SECONDS) == [unused]
    assert len(manifest_reads) == 1
    assert protected.is_dir()
    assert external_generation.is_dir()
    assert not (external_generation / RETIREMENT).exists()


def test_gc_reclaims_pgo_stage_binaries_but_preserves_the_profile(repo):
    stage_path = f'{STORES[0]}/pgo-Stage1'
    generation = make_generation(repo, 'Train1', store=stage_path)
    stage = generation.parent
    (stage / '.physics.node.current').symlink_to(generation.name)
    alias = stage / 'physics.node'
    alias.symlink_to('.physics.node.current/physics.node')
    (stage / 'merged.profdata').touch()
    now = int(time.time())
    collect(repo, now=now)
    assert collect(repo, now=now + GRACE_SECONDS) == [generation]
    assert (stage / 'merged.profdata').is_file()
    assert not alias.is_symlink()


def test_native_build_launcher_runs_gc_on_a_cache_hit(repo):
    generation = make_generation(repo, 'Unused')
    collect(repo)
    past = time.time() - GRACE_SECONDS - 60
    os.utime(generation / RETIREMENT, (past, past))
    scripts = repo / 'scripts'
    scripts.mkdir()
    for name in ('physics_build_lock.py', 'native_physics_gc.py'):
        shutil.copyfile(ROOT / 'scripts' / name, scripts / name)
    # Stub out compilation, keeping the real command, lock and GC path.
    builder = scripts / 'build_native_physics.mjs'
    builder.write_text('console.log("Native Rust physics is current");\n')
    result = subprocess.run([sys.executable, scripts / 'physics_build_lock.py', 'node', builder],
                            cwd=repo, env={**os.environ, 'HP_SIM5_BUILD_CWD': str(repo)},
                            check=True, capture_output=True, text=True)
    assert 'is current' in result.stdout
    assert 'Removed 1 unused native physics generation' in result.stderr
    assert not generation.exists()
