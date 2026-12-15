#!/usr/bin/env python3
"""Prepare the local simulator artifacts with the incremental build tools."""
import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys

if __package__:
    from .native_physics_gc import physics_build_lock
else:
    from native_physics_gc import physics_build_lock

ROOT = Path(__file__).resolve().parents[1]
RRF_BINARY = ROOT / 'RRF/build/rrf_simulator'
RRF_SUBMODULES = ('RRF/ReprapFirmware', 'RRF/RRFLibraries', 'RRF/CANlib')


ARTIFACT_PATHS = {
    'rrf': RRF_BINARY,
    'native': ROOT / 'src/wasm/cable_solver/target/native/physics.node',
    'wasm': ROOT / 'public/wasm/cable_solver.wasm',
}


def build(artifact, *, stdout=None):
    """Share successful builds only within a single scheduler invocation."""
    if artifact not in ARTIFACT_PATHS:
        raise ValueError(f'Unknown simulator artifact {artifact}')
    directory = os.environ.get('HP_SIM5_BATCH_BUILD_DIR')
    lock_context = _rrf_build_lock() if artifact == 'rrf' else physics_build_lock(ROOT)
    # Different batches publish to the same output. Keep validation, build and
    # certification under the same lock used by the standalone builders.
    with lock_context as lock:
        if not directory:
            return _build(artifact, lock=lock, stdout=stdout)
        path = ARTIFACT_PATHS[artifact]
        stamp = Path(directory) / f'{artifact}.sha256'
        if (stamp.is_file() and path.is_file() and
                stamp.read_text() == hashlib.sha256(path.read_bytes()).hexdigest()):
            return
        stamp.unlink(missing_ok=True)
        _build(artifact, lock=lock, stdout=stdout)
        stamp.write_text(hashlib.sha256(path.read_bytes()).hexdigest())


def _build(artifact, *, lock, stdout=None):
    if artifact == 'rrf':
        _build_rrf(lock=lock, stdout=stdout)
        return
    if __package__:
        from .physics_build_lock import run_physics_build
    else:
        from physics_build_lock import run_physics_build
    command = (['node', 'scripts/build_native_physics.mjs', '--ensure'] if artifact == 'native'
               else ['node', 'scripts/build_cable_wasm.mjs'])
    run_physics_build(ROOT, command, lock, cwd=ROOT, stdout=stdout)


@contextmanager
def _rrf_build_lock():
    lock_dir = ROOT / 'output/build-locks'
    lock_dir.mkdir(parents=True, exist_ok=True)
    with (lock_dir / 'rrf.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield lock


@contextmanager
def local_rrf_build(*, stdout=None):
    """Build the simulator and exclude other helper-managed builds until the caller exits."""
    with _rrf_build_lock() as lock:
        yield _build_rrf(lock=lock, stdout=stdout)


def _build_rrf(*, lock, stdout=None):
    def run(*command):
        subprocess.run(command, cwd=ROOT, check=True, stdout=stdout, stderr=stdout,
                       pass_fds=(lock.fileno(),))

    cmake = shutil.which('cmake') or Path(sys.executable).with_name('cmake')
    if not Path(cmake).is_file():
        raise RuntimeError('Install CMake to build rrf_simulator')
    source = ROOT.resolve() / 'RRF'
    build_dir = RRF_BINARY.parent
    cache = build_dir / 'CMakeCache.txt'
    if build_dir.is_symlink() or build_dir.resolve() != source / 'build':
        raise RuntimeError(f'RRF build directory must be local to {source}. '
                           f'Move the shared build link at {build_dir} aside and retry.')
    if cache.is_file():
        key = 'CMAKE_HOME_DIRECTORY:INTERNAL='
        configured = next((line[len(key):] for line in cache.read_text().splitlines()
                           if line.startswith(key)), None)
        if not configured or Path(configured).resolve() != source:
            raise RuntimeError(f'RRF build cache {cache} belongs to {configured or "an unknown source tree"}, '
                               f'expected {source}. Move the incompatible build directory aside and retry.')
    # Git worktrees start with empty submodule directories. Materialize
    # only missing sources, preserving initialized submodules and edits.
    if (ROOT / '.gitmodules').is_file():
        missing = [path for path in RRF_SUBMODULES if not (ROOT / path / 'src').is_dir()]
        if missing:
            run('git', 'submodule', 'update', '--init', '--', *missing)
    if not cache.is_file():
        run(cmake, '-S', source, '-B', build_dir)
    # A replaced executable can be newer than every object file.
    # Force a relink if it did not come from this incremental build.
    stamp = RRF_BINARY.with_suffix('.sha256')
    if RRF_BINARY.is_file() and (not stamp.is_file() or
            stamp.read_text() != hashlib.sha256(RRF_BINARY.read_bytes()).hexdigest()):
        RRF_BINARY.unlink()
    run(cmake, '--build', RRF_BINARY.parent, '--target', 'rrf_simulator', '--parallel', '2')
    stamp.write_text(hashlib.sha256(RRF_BINARY.read_bytes()).hexdigest())
    return build_dir


def rrf_simulator(*, stdout=None, historical_override=None):
    """Build the default firmware or resolve an explicitly selected prebuilt binary."""
    override = os.environ.get('HP_SIM5_RRF_BINARY')
    if historical_override is not None:
        historical_override = Path(historical_override).resolve(strict=True)
        if override and Path(override).resolve(strict=True) != historical_override:
            raise ValueError('HP_SIM5_RRF_BINARY disagrees with the historical firmware override')
        override = historical_override
    if override:
        binary = Path(override).resolve(strict=True)
        if not binary.is_file() or not os.access(binary, os.X_OK):
            raise RuntimeError(f'Cannot execute HP_SIM5_RRF_BINARY at {binary}')
        return binary
    build('rrf', stdout=stdout)
    return RRF_BINARY


def build_headless_physics(*, stdout=None):
    solver = os.environ.get('HP_SIM5_PHYSICS_SOLVER', 'native').lower()
    override = {'native': 'HP_SIM5_NATIVE_ENGINE', 'wasm': 'HP_SIM5_WASM_PATH'}.get(solver)
    if override is None:
        raise ValueError(f'Unsupported headless physics solver {solver}')
    if not os.environ.get(override):
        build(solver, stdout=stdout)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('artifacts', nargs='+', choices=('rrf', 'native', 'wasm'))
    for artifact in parser.parse_args().artifacts:
        build(artifact)
