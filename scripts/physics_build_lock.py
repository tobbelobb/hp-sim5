"""Serialize the canonical native and Wasm build commands on Linux and macOS."""
import os
from pathlib import Path
import sqlite3
import subprocess
import sys

if __package__:
    from .native_physics_gc import collect, physics_build_lock
else:
    from native_physics_gc import collect, physics_build_lock


def run_physics_build(root, command, lock, *, cwd, stdout=None):
    env = dict(os.environ, HP_SIM5_PHYSICS_BUILD_LOCKED='1', CARGO_BUILD_JOBS='2')
    # The builder keeps the lock if the launcher goes away during publication.
    subprocess.run(command, cwd=cwd, env=env, stdout=stdout, stderr=stdout,
                   pass_fds=(lock.fileno(),), check=True)
    if Path(command[1]).name == 'build_native_physics.mjs':
        try:
            removed = collect(root)
            if removed:
                print(f'Removed {len(removed)} unused native physics generation(s)', file=sys.stderr)
        except (OSError, ValueError, RuntimeError, sqlite3.Error, subprocess.CalledProcessError) as error:
            print(f'Native physics cleanup skipped: {error}', file=sys.stderr)


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[1]
    with physics_build_lock(root) as lock:
        try:
            run_physics_build(root, sys.argv[1:], lock, cwd=os.environ['HP_SIM5_BUILD_CWD'])
        except subprocess.CalledProcessError as error:
            sys.exit(error.returncode if error.returncode > 0 else 128 - error.returncode)
