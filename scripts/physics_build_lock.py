"""Serialize the canonical native and Wasm build commands on Linux and macOS."""
import os
from pathlib import Path
import sqlite3
import subprocess
import sys

from native_physics_gc import collect, physics_build_lock

root = Path(__file__).resolve().parents[1]
with physics_build_lock(root) as lock:
    command = sys.argv[1:]
    env = dict(os.environ, HP_SIM5_PHYSICS_BUILD_LOCKED='1', CARGO_BUILD_JOBS='2')
    os.chdir(env['HP_SIM5_BUILD_CWD'])
    if Path(command[1]).name == 'build_native_physics.mjs':
        # Keep the lock in the child too, so another build cannot start if the
        # launcher goes away while the builder is still publishing files.
        status = subprocess.call(command, env=env, pass_fds=(lock.fileno(),))
        if status:
            sys.exit(status if status > 0 else 128 - status)
        try:
            removed = collect(root)
            if removed:
                print(f'Removed {len(removed)} unused native physics generation(s)', file=sys.stderr)
        except (OSError, ValueError, RuntimeError, sqlite3.Error, subprocess.CalledProcessError) as error:
            print(f'Native physics cleanup skipped: {error}', file=sys.stderr)
        sys.exit(0)
    os.set_inheritable(lock.fileno(), True)
    os.execvpe(command[0], command, env)
