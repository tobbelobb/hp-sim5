"""Serialize the canonical native and Wasm build commands on Linux and macOS."""
import fcntl
import os
from pathlib import Path
import sys

lock_path = Path(__file__).resolve().parents[1] / 'output/build-locks/physics.lock'
lock_path.parent.mkdir(parents=True, exist_ok=True)
with lock_path.open('a') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    os.set_inheritable(lock.fileno(), True)
    os.chdir(os.environ['HP_SIM5_BUILD_CWD'])
    os.execvpe(sys.argv[1], sys.argv[1:],
               dict(os.environ, HP_SIM5_PHYSICS_BUILD_LOCKED='1', CARGO_BUILD_JOBS='2'))
