"""Load only when a caller opts into a host C implementation."""

from functools import lru_cache
from pathlib import Path
import subprocess

from cffi import FFI

ROOT = Path(__file__).resolve().parents[1]
ffi = FFI()
ffi.cdef((ROOT / "bindings/host.h").read_text())


@lru_cache(maxsize=1)
def library():
    """Build changed host sources on first use and retain the handle for the process."""
    try:
        subprocess.run(["make", "-s", "-C", ROOT, "bindings"], check=True)
    except (OSError, subprocess.CalledProcessError) as error:
        raise RuntimeError(f"Could not build hp_kinematics. Check make -C {ROOT} bindings") from error
    return ffi.dlopen(str(ROOT / "build/hp_host.so"))
