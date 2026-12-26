"""Load only when a caller opts into a host C implementation."""

from pathlib import Path
import subprocess
from threading import Lock

from cffi import FFI

ROOT = Path(__file__).resolve().parents[1]
ffi = FFI()
ffi.cdef((ROOT / "bindings/host.h").read_text())
_load_lock = Lock()
_handle = None


def library():
    """Build changed host sources on first use and retain the handle for the process."""
    global _handle
    # CFFI must see each public type exactly once, even if several sessions
    # on different threads start their first replay together.
    with _load_lock:
        if _handle is None:
            try:
                subprocess.run(["make", "-s", "-C", ROOT, "bindings"], check=True)
            except (OSError, subprocess.CalledProcessError) as error:
                raise RuntimeError(f"Could not build hp_kinematics. Check make -C {ROOT} bindings") from error
            handle = ffi.dlopen(str(ROOT / "build/hp_host.so"))
            ffi.cdef((ROOT / "build/calibration.cdef").read_text())
            _handle = handle
        return _handle
