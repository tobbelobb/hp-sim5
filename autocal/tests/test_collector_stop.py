"""Stopping the collector must leave it time to hold the motors, and report when it could not."""
import subprocess
import sys
import time

import pytest

from autocal import autocal as ac

COLLECTOR = """
import signal, sys, time
def stop(*_):
    time.sleep({delay})
    sys.exit({code})
signal.signal(signal.SIGTERM, stop)
print("ready", flush=True)
time.sleep(60)
"""


def _stop(delay, code):
    process = subprocess.Popen([sys.executable, "-c", COLLECTOR.format(delay=delay, code=code)], stdout=subprocess.PIPE)
    messages = []
    try:
        assert process.stdout.readline() == b"ready\n"
        ac._stop_collector(process, messages.append)
        return process.returncode, messages
    finally:
        process.kill()
        process.wait()
        process.stdout.close()


def test_a_slow_hold_is_not_cut_short():
    started = time.monotonic()
    returncode, messages = _stop(delay=3.3, code=143)
    assert time.monotonic() - started > 3.2
    assert (returncode, messages) == (143, [])


@pytest.mark.parametrize("killed", [False, True])
def test_an_unconfirmed_hold_is_reported(monkeypatch, killed):
    if killed:
        monkeypatch.setattr(ac, "COLLECTOR_STOP_TIMEOUT_S", 0.2)
    returncode, messages = _stop(delay=30 if killed else 0, code=ac.MOTORS_NOT_HELD_EXIT_CODE)
    assert returncode == (-9 if killed else ac.MOTORS_NOT_HELD_EXIT_CODE)
    assert len(messages) == 1 and "MOTORS MAY STILL BE PULLING" in messages[0]
