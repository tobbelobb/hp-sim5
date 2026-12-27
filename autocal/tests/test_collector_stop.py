"""Stopping the collector must leave it time to hold the motors, and report when it could not."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import pty
import signal
import subprocess
import sys
import threading
import time

import pytest

from autocal import autocal as ac

ROOT = Path(__file__).resolve().parents[2]
HOLD = "M569.4 P40.0:41.0:42.0 T0.0:0.0:0.0"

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


@pytest.fixture
def printer():
    """A real-machine stand-in: takes G-code over HTTP and lists what it received."""
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            line = self.rfile.read(int(self.headers["Content-Length"])).decode()
            server.lines.append(line)
            server.contacted.set()
            if line != HOLD:
                time.sleep(server.delay)
            reply = b"pos_mode, pos_mode, pos_mode, " if line == HOLD else b""
            try:
                self.send_response(200)
                self.send_header("Content-Length", str(len(reply)))
                self.end_headers()
                self.wfile.write(reply)
            except OSError:
                pass

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.lines, server.contacted, server.delay = [], threading.Event(), 0
    server.url = f"http://127.0.0.1:{server.server_port}"
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield server
    server.shutdown()
    server.server_close()


@pytest.mark.parametrize("key", [b"\x03", b"\x04"], ids=["ctrl-c", "ctrl-d"])
def test_leaving_the_step_prompt_holds_the_motors(printer, key):
    terminal, child_end = pty.openpty()
    process = subprocess.Popen(
        ["node", "autocal/control/cli/collect_sweep_data.mjs", "--machineType", "slideprinter", "--no-ws",
         "--server", printer.url, "--output-file", os.devnull, "--step-gcode"],
        cwd=ROOT, stdin=child_end, stdout=child_end, stderr=child_end, start_new_session=True)
    os.close(child_end)
    output, answered = b"", 0
    try:
        while True:
            try:
                output += os.read(terminal, 4096)
            except OSError:  # the collector closed its end
                break
            if output.count(b"Enter to send") > answered:
                answered += 1
                os.write(terminal, b"\r" if answered == 1 else key)  # send one command, then leave
        assert process.wait(timeout=10) == 130, output.decode()
        assert len(printer.lines) == 2 and printer.lines[-1] == HOLD
        assert b"MOTORS MAY STILL BE PULLING" not in output
    finally:
        process.kill()
        process.wait()
        os.close(terminal)


@pytest.mark.parametrize("signum,code", [(signal.SIGINT, 130), (signal.SIGTERM, 143), (signal.SIGHUP, 129)])
def test_stopping_autocal_on_a_machine_holds_the_motors(printer, tmp_path, signum, code):
    printer.delay = 0.8
    process = subprocess.Popen(
        [sys.executable, "autocal/autocal.py", "--machine-type", "slideprinter",
         "--dataset", str(tmp_path / "sweeps.json"), "--collector-args", "--server", printer.url],
        cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        assert printer.contacted.wait(60)
        process.send_signal(signum)
        time.sleep(0.3)
        process.send_signal(signum)  # an impatient second attempt
        output, _ = process.communicate(timeout=20)
        assert process.returncode == code, output
        assert printer.lines[-1] == HOLD and printer.lines.count(HOLD) == 1
        assert "MOTORS MAY STILL BE PULLING" not in output
    finally:
        process.kill()
        process.wait()


def test_signals_ignored_by_the_caller_stay_ignored():
    previous = signal.signal(signal.SIGHUP, signal.SIG_IGN)
    try:
        with ac._handle_signals((signal.SIGHUP,), ac._exit_on_signal):
            assert signal.getsignal(signal.SIGHUP) is signal.SIG_IGN
        assert signal.getsignal(signal.SIGHUP) is signal.SIG_IGN
    finally:
        signal.signal(signal.SIGHUP, previous)
