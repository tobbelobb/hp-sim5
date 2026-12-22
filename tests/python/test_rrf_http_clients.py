"""The live RRF server must survive clients that disconnect at any point of a request."""
import shutil
import socket
import subprocess
import time
import urllib.request
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
BODY = b'G1 X100 F1000'
REQUEST = (b'POST /machine/code HTTP/1.1\r\nHost: localhost\r\nContent-Type: text/plain\r\n'
           b'Content-Length: %d\r\n\r\n' % len(BODY)) + BODY


@pytest.fixture
def server(firmware_simulator, tmp_path):
    shutil.copytree(ROOT / 'RRF/run/vsd/sys', tmp_path / 'sys')
    for name in ('gcodes', 'logs'):
        (tmp_path / name).mkdir()
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    process = subprocess.Popen(
        [str(firmware_simulator), '--vsd', str(tmp_path), '-c', 'sys/config_hp4.g', '--server', '-p', str(port)],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def send(code):
        request = urllib.request.Request(f'http://127.0.0.1:{port}/machine/code', code.encode(),
                                         {'Content-Type': 'text/plain'})
        with urllib.request.urlopen(request, timeout=20) as response:
            return response.read().decode()

    try:
        for _ in range(100):
            try:
                send('M115')
                break
            except OSError:
                assert process.poll() is None
                time.sleep(0.1)
        else:
            pytest.fail('RRF server did not start')
        yield process, port, send
    finally:
        process.kill()
        process.wait()


@pytest.mark.slow
@pytest.mark.parametrize('sent', [REQUEST[:40], REQUEST], ids=['partial-request', 'during-move'])
def test_server_survives_client_disconnects(server, sent):
    process, port, send = server
    send('G92 X0 Y0 Z0')
    # More disconnects than there are HTTP responders, so a leaked responder also fails.
    for _ in range(8):
        with socket.create_connection(('127.0.0.1', port)) as client:
            client.sendall(sent)
            time.sleep(0.004)  # long enough to be accepted, too short to be answered
        assert 'FIRMWARE' in send('M115')
        send('G1 X10 F6000')
    assert process.poll() is None


@pytest.mark.slow
@pytest.mark.parametrize('body, pause', [(b'M115', 0.2), (b'M115\n', 0)], ids=['body-in-later-packet', 'trailing-newline'])
def test_plain_command_bodies_are_read_completely(server, body, pause):
    _, port, _ = server
    with socket.create_connection(('127.0.0.1', port), timeout=20) as client:
        client.sendall(b'POST /machine/code HTTP/1.1\r\nHost: localhost\r\nContent-Type: text/plain\r\n'
                       b'Content-Length: %d\r\n\r\n' % len(body))
        time.sleep(pause)
        client.sendall(body)
        reply = b''.join(iter(lambda: client.recv(65536), b''))
    assert reply.startswith(b'HTTP/1.1 200'), reply
    assert b'FIRMWARE' in reply
