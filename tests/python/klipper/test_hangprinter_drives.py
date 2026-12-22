"""The CAN bus side of Klipper's Hangprinter homing, against drives on a socket pair."""
import socket
import struct
import sys
import threading
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'klipper/klippy'))
import reactor  # noqa: E402
from extras import hangprinter_drives  # noqa: E402

FRAME = hangprinter_drives.CanBus.FRAME
RTR = hangprinter_drives.CanBus.RTR_FLAG


class Printer:
    command_error = RuntimeError

    def __init__(self):
        self.reactor = reactor.Reactor()

    def get_reactor(self):
        return self.reactor


class Stepper:
    def __init__(self, name, inverted):
        self.name, self.inverted = name, inverted

    def get_name(self):
        return self.name

    def get_rotation_distance(self):
        return 188.5, 3200

    def get_dir_inverted(self):
        return self.inverted, self.inverted


@pytest.fixture
def bus(monkeypatch):
    ours, drives = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)

    class CanSocket:
        def __init__(self, *args):
            assert args == (socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)

        def bind(self, address):
            assert address == ('can7',)

        def __getattr__(self, name):
            return getattr(ours, name)

    monkeypatch.setattr(hangprinter_drives.socket, 'socket', CanSocket)
    drives.settimeout(2)
    yield Printer(), drives
    ours.close()
    drives.close()


def run(printer, action):
    """Run action in a greenlet of a live reactor, as Klippy runs a G-code command."""
    result = []

    def callback(eventtime):
        try:
            result.append(action())
        except Exception as error:
            result.append(error)
        printer.reactor.end()

    printer.reactor.register_callback(callback)
    printer.reactor.run()
    if isinstance(result[0], Exception):
        raise result[0]
    return result[0]


def make_drives(printer):
    drives = object.__new__(hangprinter_drives.HangprinterDrives)
    drives.printer = printer
    drives.bus = hangprinter_drives.CanBus(printer, 'can7')
    drives.drives = [hangprinter_drives.Drive(Stepper('stepper_a', False), 40),
                     hangprinter_drives.Drive(Stepper('stepper_b', True), 41)]
    return drives


def answer(drives, turns):
    """Answer one encoder request per drive, newest first, between unrelated traffic."""
    requests = [FRAME.unpack(drives.recv(64)) for _ in turns]
    drives.send(FRAME.pack(40 << 5 | 0x01, 8, bytes(8)))  # a heartbeat
    for can_id, _size, _data in reversed(requests):
        assert can_id & RTR
        value = turns.get((can_id & ~RTR) >> 5)
        if value is not None:
            drives.send(FRAME.pack(can_id & ~RTR, 8, struct.pack('<ff', value, 0.)))


def test_encoders_are_read_together_and_follow_the_motor_direction(bus):
    printer, drives = bus
    module = make_drives(printer)
    module.drives[1].reference = .5
    thread = threading.Thread(target=answer, args=(drives, {40: 1.25, 41: -2.}))
    thread.start()
    assert run(printer, module.encoder_degrees) == {40: 1.25 * 360, 41: 1.5 * 360}
    thread.join()


def test_a_silent_drive_is_named(bus):
    printer, drives = bus
    module = make_drives(printer)
    thread = threading.Thread(target=answer, args=(drives, {40: 1., 41: None}))
    thread.start()
    with pytest.raises(RuntimeError, match=r'ODrive 41 \(stepper_b\)'):
        run(printer, module.read_encoders)
    thread.join()


def test_commands_are_odrive_frames(bus):
    printer, drives = bus
    module = make_drives(printer)
    module._set_torque(module.drives[1], .125)
    module._hold([3., 4.])
    frames = [FRAME.unpack(drives.recv(64)) for _ in range(5)]
    assert [(can_id >> 5, can_id & 31) for can_id, _size, _data in frames] == [
        (41, 0x0e), (40, 0x0c), (40, 0x0b), (41, 0x0c), (41, 0x0b)]
    assert struct.unpack('<f', frames[0][2][:4]) == (-.125,)
    assert struct.unpack('<fhh', frames[3][2]) == (-4., 0, 0)
    assert struct.unpack('<II', frames[4][2]) == (3, 1)
