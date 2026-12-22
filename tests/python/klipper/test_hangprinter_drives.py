"""The CAN bus side of Klipper's Hangprinter homing, against drives on a socket pair."""
import errno
import socket
import struct
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'klipper/klippy'))
import reactor  # noqa: E402
import chelper  # noqa: E402
from extras import hangprinter_drives  # noqa: E402
from kinematics import winch  # noqa: E402

FRAME = hangprinter_drives.CanBus.FRAME
RTR = hangprinter_drives.CanBus.RTR_FLAG


class Printer:
    command_error = RuntimeError

    def __init__(self):
        self.reactor = reactor.Reactor()
        self.shutdown = False

    def get_reactor(self):
        return self.reactor

    def is_shutdown(self):
        return self.shutdown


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
    drives.in_torque_mode = False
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
    module._hold_at(module.drives[0], 3.)
    module._hold_at(module.drives[1], 4.)
    frames = [FRAME.unpack(drives.recv(64)) for _ in range(5)]
    assert [(can_id >> 5, can_id & 31) for can_id, _size, _data in frames] == [
        (41, 0x0e), (40, 0x0c), (40, 0x0b), (41, 0x0c), (41, 0x0b)]
    assert struct.unpack('<f', frames[0][2][:4]) == (-.125,)
    assert struct.unpack('<fhh', frames[3][2]) == (-4., 0, 0)
    assert struct.unpack('<II', frames[4][2]) == (3, 1)


def test_an_old_or_short_answer_is_not_a_reading(bus):
    printer, drives = bus
    module = make_drives(printer)
    for address in (40, 41):  # these come from an earlier request, or are cut off
        drives.send(FRAME.pack(address << 5 | 0x09, 8, struct.pack('<ff', 99., 0.)))

    def answer_badly():
        requests = [FRAME.unpack(drives.recv(64))[0] & ~RTR for _ in range(2)]
        drives.send(FRAME.pack(requests[0], 8, struct.pack('<ff', 1.5, 0.)))
        drives.send(FRAME.pack(requests[1], 4, struct.pack('<f', 2.5)))

    thread = threading.Thread(target=answer_badly)
    thread.start()
    with pytest.raises(RuntimeError, match='ODrive 41'):
        run(printer, module.read_encoders)
    thread.join()
    assert module.drives[0].turns == 1.5


def test_a_full_transmit_queue_is_tried_again_and_then_reported(bus):
    printer, _drives = bus
    module = make_drives(printer)
    sent, full = [], 3

    def send(frame):
        sent.append(frame)
        if len(sent) <= full:
            raise OSError(errno.ENOBUFS, 'No buffer space available')

    module.bus.sock = SimpleNamespace(send=send)
    run(printer, lambda: module._set_torque(module.drives[0], .1))
    assert len(sent) == 4 and len(set(sent)) == 1
    full = 1000
    with pytest.raises(RuntimeError, match='Unable to send to the motor drives'):
        run(printer, lambda: module._set_torque(module.drives[0], .1))


def test_the_encoder_is_in_front_of_the_gears():
    drive = hangprinter_drives.Drive(Stepper('stepper_a', False), 40, gearing=4.)
    assert (drive.turn_distance, drive.steps_per_turn) == (188.5 / 4, 800)


class FakeDrives(threading.Thread):
    """Two drives that obey, and keep what mode and setpoint they ended up with"""
    def __init__(self, end):
        super().__init__(daemon=True)
        self.end, self.silent = end, set()
        end.settimeout(30)
        self.mode, self.position, self.torques = {40: 3, 41: 3}, {}, []
        self.turns = {40: 1.25, 41: -2.}

    def run(self):
        while True:
            try:
                can_id, _size, data = FRAME.unpack(self.end.recv(64))
            except (OSError, struct.error):
                return
            address, command = (can_id & ~RTR) >> 5, can_id & 31
            if address in self.silent:
                continue
            if can_id & RTR:
                self.end.send(FRAME.pack(can_id & ~RTR, 8, struct.pack('<ff', self.turns[address], 0.)))
            elif command == 0x0b:
                self.mode[address] = struct.unpack('<II', data)[0]
            elif command == 0x0c:
                self.position[address] = struct.unpack('<f', data[:4])[0]
            elif command == 0x0e:
                self.torques.append(address)


@pytest.fixture
def machine(bus, monkeypatch):
    """Everything home() talks to. machine.tick(number) decides how the search goes on."""
    printer, end = bus
    fake = SimpleNamespace(printer=printer, drives=FakeDrives(end), ticks=0, tick=lambda number: 0)
    module = fake.module = make_drives(printer)
    module.toolhead = SimpleNamespace(
        mcu=SimpleNamespace(is_fileoutput=lambda: False), wait_moves=lambda: None, get_last_move_time=lambda: 0.)
    kin = fake.kin = object.__new__(winch.WinchKinematics)
    kin.use_homing_drives(module)
    kin.stepper_enable = SimpleNamespace(set_motors_enable=lambda names, enable: None)
    kin.flex_helper = SimpleNamespace(get_ptr=lambda: None, is_reachable=lambda pos: True)
    ffi = chelper.get_ffi()[0]

    def tick(_homing, _turns, passed, torque):
        fake.ticks += passed
        torque[0] = torque[1] = -.1
        return fake.tick(fake.ticks)

    library = SimpleNamespace(
        winch_homing_alloc=lambda *args: ffi.cast('struct winch_homing *', 1), winch_homing_free=lambda homing: None,
        winch_homing_tick_time=lambda: .002, winch_homing_tick=tick, winch_homing_error=lambda homing: 3,
        winch_homing_finish=lambda *args: None)
    monkeypatch.setattr(chelper, 'get_ffi', lambda: (ffi, library))
    fake.drives.start()

    def home():
        run(printer, lambda: module.home(kin, None))
        raise AssertionError('Homing should have failed')

    fake.home = home
    return fake


def settle(machine, address=40):
    """Wait for the drives to have seen everything that was sent"""
    can_id = address << 5 | 0x09
    assert run(machine.printer, lambda: machine.module.bus.request([can_id]))


def move(machine):
    machine.kin.check_move(SimpleNamespace(end_pos=(0., 0., 0.), move_error=lambda text: RuntimeError(text)))


def assert_holding(machine):
    settle(machine)
    assert machine.drives.mode == {40: 3, 41: 3}
    assert machine.drives.position == {40: 1.25, 41: -2.}
    assert not machine.module.in_torque_mode
    with pytest.raises(RuntimeError, match='Must home axis first'):
        move(machine)


def test_motors_hold_after_a_failed_search(machine):
    machine.kin._homed_axes = 'xyz'  # from an earlier G28
    machine.tick = lambda number: 2 if number > 5 else 0
    with pytest.raises(RuntimeError, match='the nozzle went much too far'):
        machine.home()
    assert_holding(machine)


def test_an_emergency_stop_ends_the_search_at_once(machine):
    def tick(number):
        if number == 5:
            machine.printer.shutdown = True
            machine.drives.torques.clear()
        return 0
    machine.tick = tick
    with pytest.raises(RuntimeError, match='interrupted'):
        machine.home()
    settle(machine)
    assert len(machine.drives.torques) <= 2  # those of the tick during which it came
    assert_holding(machine)


def test_motors_that_still_listen_hold_when_one_goes_silent(machine):
    def tick(number):
        if number >= 5:
            machine.drives.silent = {40}
        return 0
    machine.tick = tick
    with pytest.raises(RuntimeError, match=r'ODrive 40 \(stepper_a\)'):
        machine.home()
    settle(machine, 41)
    assert machine.drives.mode == {40: 1, 41: 3}
    assert machine.drives.position == {41: -2.}


def test_motors_hold_when_klipper_restarts_during_the_search(bus):
    printer, drives = bus
    module = make_drives(printer)
    module.in_torque_mode = True
    module.drives[0].turns, module.drives[1].turns = 1.25, 2.
    module._handle_disconnect()
    frames = [FRAME.unpack(drives.recv(64)) for _ in range(4)]
    assert [(can_id >> 5, can_id & 31) for can_id, _size, _data in frames] == [
        (40, 0x0c), (40, 0x0b), (41, 0x0c), (41, 0x0b)]
    assert [struct.unpack('<f', frames[i][2][:4])[0] for i in (0, 2)] == [1.25, -2.]


def test_only_homing_or_a_declared_position_allows_moves(machine):
    kin = machine.kin
    with pytest.raises(RuntimeError, match='Must home axis first'):
        move(machine)
    kin.flex_helper = SimpleNamespace(is_reachable=lambda pos: True, rebase_pose=lambda pos: None)
    kin.steppers, kin._sync_active_shaper = [], lambda: None
    kin.set_position([0., 0., 0.], 'xyz')
    move(machine)
    kin.clear_homing_state('xyz')  # motors off
    with pytest.raises(RuntimeError, match='Must home axis first'):
        move(machine)
