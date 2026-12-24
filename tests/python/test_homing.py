"""G28 on simulated Hangprinters: the real firmware, slack lines, and a bed that can be hit.

Each run starts scripts/simulate_homing.mjs, which closes the loop between the firmware's CAN
frames and the headless physics. A run takes one to three seconds.
"""
import fcntl
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

pytestmark = pytest.mark.slow

ROOT = Path(__file__).resolve().parents[2]
MACHINES = ('hp3', 'hp4', 'hp5')
FIRMWARE = ('rrf', 'klipper')
ANCHORS = {
    'hp3': [(0, -1900, -280), (1645.448, 950, -280), (-1645.448, 950, -280), (0, 0, 1900)],
    'hp5': [(0, -1900, -280), (1900, 0, -280), (0, 1900, -280), (-1900, 0, -280), (0, 0, 1900)],
}
ANCHORS['hp4'] = ANCHORS['hp3']
MIN_FORCE = {('rrf', 'hp3'): 3., ('rrf', 'hp4'): 10., ('rrf', 'hp5'): 3.,
             ('klipper', 'hp3'): 2.5, ('klipper', 'hp4'): 10., ('klipper', 'hp5'): 2.5}
MOVER_KG = .081
SLACK = [30, 12, 40, 8, 55]
UP = 'G1 Z20 F6000\n'  # off the bed, so that the lines carry everything


@pytest.fixture(scope='module')
def klipper_helper():
    """Compile Klipper's C code once, not in every simulation that starts"""
    locks = ROOT / 'output/build-locks'
    locks.mkdir(parents=True, exist_ok=True)
    with (locks / 'klipper.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        subprocess.run([sys.executable, '-c', 'import chelper; chelper.get_ffi()'], cwd=ROOT / 'klipper/klippy', check=True)


@pytest.fixture
def home(firmware_simulator, klipper_helper):
    def run(firmware, machine, fails=False, **options):
        # HP_SIM5_SERVO_SPEEDUP runs every homing on other servos: 1 for the scenes' ODrives.
        speedup = os.environ.get('HP_SIM5_SERVO_SPEEDUP')
        servo = {'servoSpeedup': speedup if speedup == 'perfect' else float(speedup)} if speedup else {}
        options = {'firmware': firmware, 'machine': machine, **servo, **options}
        done = subprocess.run(['node', str(ROOT / 'scripts/simulate_homing.mjs'), json.dumps(options)],
                              cwd=ROOT, env={**os.environ, 'RRF_SIMULATOR': str(firmware_simulator)},
                              capture_output=True, text=True, timeout=120)
        assert done.returncode == 0, done.stderr[-3000:]
        result = json.loads(done.stdout.splitlines()[-1])
        print({key: value for key, value in result.items() if key != 'output'})
        print(result['output'][-2000:])
        assert fails == (result['exitCode'] != 0 or 'Homing failed' in result['output'])
        return result
    return run


def found(result):
    """Every time a nozzle was found: how long that took, and the expected error"""
    return [(float(time), float(error)) for time, error in
            re.findall(r'Found the nozzle at .* after ([\d.]+) s, to about ([\d.]+) mm', result['output'])]


def assert_at(result, position, tolerance_mm):
    assert math.dist(result['nozzle'][:2], position[:2]) < tolerance_mm
    assert result['nozzle'][2] == pytest.approx(position[2], abs=.3)


def expected_forces(firmware, machine, z, weight_kg=MOVER_KG):
    """The lowest line forces that hold the mover still above the origin with every line at its
    configured minimum or above, by balance of forces."""
    minimum, weight = MIN_FORCE[firmware, machine], weight_kg * 9.81
    *low, _top = ANCHORS[machine]
    down = sum((z - anchor[2]) / math.dist(anchor, (0, 0, z)) for anchor in low)
    top = max(minimum, minimum * down + weight)
    return [(top - weight) / down] * len(low) + [top]


def assert_resting_forces(result, firmware, machine):
    """After G28 alone, the nozzle touches the bed or hovers a hair above it. The bed may carry some of
    the weight, but the lines must balance, and pull neither much more nor much less than they should."""
    *low, top = result['lineForcesN']
    *want_low, want_top = expected_forces(firmware, machine, 0)
    weight = MOVER_KG * 9.81
    assert result['driveModes'] == ['position'] * len(result['lineForcesN'])
    assert max(low) - min(low) < 1
    down = sum(-anchor[2] / math.dist(anchor, (0, 0, 0)) for anchor in ANCHORS[machine][:-1]) / len(low)
    assert top + result['bedForceN'] == pytest.approx(sum(low) * down + weight, abs=.7)
    # A tenth of a millimetre of nozzle height is worth a few newtons, so leave room for that
    assert top == pytest.approx(want_top, abs=.5 * want_top + .5)
    assert low == pytest.approx(want_low, abs=.35 * want_low[0] + 1.3)


def assert_forces(result, expected):
    # One newton is a few hundredths of a millimetre of line, and lines that pull against each other share
    # such errors unevenly. This still tells the right tension from none, and from twice as much.
    for force, wanted in zip(result['lineForcesN'], expected, strict=True):
        assert force == pytest.approx(wanted, abs=max(2.2, .15 * wanted)), result['lineForcesN']


@pytest.mark.parametrize('machine', MACHINES)
@pytest.mark.parametrize('firmware', FIRMWARE)
def test_homing_from_slack_lines_with_rope_in_layers(home, firmware, machine):
    # The firmware models layers as a smooth spiral, but the simulated radius grows in steps of one
    # layer per spool turn. Between steps the line drifts off the spiral by up to a quarter of the
    # buildup coefficient: 1.6 mm on HP3 and HP5, 0.8 mm on HP4 with its 2:1 advantage. No firmware
    # setting explains that. Over 16 starts it left up to 3.3 mm on RRF HP3, and CI measured 2.3 mm
    # for this HP3 fixture, so allow 3.5 mm here. The homing search itself follows the spiral
    # exactly (test_homing_core.py), which is where the buildup root is pinned tightly.
    result = home(firmware, machine, layered=True, scene=str(ROOT / f'tests/fixtures/homing/{machine}.usda'))
    assert math.hypot(*result['start'][:2]) > 150 and result['start'][2] < 1
    [(seconds, expected_error)] = found(result)
    assert seconds < 6
    assert expected_error < 5
    assert_at(result, (0, 0, 0), 3.5)
    assert min(result['lineForcesN']) > .5 * min(expected_forces(firmware, machine, 0))
    # It flew high enough to see something and low enough to be safe, and did not crash into the bed
    assert 100 < result['highestMm'] < 260
    assert result['hardestHitMmS'] < 500
    assert result['bedForceN'] < 4


@pytest.mark.parametrize('machine', MACHINES)
@pytest.mark.parametrize('firmware', FIRMWARE)
def test_a_heavy_mover_with_friction_and_wrong_weight_is_homed_precisely(home, firmware, machine):
    result = home(firmware, machine, gcode=f'G28\n{UP}', weightKg=1.8, start={
        'shiftMm': [60, 210, 0], 'slackMm': SLACK, 'moverMassKg': 1.5,
    }, motor={'coulombFriction': .015, 'stictionTorque': .02, 'coggingTorque': .02})
    [(seconds, _)] = found(result)
    assert seconds < 6
    assert_at(result, (0, 0, 20), 1.2)
    assert_forces(result, expected_forces(firmware, machine, 20, 1.5))


@pytest.mark.parametrize('machine', MACHINES)
@pytest.mark.parametrize('firmware', FIRMWARE)
@pytest.mark.parametrize('flex', ['F0', 'F1'])
def test_line_tension_is_right_after_homing(home, firmware, machine, flex):
    result = home(firmware, machine, gcode=f'M666 {flex}\nG28\n{UP}',
                  start={'shiftMm': [-120, -150, 0], 'slackMm': SLACK})
    assert_at(result, (0, 0, 20), 1)
    assert_forces(result, expected_forces(firmware, machine, 20))


@pytest.mark.parametrize('firmware', FIRMWARE)
def test_homing_on_the_scenes_odrive_servos(home, firmware):
    # The other tests home with perfectly tracking servos, the app's default. The scenes' ODrive
    # servos lag a moving target and are limited in torque and speed. Homing on them must still find
    # the nozzle and leave the right tension.
    result = home(firmware, 'hp4', gcode=f'G28\n{UP}', servoSpeedup=1,
                  start={'shiftMm': [-120, -150, 0], 'slackMm': SLACK})
    [(seconds, _)] = found(result)
    assert seconds < 6
    assert_at(result, (0, 0, 20), 1)
    assert_forces(result, expected_forces(firmware, 'hp4', 20))


@pytest.mark.parametrize('machine', MACHINES)
@pytest.mark.parametrize('firmware', FIRMWARE)
@pytest.mark.parametrize('flex', ['F0', 'F1'])
def test_no_move_is_needed_after_homing_to_get_the_tension_right(home, firmware, machine, flex):
    result = home(firmware, machine, gcode=f'M666 {flex}\nG28\n', start={'shiftMm': [-120, -150, 0], 'slackMm': SLACK})
    assert_at(result, (0, 0, 0), 1)
    assert_resting_forces(result, firmware, machine)


@pytest.mark.parametrize('machine', MACHINES)
@pytest.mark.parametrize('firmware', FIRMWARE)
def test_declaring_the_position_after_homing_keeps_the_tension(home, firmware, machine):
    declare = {'rrf': 'G92 X0 Y0 Z0', 'klipper': 'SET_KINEMATIC_POSITION X=0 Y=0 Z=0'}[firmware]
    result = home(firmware, machine, gcode=f'M666 F0\nG28\n{declare}\nM666 F1\n{UP}',
                  start={'shiftMm': [60, 90, 0], 'slackMm': SLACK})
    assert_at(result, (0, 0, 20), 1)
    assert_forces(result, expected_forces(firmware, machine, 20))


@pytest.mark.parametrize('machine', MACHINES)
@pytest.mark.parametrize('firmware', FIRMWARE)
def test_a_hanging_nozzle_is_homed_again_after_the_force_model_changed(home, firmware, machine):
    result = home(firmware, machine, start={'shiftMm': [150, -100, 0], 'slackMm': SLACK},
                  gcode='G28\nG1 X200 Y100 Z60 F12000\nM666 F0\nG28\nM666 F1\nG1 X0 Y0 Z20 F12000\n')
    assert len(found(result)) == 2
    assert_at(result, (0, 0, 20), 1)
    assert_forces(result, expected_forces(firmware, machine, 20))


@pytest.mark.parametrize('machine', ['hp3', 'hp4'])
@pytest.mark.parametrize('setting', ['F2', 'S10000', 'I6:6:6:6 X60:60:60:60'])
@pytest.mark.parametrize('by_hand', [True, False])
def test_rrf_homing_right_after_m666_leaves_the_tension_of_the_new_settings(home, machine, setting, by_hand):
    # By hand: homeall.g declares that the nozzle, placed at the origin, is there
    options = {'files': {'homeall.g': 'G92 X0 Y0 Z0\n'}} if by_hand else {
        'start': {'shiftMm': [150, -100, 0], 'slackMm': SLACK}}
    moves = f'G28\n{UP}'
    configured = home('rrf', machine, gcode=moves + 'G1 Z0 F6000\n' + moves, config=[f'M666 {setting}'], **options)
    changed = home('rrf', machine, gcode=f'{moves}G1 Z0 F6000\nM666 {setting}\n{moves}', **options)
    assert_at(changed, (0, 0, 20), 2)  # S10000 is half the real stiffness, so the position is off too
    # On HP4 two homings differ by some 0.4 N (standard deviation), and the old settings by 4 N or more
    assert changed['lineForcesN'] == pytest.approx(configured['lineForcesN'], abs=.8, rel=.14)


@pytest.mark.parametrize('declare', ['G92 X0 Y0 Z0\n', 'G28\n'])
@pytest.mark.parametrize('flex', ['F0', 'F1'])
def test_rrf_tension_after_m666_t_on_a_homed_machine(home, declare, flex):
    # The lines still hold what G28 left in them, whatever T says. The next move changes that to T
    result = home('rrf', 'hp3', start={'shiftMm': [60, 90, 0], 'slackMm': SLACK},
                  gcode=f'M666 F0\nG28\nM666 T15:15:15:7.35\n{declare}M666 {flex}\n{UP}G1 Z0 F6000\nG1 Z20 F6000\n')
    assert_at(result, (0, 0, 20), 1)
    if flex == 'F1':
        assert_forces(result, expected_forces('rrf', 'hp3', 20))
    else:
        # Going up slackens the low lines and tightens nothing else, so do not expect 15 N on the dot
        assert result['lineForcesN'][:3] == pytest.approx([13] * 3, abs=3)


SPOOL_MACRO = ('[gcode_macro SPOOL_UNCERTAIN]\ngcode:\n'
               '  {action_respond_info("Spool history uncertain: %s" % printer.toolhead.spool_history.uncertain)}')
# Klipper's file output has no clock to wait for, so its spool history lags behind the G-code. M666 A1 changes nothing
# on these machines, but generates the steps of every queued move first.
SHOW_UNCERTAIN = {'rrf': 'M400\nM409 K"move.kinematics.spoolUncertain"\n', 'klipper': 'M666 A1\nSPOOL_UNCERTAIN\n'}
TUNING_CONFIG = {'rrf': lambda height: [f'M666.2 H{height}'],
                 'klipper': lambda height: [f'strain_tuning_height: {height}', SPOOL_MACRO]}


def uncertain(result):
    """The spool history's uncertainty flag, each time the job asked for it"""
    return [flag in ('true', 'True') for flag in
            re.findall(r'Spool history uncertain: (\w+)|"result":(true|false)', result['output']) for flag in flag if flag]


@pytest.mark.parametrize('firmware', FIRMWARE)
def test_homing_tunes_the_strain_storage_until_rope_of_unknown_history_pays_out(home, firmware):
    # With spool history compensation on, the search winds every line at a known pull and records that. Rope that
    # it did not wind is left over from before, of unknown history: the lower lines reach it about 150 mm beyond
    # the origin, the top line as soon as the nozzle is lower or further out than at the origin.
    show = SHOW_UNCERTAIN[firmware]
    result = home(firmware, 'hp4', config=TUNING_CONFIG[firmware](0),
                  gcode=f'G28\n{show}G1 Z300 F6000\nG1 X40 Y-40 Z5\n{show}G1 X0 Y280\n{show}',
                  start={'shiftMm': [150, -100, 0], 'slackMm': SLACK})
    [(seconds, _)] = found(result)
    assert seconds < 6
    assert uncertain(result) == [False, False, True]


@pytest.mark.parametrize('firmware', FIRMWARE)
@pytest.mark.parametrize('height', [0, 700])
def test_a_strain_storage_tuning_lift_lets_the_lower_lines_out_further(home, firmware, height):
    # Lifting by 650 mm lets the lower lines out by 190 mm or so, a bit more than the search alone
    show = SHOW_UNCERTAIN[firmware]
    result = home(firmware, 'hp4', config=TUNING_CONFIG[firmware](height),
                  gcode=f'G28\nG4 P100\n{show}G1 Z650 F30000\n{UP}{show}',
                  start={'shiftMm': [150, -100, 0], 'slackMm': SLACK})
    assert len(found(result)) == 1
    assert uncertain(result) == [False, height == 0]
    assert result['highestMm'] == pytest.approx(max(height, 650), abs=5)
    assert_at(result, (0, 0, 20), 1.2)


@pytest.mark.parametrize('firmware', FIRMWARE)
def test_a_strain_storage_tuning_lift_out_of_reach_is_skipped(home, firmware):
    # The top anchor is 1900 mm up
    result = home(firmware, 'hp4', config=TUNING_CONFIG[firmware](5000), gcode=f'G28\n{UP}',
                  start={'shiftMm': [150, -100, 0], 'slackMm': SLACK})
    assert len(found(result)) == 1
    assert 'skipped the strain storage tuning lift' in result['output']
    assert result['highestMm'] < 260
    assert_at(result, (0, 0, 20), 1.2)


def test_rrf_strain_storage_tuning_lift_stops_at_the_m208_maximum(home):
    result = home('rrf', 'hp4', config=['M208 Z500', 'M666.2 H700'], gcode=f'G28\n{UP}',
                  start={'shiftMm': [150, -100, 0], 'slackMm': SLACK})
    assert len(found(result)) == 1
    assert 'skipped' not in result['output']
    assert result['highestMm'] == pytest.approx(500, abs=5)
    assert_at(result, (0, 0, 20), 1.2)


def test_rrf_homing_file_can_add_steps_around_the_built_in_homing(home):
    result = home('rrf', 'hp3', files={'homeall.g': f'G28\n{UP}'}, start={'shiftMm': [150, -100, 0], 'slackMm': SLACK})
    assert len(found(result)) == 1
    assert 'rror' not in result['output'].split('Starting G-code')[1]
    assert_at(result, (0, 0, 20), 1)


@pytest.mark.parametrize('firmware', FIRMWARE)
def test_homing_gives_up_when_the_mover_weight_is_nonsense(home, firmware):
    # 18 times too much lifts the nozzle off, but it must not reach the top anchor at 1900 mm
    result = home(firmware, 'hp3', fails=True, gcode=f'G28\n{UP}', weightKg=1.5,
                  start={'shiftMm': [150, -100, 0], 'slackMm': SLACK})
    assert not found(result)
    weight_setting = {'rrf': 'M666 W', 'klipper': 'winch_mover_weight'}[firmware]
    assert re.search(f'Homing failed: .*({weight_setting}|do not match the configured anchors)', result['output'])
    assert result['highestMm'] < 1850
    assert result['machineTimeS'] < 20


def test_rrf_does_not_move_when_homing_failed(home):
    result = home('rrf', 'hp3', fails=True, gcode=f'G28\n{UP}', config=['M569 P40.0 S0'],
                  start={'shiftMm': [150, -100, 0], 'slackMm': SLACK})
    assert not found(result)
    assert 'Homing failed' in result['output']
    assert 'insufficient axes homed' in result['output']


MODE, POSITION, TORQUE, ENCODER = 0x0b, 0x0c, 0x0e, 0x09
FAULTS = {
    'silent drive': {'fault': 'silent', 'afterS': 2, 'address': 41},
    'torque command': {'fault': 'undelivered', 'afterS': 2, 'address': 42, 'command': TORQUE},
    'mode change at the start': {'fault': 'undelivered', 'afterS': 0, 'address': 42, 'command': MODE},
    'mode change at the end': {'fault': 'undelivered', 'afterS': 2, 'address': 42, 'command': MODE},
    'encoder request': {'fault': 'undelivered', 'afterS': 2, 'address': 42, 'command': ENCODER},
    'emergency stop': {'fault': 'emergency stop', 'afterS': 2},
}


@pytest.mark.parametrize('firmware, fault', [('rrf', fault) for fault in FAULTS] + [
    ('klipper', fault) for fault in FAULTS if fault not in ('encoder request', 'emergency stop')])
def test_motors_stop_pulling_when_something_goes_wrong(home, firmware, fault):
    result = home(firmware, 'hp4', fails=True, gcode=f'G28\n{UP}', faults=[FAULTS[fault]],
                  start={'shiftMm': [150, -100, 0], 'slackMm': SLACK})
    assert not found(result)
    # A silent drive cannot be helped, but all others must hold their motors
    assert result['driveModes'] == ['position', 'torque' if fault == 'silent drive' else 'position', 'position', 'position']
    # They had 0.3 s to come to rest where they were
    assert max(result['lineForcesN']) < 60
    if firmware == 'rrf' and fault != 'emergency stop':
        assert 'insufficient axes homed' in result['output']


@pytest.mark.parametrize('firmware', FIRMWARE)
@pytest.mark.parametrize('address', [40, 42])
@pytest.mark.parametrize('after_s, command', [(0, MODE), (0, TORQUE), (2, MODE), (2, POSITION), (2, TORQUE)])
def test_one_lost_message_does_no_harm(home, firmware, address, after_s, command):
    result = home(firmware, 'hp4', start={'shiftMm': [150, -100, 0], 'slackMm': SLACK},
                  faults=[{'fault': 'lost', 'afterS': after_s, 'address': address, 'command': command}])
    assert len(found(result)) == 1
    assert_at(result, (0, 0, 0), 1)
    assert_resting_forces(result, firmware, 'hp4')


@pytest.mark.parametrize('address, message', [('40.0', 'one ODrive per motor'), ('63.0', 'one ODrive per motor'), ('0.1', 'driven locally')])
def test_rrf_refuses_wrong_drives_without_touching_any(home, monkeypatch, address, message):
    monkeypatch.setenv('MALLOC_PERTURB_', '254')  # memory that nobody initialised is not zero
    result = home('rrf', 'hp3', fails=True, config=[f'M584 Y{address}'])
    assert message in result['output']
    assert result['commands'] == 0


def test_rrf_is_not_homed_if_the_encoders_do_not_answer_at_the_origin(home):
    start = {'shiftMm': [150, -100, 0], 'slackMm': SLACK}
    homed = home('rrf', 'hp4', start=start)
    [(seconds, _)] = found(homed)
    result = home('rrf', 'hp4', fails=True, gcode=f'G28\n{UP}', start=start,
                  faults=[{'fault': 'silent', 'afterS': seconds + .2, 'address': 43}])  # on the way to the origin
    assert len(found(result)) == 1
    assert 'no encoder reading from ODrive 43' in result['output']
    assert 'insufficient axes homed' in result['output']
