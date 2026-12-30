"""The homing search of both firmwares (hangprinter_homing.h) alone, on a rigid toy machine.

test_homing.py runs it on real firmware and a real simulation. This covers what those machines do
not have: other numbers of lines, a firmware that is held up, and configurations that make no sense.
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from hp_kinematics.bindings import Homing, turns_from_origin as firmware_turns_from_origin

RUNNING, DONE, FAILED = range(3)
BAD_CONFIG, NO_FIT, TOO_LATE = 1, 5, 7
WEIGHT_N, MM_PER_TURN, ROTOR_KG = 10., 190., .06


@pytest.fixture
def core():
    return Homing()


def machine(lines):
    """A ring of low anchors and one above. One row per line for Homing.start()."""
    angles = np.arange(lines - 1) * 2 * math.pi / (lines - 1) + .3
    anchors = np.vstack([np.c_[1900 * np.cos(angles), 1900 * np.sin(angles), np.full(lines - 1, -280.)], [0, 0, 1900]])
    return np.c_[anchors, np.linalg.norm(anchors, axis=1), np.tile([MM_PER_TURN, 0, 0, 0, ROTOR_KG, 5], (lines, 1))].astype(np.float32)


def start(core, table, weight=WEIGHT_N, low=3., high=100., reach=200.):
    return core.start(table, weight_n=weight, min_n=low, max_n=high, reach_mm=reach)


def turns_from_origin(table, length):
    """Rigid lines on spools that pay out mm = a t + b t^2 in motor turns t from the origin"""
    a, b, paid_out = table[:, 4].astype(float), table[:, 5].astype(float), length - table[:, 3]
    return 2 * paid_out / (a + np.sqrt(a * a + 4 * b * paid_out))


def home(core, table, late=lambda call: 1, nudge_at=None, at=(130., -90., 0.), *,
         weight=WEIGHT_N, line_drag=None, **settings):
    """Rigid lines, so the motors turn with the nozzle. late() says how many ticks have passed at each call.
    At the call nudge_at, one motor turns a little more than the nozzle moved."""
    assert start(core, table, weight=weight, **settings) == 0
    anchors, step = table[:, :3].astype(float), .001
    rotors = table[:, 8].astype(float)
    impact = None
    lifted = False
    at, speed = np.array(at), np.zeros(3)
    first = turns_from_origin(table, np.linalg.norm(at - anchors, axis=1))
    for call in range(2000):
        turns = (turns_from_origin(table, np.linalg.norm(at - anchors, axis=1)) - first).astype(np.float32)
        if call == nudge_at:
            turns[1] += .05
        report = core.tick(turns, late(call))
        status, force, found = report.status, report.force_n, report.pos_mm
        if status != RUNNING:
            return SimpleNamespace(status=status, off_mm=np.linalg.norm(found - at), found=found, calls=call + 1,
                                   touched=report.touched, impact_mm_s=impact)
        for _ in range(20 * late(call + 1)):
            directions = (at - anchors) / np.linalg.norm(at - anchors, axis=1)[:, None]
            mass = weight / 9.81 * np.eye(3) + (directions.T * rotors) @ directions
            pull = -directions.T @ force - [0, 0, weight] - .004 * speed
            if line_drag is not None:
                # Viscous drag per winch in 1/s, opposing its line velocity in m/s.
                pull -= directions.T @ (line_drag * rotors * (directions @ speed) * .001)
            speed = speed + np.linalg.solve(mass, pull) * 1000 * step
            at = at + speed * step
            lifted |= at[2] > 50
            if at[2] < 0:
                if lifted and impact is None:
                    impact = -speed[2]  # First contact after lift, before the bed arrests motion.
                at[2] = 0
                speed[:] = 0
    raise AssertionError('Homing went on forever')


@pytest.mark.parametrize('lower, upper', [(180., 10.), (120., 0.), (80., 200.)])
def test_unequal_winch_drag_does_not_drive_the_nozzle_into_the_bed(core, lower, upper):
    table = machine(5)
    table[:4, :2] = [[1900, 0], [0, 1900], [-1900, 0], [0, -1900]]
    table[:4, [4, 8, 9]] = [94, .22, 16]
    table[4, [4, 8, 9]] = [47, .89, 10]
    result = home(core, table, weight=.8, low=10., high=40., reach=230.,
                  line_drag=np.array([lower] * 4 + [upper]))
    assert result.status == DONE and result.touched
    # The target is 50 mm/s. Allow for the 20 ms encoder sampling interval.
    assert result.impact_mm_s is not None and 0 < result.impact_mm_s < 75


@pytest.mark.parametrize('lines', range(4, 9))
def test_the_nozzle_is_found_with_any_supported_number_of_lines(core, lines):
    result = home(core, machine(lines))
    assert result.status == DONE, core.error
    assert result.off_mm < .5


@pytest.mark.parametrize('late', [lambda call: 3 if call % 7 == 0 else 1, lambda call: 5 if call % 20 == 0 else 1, lambda call: 1 + call % 2])
def test_some_ticks_may_come_late(core, late):
    result = home(core, machine(5), late)
    assert result.status == DONE, core.error
    assert result.off_mm < .5


# Line wound in layers pays out less per turn the more of it is out: b = -Q (a/R)^2 / 4 with a = 2 pi R,
# and the simulator's layered presets use Q = 2/pi. The search has to know how many turns from the
# origin it started, or every millimetre it counts after that comes out slightly wrong.
LAYERED = -2 * math.pi


@pytest.mark.parametrize('at', [(130., -90., 0.), (500., 300., 0.), (-700., 400., 0.)])
def test_spools_with_rope_in_layers_are_followed_from_far_away(core, at):
    table = machine(5)
    table[:, 5] = LAYERED
    result = home(core, table, at=at)
    assert result.status == DONE, core.error
    assert result.off_mm < .01


@pytest.mark.parametrize('b', [0., 1e-9, -1e-9, LAYERED, -LAYERED])
def test_turns_from_the_origin_undo_the_payout(b):
    for mm in np.linspace(-2000., 2000., 81):
        t = firmware_turns_from_origin(MM_PER_TURN, b, mm)
        if MM_PER_TURN ** 2 + 4 * b * mm >= 0:
            assert MM_PER_TURN * t + b * t * t == pytest.approx(mm, rel=1e-5, abs=1e-4)
        else:  # more than the spool holds: it gives what it has
            assert t == pytest.approx(-MM_PER_TURN / (2 * b), rel=1e-6)
    assert firmware_turns_from_origin(MM_PER_TURN, b, 0.) == 0.


def test_the_result_belongs_to_the_newest_reading(core):
    """The motors will be held where they were last seen, so that is what the position must be for"""
    last = home(core, machine(4)).calls - 1
    on_time = home(core, machine(4), nudge_at=last)
    late = home(core, machine(4), late=lambda call: 5 if call == last else 1, nudge_at=last)
    assert on_time.status == late.status == DONE
    assert on_time.off_mm > 1
    assert late.found == pytest.approx(on_time.found, abs=.01)


def test_motors_are_not_left_pulling_unwatched_for_long(core):
    assert home(core, machine(4), late=lambda call: 6 if call == 50 else 1).status == FAILED
    assert core.error == TOO_LATE


def test_encoder_readings_that_are_no_numbers_stop_the_search(core):
    table = machine(4)
    start(core, table)
    turns = np.zeros(len(table), np.float32)
    assert [core.tick(turns).status for _ in range(30)] == [RUNNING] * 30
    turns[2] = np.nan
    assert core.tick(turns).status == FAILED
    assert core.error == NO_FIT


@pytest.mark.parametrize('column', range(10))
@pytest.mark.parametrize('value', [np.nan, np.inf, -np.inf])
def test_lines_must_be_described_by_real_numbers(core, column, value):
    table = machine(5)
    table[3, column] = value
    assert start(core, table) == BAD_CONFIG


@pytest.mark.parametrize('column', [3, 4, 8])
def test_lengths_turns_and_rotors_must_be_more_than_nothing(core, column):
    table = machine(4)
    table[1, column] = 0
    assert start(core, table) == BAD_CONFIG


def test_settings_that_make_no_sense_are_refused(core):
    table = machine(4)
    assert start(core, table) == 0
    for wrong in ({'weight': 0}, {'weight': math.nan}, {'low': 0}, {'low': 100}, {'high': math.inf}, {'reach': 0}, {'reach': math.nan}):
        assert start(core, table, **wrong) == BAD_CONFIG, wrong
    assert start(core, table[:3]) == BAD_CONFIG
    assert start(core, np.vstack([machine(8), table[:1]])) == BAD_CONFIG
    flat = table.copy()
    flat[:, 1] = 0  # every anchor in the plane of the nozzle: nothing holds it sideways
    assert start(core, flat) == BAD_CONFIG
