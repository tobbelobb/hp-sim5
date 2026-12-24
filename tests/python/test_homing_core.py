"""The homing search of both firmwares (hangprinter_homing.h) alone, on a rigid toy machine.

test_homing.py runs it on real firmware and a real simulation. This covers what those machines do
not have: other numbers of lines, a firmware that is held up, and configurations that make no sense.
"""
import ctypes
import math
import subprocess
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

HEADER = Path(__file__).resolve().parents[2] / 'forward-transform-dev/hangprinter-forward-transform'
RUNNING, DONE, FAILED = range(3)
BAD_CONFIG, NO_FIT, TOO_LATE = 1, 5, 7
WEIGHT_N, MM_PER_TURN, ROTOR_KG = 10., 190., .06
PROBE = '''
#include "hangprinter_homing.h"
static struct hph_config c;
static struct hph_state h;
int start(int n, const float line[][10], float weight, float lo, float hi, float reach)
{
    memset(&c, 0, sizeof(c));
    c.n = n; c.weight_N = weight; c.min_force = lo; c.max_force = hi; c.reach = reach;
    for (int i = 0; i < n && i < HPH_MAX_LINES; ++i) {
        memcpy(c.anchor[i], line[i], 3 * sizeof(float));
        c.origin_length[i] = line[i][3]; c.mm_per_turn[i] = line[i][4]; c.mm_per_turn2[i] = line[i][5];
        c.stretch0[i] = line[i][6]; c.stretch1[i] = line[i][7]; c.rotor_kg[i] = line[i][8]; c.hold_force[i] = line[i][9];
    }
    hph_start(&h, &c);
    return h.error;
}
int tick(const float turns[], unsigned passed, float force[], float pos[])
{
    const int status = hph_tick(&h, turns, passed);
    memcpy(force, h.force, sizeof(h.force));
    memcpy(pos, h.pos, sizeof(h.pos));
    return status;
}
int error(void) { return h.error; }
float turns_from_origin(float a, float b, float mm)
{
    struct hph_config k = { .n = 1 };
    k.mm_per_turn[0] = a; k.mm_per_turn2[0] = b;
    return hph_turns_from_origin(&k, 0, mm);
}
'''


@pytest.fixture(scope='module')
def core(tmp_path_factory):
    directory = tmp_path_factory.mktemp('homing-core')
    (directory / 'probe.c').write_text(PROBE)
    subprocess.run(['cc', '-std=c99', '-O2', '-Wall', '-Wextra', '-Wno-unused-function', '-Werror', '-shared', '-fPIC',
                    '-I', str(HEADER), str(directory / 'probe.c'), '-o', str(directory / 'probe.so'), '-lm'], check=True)
    library = ctypes.CDLL(str(directory / 'probe.so'))
    floats = np.ctypeslib.ndpointer(dtype=np.float32, flags='C_CONTIGUOUS')
    library.start.argtypes = [ctypes.c_int, floats, *[ctypes.c_float] * 4]
    library.tick.argtypes = [floats, ctypes.c_uint, floats, floats]
    library.turns_from_origin.argtypes = [ctypes.c_float] * 3
    library.turns_from_origin.restype = ctypes.c_float
    return library


def machine(lines):
    """A ring of low anchors and one above. Per line, the numbers that start() above takes."""
    angles = np.arange(lines - 1) * 2 * math.pi / (lines - 1) + .3
    anchors = np.vstack([np.c_[1900 * np.cos(angles), 1900 * np.sin(angles), np.full(lines - 1, -280.)], [0, 0, 1900]])
    return np.c_[anchors, np.linalg.norm(anchors, axis=1), np.tile([MM_PER_TURN, 0, 0, 0, ROTOR_KG, 5], (lines, 1))].astype(np.float32)


def start(core, table, weight=WEIGHT_N, low=3., high=100., reach=200.):
    return core.start(len(table), table, weight, low, high, reach)


def turns_from_origin(table, length):
    """Rigid lines on spools that pay out mm = a t + b t^2 in motor turns t from the origin"""
    a, b, paid_out = table[:, 4].astype(float), table[:, 5].astype(float), length - table[:, 3]
    return 2 * paid_out / (a + np.sqrt(a * a + 4 * b * paid_out))


def home(core, table, late=lambda call: 1, nudge_at=None, at=(130., -90., 0.)):
    """Rigid lines, so the motors turn with the nozzle. late() says how many ticks have passed at each call.
    At the call nudge_at, one motor turns a little more than the nozzle moved."""
    assert start(core, table) == 0
    anchors, step = table[:, :3].astype(float), .001
    at, speed = np.array(at), np.zeros(3)
    first = turns_from_origin(table, np.linalg.norm(at - anchors, axis=1))
    force, found = np.zeros(8, np.float32), np.zeros(3, np.float32)
    for call in range(2000):
        turns = (turns_from_origin(table, np.linalg.norm(at - anchors, axis=1)) - first).astype(np.float32)
        if call == nudge_at:
            turns[1] += .05
        status = core.tick(turns, late(call), force, found)
        if status != RUNNING:
            return SimpleNamespace(status=status, off_mm=np.linalg.norm(found - at), found=found, calls=call + 1)
        for _ in range(20 * late(call + 1)):
            directions = (at - anchors) / np.linalg.norm(at - anchors, axis=1)[:, None]
            mass = WEIGHT_N / 9.81 * np.eye(3) + ROTOR_KG * directions.T @ directions
            pull = -directions.T @ force[:len(table)] - [0, 0, WEIGHT_N] - .004 * speed
            speed = speed + np.linalg.solve(mass, pull) * 1000 * step
            at = at + speed * step
            if at[2] < 0:
                at[2] = 0
                speed[:] = 0
    raise AssertionError('Homing went on forever')


@pytest.mark.parametrize('lines', range(4, 9))
def test_the_nozzle_is_found_with_any_supported_number_of_lines(core, lines):
    result = home(core, machine(lines))
    assert result.status == DONE, core.error()
    assert result.off_mm < .5


@pytest.mark.parametrize('late', [lambda call: 3 if call % 7 == 0 else 1, lambda call: 5 if call % 20 == 0 else 1, lambda call: 1 + call % 2])
def test_some_ticks_may_come_late(core, late):
    result = home(core, machine(5), late)
    assert result.status == DONE, core.error()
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
    assert result.status == DONE, core.error()
    assert result.off_mm < .01


@pytest.mark.parametrize('b', [0., 1e-9, -1e-9, LAYERED, -LAYERED])
def test_turns_from_the_origin_undo_the_payout(core, b):
    for mm in np.linspace(-2000., 2000., 81):
        t = core.turns_from_origin(MM_PER_TURN, b, mm)
        if MM_PER_TURN ** 2 + 4 * b * mm >= 0:
            assert MM_PER_TURN * t + b * t * t == pytest.approx(mm, rel=1e-5, abs=1e-4)
        else:  # more than the spool holds: it gives what it has
            assert t == pytest.approx(-MM_PER_TURN / (2 * b), rel=1e-6)
    assert core.turns_from_origin(MM_PER_TURN, b, 0.) == 0.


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
    assert core.error() == TOO_LATE


def test_encoder_readings_that_are_no_numbers_stop_the_search(core):
    table = machine(4)
    start(core, table)
    force, found = np.zeros(8, np.float32), np.zeros(3, np.float32)
    turns = np.zeros(8, np.float32)
    assert [core.tick(turns, 1, force, found) for _ in range(30)] == [RUNNING] * 30
    turns[2] = np.nan
    assert core.tick(turns, 1, force, found) == FAILED
    assert core.error() == NO_FIT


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
