"""Run the signed payout reference vectors with each implementation's native precision."""
import csv
import math
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
HEADERS = [
    ('RRF/ReprapFirmware/src/Movement/Kinematics', 'c++'),
    ('klipper/klippy/chelper', 'cc'),
    ('flex-compensation-dev/hangprinter-flex-compensation', 'c++'),
]


@pytest.mark.parametrize('directory,compiler', HEADERS)
def test_relative_payout_reference_cases(directory, compiler, tmp_path):
    source = tmp_path / ('probe.c' if compiler == 'cc' else 'probe.cpp')
    source.write_text(r'''
#include <stdio.h>
#include "line_transforms.h"

int main(void) {
    double length, home, preload, force, rate, reeving, lines, strain, sink;
    while (scanf("%lf%lf%lf%lf%lf%lf%lf%lf%lf", &length, &home, &preload,
                 &force, &rate, &reeving, &lines, &strain, &sink) == 9) {
        hp_line_scalar elastic = preload - hp_span_extension(force, rate, reeving, lines);
        hp_line_scalar rest = hp_relative_payout(length, home, elastic);
        hp_line_scalar storage = hp_storage_correction(rest, strain, sink);
        printf("%.12g %.12g %.12g\n", (double)elastic, (double)storage,
               (double)hp_relative_payout(length, home, elastic + storage));
    }
    return 0;
}
''')
    executable = tmp_path / 'probe'
    subprocess.run([compiler, '-I', ROOT / directory, source, '-o', executable], check=True)
    with (ROOT / 'tests/fixtures/kinematics/relative_payout.csv').open() as stream:
        for name, *values in list(csv.reader(stream))[1:]:
            result = subprocess.run([executable], input=' '.join(values[:-3]),
                                    text=True, capture_output=True, check=True)
            assert list(map(float, result.stdout.split())) == pytest.approx(
                list(map(float, values[-3:])), abs=1e-5), name


@pytest.mark.parametrize('directory,compiler', HEADERS)
def test_fixed_sheave_state_strands_and_inverse(directory, compiler, tmp_path):
    source = tmp_path / ('route.c' if compiler == 'cc' else 'route.cpp')
    source.write_text(r'''
#include <stdio.h>
#include "sheave_route.h"
int main(void) {
    double t, pull;
    int carrying, count;
    while (scanf("%lf%lf%d%d", &t, &pull, &carrying, &count) == 4) {
        hp_sheave_contact wheels[4];
        if (count < 1 || count > 4) return 1;
        for (int i = 0; i < count; ++i)
            if (scanf("%lf%lf%d", &wheels[i].requested_drop, &wheels[i].grip_ratio,
                      &wheels[i].carrying_after) != 3) return 2;
        printf("%.15g %.15g", hp_proximal_tension(pull, carrying, wheels, count),
               hp_rope_pull(t, carrying, wheels, count));
        for (int i = 0; i < count; ++i) {
            t = hp_distal_tension(t, wheels[i]);
            printf(" %.15g", t);
        }
        puts("");
    }
}
''')
    executable = tmp_path / 'route'
    subprocess.run([compiler, '-I', ROOT / directory, source, '-o', executable], check=True)
    with (ROOT / 'tests/fixtures/kinematics/sheave_transmission.csv').open() as stream:
        for case in csv.DictReader(stream):
            delta = 1000 * float(case['torque_nm']) / (float(case['bare_radius_mm']) + float(case['half_width_mm']))
            contacts = zip((delta * float(f) for f in case['signed_fractions'].split()),
                           case['grip_ratios'].split(), case['carrying_after'].split(), strict=True)
            row = [case['proximal_n'], case['rope_pull_n'], case['carrying_before'], len(case['distal_n'].split()),
                   *(v for contact in contacts for v in contact)]
            result = subprocess.run([executable], input=' '.join(map(str, row)), text=True,
                                    capture_output=True, check=True)
            expected = [case['proximal_n'], case['rope_pull_n'], *case['distal_n'].split()]
            assert list(map(float, result.stdout.split())) == pytest.approx(list(map(float, expected)), abs=1e-10), case

    # Traction caps both enormous drops. The sum of requested magnitudes
    # overflows double, but the only carrying tension is proximal / 4.
    for scale in (1e-250, 1., 1e250):
        row = f'{4 * scale} {scale} 0 2 1.7e308 2 0 1.7e308 2 1'
        result = subprocess.run([executable], input=row, text=True, capture_output=True, check=True)
        assert list(map(float, result.stdout.split())) == pytest.approx(
            [4 * scale, scale, 2 * scale, scale], rel=1e-12, abs=0.)

    # A finite target with no representable proximal solution must fail.
    result = subprocess.run([executable], input='0 1.7e308 0 1 1.7e308 2 1',
                            text=True, capture_output=True, check=True)
    assert math.isnan(float(result.stdout.split()[0]))
