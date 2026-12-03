"""Run the signed payout reference vectors with each implementation's native precision."""
import csv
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
