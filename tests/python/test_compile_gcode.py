import shutil
from pathlib import Path

import pytest

from scripts import compile_gcode

ROOT = Path(__file__).resolve().parents[2]
SQUARES = ROOT / 'public/gcode/draw_squares.gcode'


def gcode_file(tmp_path, name='part.gcode'):
    path = tmp_path / name
    shutil.copyfile(SQUARES, path)
    return path


@pytest.mark.parametrize('firmware,output', [
    ('rrf', 'part.gcode'),
    ('rrf', 'part.serial'),
    ('rrf', 'part.txt'),
    ('klipper', 'part.can'),
])
def test_output_must_be_a_new_file_with_the_firmware_extension(tmp_path, firmware, output):
    gcode = gcode_file(tmp_path)
    before = gcode.read_bytes()
    with pytest.raises(SystemExit) as error:
        compile_gcode.main([str(gcode), '--firmware', firmware, '-o', str(tmp_path / output)])
    assert error.value.code == 2
    assert gcode.read_bytes() == before


def test_input_with_the_output_extension_is_not_overwritten(tmp_path):
    gcode = gcode_file(tmp_path, 'part.can')
    before = gcode.read_bytes()
    with pytest.raises(SystemExit):
        compile_gcode.main([str(gcode), '--firmware', 'rrf'])
    (tmp_path / 'link.can').symlink_to(gcode)
    with pytest.raises(SystemExit):
        compile_gcode.main([str(gcode), '--firmware', 'rrf', '-o', str(tmp_path / 'link.can')])
    assert gcode.read_bytes() == before


@pytest.mark.parametrize('firmware', ['rrf', 'klipper'])
def test_compiles_gcode_from_anywhere_with_each_firmware(tmp_path, firmware):
    problem = compile_gcode.missing_prerequisite(firmware)
    if problem:
        pytest.skip(problem)
    gcode = gcode_file(tmp_path, 'my print.gcode')
    before = gcode.read_bytes()
    assert compile_gcode.main([str(gcode), '--machine', 'hp4', '--firmware', firmware]) == 0
    output = gcode.with_suffix(compile_gcode.SUFFIX[firmware])
    assert output.stat().st_size > 0
    assert gcode.read_bytes() == before


def test_rrf_output_without_motor_commands_is_an_error(tmp_path):
    problem = compile_gcode.missing_prerequisite('rrf')
    if problem:
        pytest.skip(problem)
    gcode = tmp_path / 'unhomed.gcode'
    gcode.write_text('G90\nG1 X100 Y0 Z0 F3000\nG1 X100 Y100\nG1 X0 Y0\n')
    assert compile_gcode.main([str(gcode), '--firmware', 'rrf']) == 1
    assert not gcode.with_suffix('.can').exists()
