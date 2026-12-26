import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

import machines
from scripts import compile_gcode

ROOT = Path(__file__).resolve().parents[2]
SQUARES = ROOT / 'public/gcode/draw_squares.gcode'


def gcode_file(tmp_path, name='part.gcode'):
    path = tmp_path / name
    shutil.copyfile(SQUARES, path)
    return path


def require(request, firmware):
    """Build or find what the compiler needs. CI must have it, so a gap there is a failure."""
    if firmware == 'rrf':
        request.getfixturevalue('firmware_simulator')
        return
    problem = compile_gcode.missing_prerequisite(firmware)
    if not problem and not shutil.which('node'):
        problem = 'Playback needs Node'
    if problem:
        (pytest.fail if os.environ.get('CI') else pytest.skip)(problem)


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
def test_compiles_gcode_from_anywhere_with_each_firmware(tmp_path, firmware, request):
    require(request, firmware)
    gcode = gcode_file(tmp_path, 'my print.gcode')
    before = gcode.read_bytes()
    assert compile_gcode.main([str(gcode), '--machine', 'hp4', '--firmware', firmware]) == 0
    output = gcode.with_suffix(compile_gcode.SUFFIX[firmware])
    assert output.stat().st_size > 0
    assert gcode.read_bytes() == before


@pytest.mark.parametrize('heating', ['', 'M109 S210\n'])
def test_rrf_keeps_extrusion_whether_or_not_the_job_heats_the_tool(tmp_path, firmware_simulator, heating):
    # RRF skips cold extrusion with a rate-limited warning, so a job that
    # leaves heating to the printer would otherwise compile to no filament.
    job = tmp_path / 'job.gcode'
    job.write_text(f'{heating}G28\nG90\nM83\nG1 X10 Y0 E2 F1200\nG1 X10 Y10 E2\n')
    assert compile_gcode.main([str(job), '--machine', 'hp4']) == 0
    schedule = tmp_path / 'schedule.json'
    subprocess.run(['node', 'scripts/headless_commands.mjs', str(job.with_suffix('.can')), str(schedule),
                    '0.002', str(ROOT / machines.machine('hp4')['rrf_config'])], cwd=ROOT, check=True)
    extruded = sum(move.get('E', 0) for entry in json.loads(schedule.read_text())
                   for move in entry.get('commands', [entry]))
    assert extruded == pytest.approx(4.0, abs=0.01)


def app_start_up_machine():
    """Read hp-sim-3d's default scene and Line Layering state from the app sources."""
    app = ROOT / 'hp-sim-3d'
    key_name = re.search(r'defaultSourceKey:\s*(\w+)', (app / 'app/appBootstrap.js').read_text()).group(1)
    source_key = re.search(rf"export const {key_name} = '([^']+)'",
                           (app / 'app/machineCatalog.js').read_text()).group(1)
    toggle = re.search(r'<input id="lineLayeringToggle"[^>]*>', (app / 'index.html').read_text()).group(0)
    layering = re.search(r'\bchecked\b', toggle) is not None
    # The app state falls back to this when the checkbox is absent.
    fallback = re.search(r'lineLayeringEnabled = (true|false)', (app / 'app/appState.js').read_text()).group(1)
    assert (fallback == 'true') == layering
    scene = f'public/usd_scenes/{source_key}'
    return next(entry for entry in machines.CATALOG['machines']
                if entry['scene'] == scene and entry['line_layering'] == layering)


def test_default_machine_is_the_app_start_up_machine(tmp_path, monkeypatch, capsys):
    # A print file made for another machine moves the start-up app's
    # effector too far: 150 mm for a 100 mm move when only Line Layering differs.
    expected = app_start_up_machine()
    assert machines.machine(compile_gcode.DEFAULT_MACHINE) is expected
    used = []

    def fake_compile_rrf(gcode, rrf_config, target):
        used.append(rrf_config)
        target.write_bytes(b'packets')

    monkeypatch.setattr(compile_gcode, 'missing_prerequisite', lambda firmware: None)
    monkeypatch.setattr(compile_gcode, 'compile_rrf', fake_compile_rrf)
    assert compile_gcode.main([str(gcode_file(tmp_path))]) == 0
    assert used == [expected['rrf_config']]
    assert f'Line Layering {"on" if expected["line_layering"] else "off"}' in capsys.readouterr().out


def test_rrf_output_without_motor_commands_is_an_error(tmp_path, firmware_simulator):
    gcode = tmp_path / 'unhomed.gcode'
    gcode.write_text('G90\nG1 X100 Y0 Z0 F3000\nG1 X100 Y100\nG1 X0 Y0\n')
    assert compile_gcode.main([str(gcode), '--firmware', 'rrf']) == 1
    assert not gcode.with_suffix('.can').exists()


@pytest.mark.parametrize('code', [
    '; a valid job with no motion',
    'G28\nG1 X10 F600\nM400\nG1 X1000000',
])
def test_rrf_failed_conversion_preserves_previous_output(tmp_path, firmware_simulator, code):
    source = tmp_path / 'job.gcode'
    target = source.with_suffix('.can')
    source.write_text('G28\nG1 X10 F600')
    assert compile_gcode.main([str(source)]) == 0
    before = target.read_bytes()
    assert before
    source.write_text(code)
    assert compile_gcode.main([str(source)]) == 1
    assert target.read_bytes() == before


def test_rrf_interrupted_output_copy_preserves_previous_job(tmp_path, firmware_simulator, monkeypatch):
    source = tmp_path / 'job.gcode'
    target = tmp_path / 'job.can'
    source.write_text('G28\nG1 X10 F600')
    target.write_bytes(b'previous job')
    copyfile = shutil.copyfile

    def interrupted_copy(src, dst, **kwargs):
        if Path(src).suffix == '.can':
            Path(dst).write_bytes(b'partial')
            raise OSError('injected write failure')
        return copyfile(src, dst, **kwargs)

    monkeypatch.setattr(shutil, 'copyfile', interrupted_copy)
    assert compile_gcode.main([str(source)]) == 1
    assert target.read_bytes() == b'previous job'
    assert set(tmp_path.iterdir()) == {source, target}


@pytest.mark.parametrize('motion,seconds', [
    ('G4 P95000', 95),
    ('G4 P200000', 200),
    ('G1 X190 F120', 95),  # Only the extruder waits for the entire travel.
])
def test_klipper_preserves_long_idle_before_extrusion(tmp_path, motion, seconds, request):
    require(request, 'klipper')
    job = tmp_path / 'idle.gcode'
    job.write_text(f'M109 S200\nM83\nG28\nG1 Z50 F6000\nG1 E1 F600\n{motion}\nG1 Y100 F3000 E20\n')
    assert compile_gcode.main([str(job), '--machine', 'hp4', '--firmware', 'klipper']) == 0
    schedule = tmp_path / 'schedule.json'
    subprocess.run(['node', 'scripts/headless_commands.mjs', str(job.with_suffix('.serial')),
                    str(schedule), '0.002'], cwd=ROOT, check=True)
    tick = 0
    extrusion = []
    for entry in json.loads(schedule.read_text()):
        if any(move.get('E', 0) > 0 for move in entry.get('commands', [entry])):
            extrusion.append(tick * 0.002)
        tick += entry['steps'] if entry['type'] == 'Idle' else 1
    assert tick * 0.002 == pytest.approx(seconds + 3, abs=0.3)
    assert max(b - a for a, b in zip(extrusion, extrusion[1:])) == pytest.approx(seconds, abs=0.2)


@pytest.mark.parametrize('before,change', [
    ('', 'M666 F0'),
    ('M666 F0', 'M666 F1'),
    ('G1 Z50 F6000', 'WINCH_RESET_SPOOL_HISTORY'),
])
def test_klipper_winch_change_preserves_motor_angles(tmp_path, before, change, request):
    require(request, 'klipper')

    def final_angles(name, barrier):
        job = tmp_path / f'{name}.gcode'
        job.write_text(f'G28\n{before}\nG1 X100 F3000\n{barrier}\n{change}\nG1 X25\n')
        assert compile_gcode.main([str(job), '--machine', 'hp4', '--firmware', 'klipper']) == 0
        schedule = job.with_suffix('.json')
        subprocess.run(['node', 'scripts/headless_commands.mjs', str(job.with_suffix('.serial')),
                        str(schedule)], cwd=ROOT, check=True)
        angles = {}
        for entry in json.loads(schedule.read_text()):
            for move in entry.get('commands', [entry]):
                angles.update({axis: move[axis] for axis in 'ABCD' if axis in move})
        assert set(angles) == set('ABCD')
        return angles

    # Re-enabling an already running motor forces Klipper to generate all
    # pending steps without changing the winch model or commanding a move.
    reference = final_angles('reference', 'SET_STEPPER_ENABLE STEPPER=stepper_a ENABLE=1')
    assert final_angles('ordinary', '') == pytest.approx(reference, abs=1e-9)


@pytest.mark.parametrize('command', ['G2', 'G3', 'M600'])
def test_klipper_reports_unregistered_commands(tmp_path, capfd, command, request, monkeypatch):
    # Exercise the fallback for a custom profile without Klipper's arc module.
    machine = machines.machine(compile_gcode.DEFAULT_MACHINE)
    config = tmp_path / 'no-arcs.cfg'
    config.write_text((ROOT / machine['klipper_config']).read_text().replace('[gcode_arcs]', ''))
    monkeypatch.setitem(machine, 'klipper_config', str(config))
    require(request, 'klipper')
    job = tmp_path / 'job.gcode'
    job.write_text(f'G28\nG1 X10 F600\n{command} X20 I5\n')
    target = job.with_suffix('.serial')
    target.write_bytes(b'previous')
    status = compile_gcode.main([str(job), '--firmware', 'klipper'])
    out, err = capfd.readouterr()
    if command == 'M600':
        assert status == 0
        assert 'Warning: Klipper skipped unknown command M600' in err
        assert target.read_bytes() != b'previous'
    else:
        assert status == 1
        assert f'Klipper rejected {command}' in err
        assert 'Wrote' not in out
        assert target.read_bytes() == b'previous'
