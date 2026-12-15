"""Exercise the host heater state through the same G-codes as a printer."""
import csv
import re
import subprocess

import pytest


@pytest.fixture
def run_job(tmp_path, firmware_simulator):
    (tmp_path / 'sys').mkdir()
    (tmp_path / 'sys/config.g').write_text("""\
G21
G90
M584 X40.0 Y41.0 Z42.0 E43.0 P3
M669 K0
M92 X80 Y80 Z400 E100
M201 X3000 Y3000 Z3000 E1000
M203 X18000 Y18000 Z18000 E1200
M566 X300 Y300 Z300 E120
M564 H0 S0
M950 H1 C"out1" T1
M563 P0 D0 H1 F0
T0
""")
    (tmp_path / 'gcodes').mkdir()

    def run(code, *, status=0):
        (tmp_path / 'gcodes/job.g').write_text(code)
        result = subprocess.run([
            firmware_simulator, '--vsd', tmp_path, '--gcode', 'gcodes/job.g', '--can-log', 'job.csv',
        ], capture_output=True, text=True, timeout=10)
        output = result.stdout + result.stderr
        assert result.returncode == status, output
        rows = csv.reader((tmp_path / 'job.csv').read_text().splitlines()[1:])
        extruder_steps = [float(row[6]) for row in rows if row[1] == '43']
        return output, extruder_steps

    return run


def test_tool_setpoints_standby_and_switch_off(run_job):
    output, _ = run_job("""\
M950 H1
M105
M104 S180
M105
G10 P0 S200 R150
M105
T-1
M105
T0
M109 S210
M116
M105
M104 S0
M105
""")
    assert 'Heater 1 uses pin out1 and sensor 1' in output
    assert re.findall(r'T0:(-?[\d.]+) /(-?[\d.]+)', output) == [
        ('25.0', '-273.1'), ('180.0', '180.0'), ('200.0', '200.0'),
        ('150.0', '150.0'), ('210.0', '210.0'), ('25.0', '0.0'),
    ]


def test_extrusion_and_retraction_use_current_temperature(run_job):
    output, steps = run_job("""\
M302
M83
G1 E1 F120
G1 E-1 F120
M400
M104 S100
G1 E3 F120
G1 E-2 F120
M400
M104 S180
G1 E4 F120
M400
M104 S0
G1 E8 F120
M400
M302 P1
G1 E16 F120
M400
""")
    assert 'min. extrusion temperature 160.0C, min. retraction temperature 90.0C' in output
    assert 'Tool 0 was not driven' in output
    assert steps == [-200, 400, 1600]


def test_bed_and_chamber_slots_preserve_all_heaters_and_setpoints(run_job):
    output, _ = run_job("""\
M950 H2 C"out2" T2
M950 H3 C"out3" T3
M950 H4 C"out4" T4
M140 H2:3 S60 R45
M141 H4 S80
M105
M144
M116
M140
M105
M144 S1
M105
M140 H-1
M140 H2:3
M105
""")
    assert 'Bed heaters for slot 0: 2 (45.0°C) 3 (45.0°C)' in output
    assert re.findall(r'B:([\d.]+) /([\d.]+) C:([\d.]+) /([\d.]+)', output) == [
        ('60.0', '60.0', '80.0', '80.0'),
        ('45.0', '45.0', '80.0', '80.0'),
        ('60.0', '60.0', '80.0', '80.0'),
        ('25.0', '0.0', '80.0', '80.0'),
    ]


@pytest.mark.parametrize('command, error', [
    ('M104 S230', 'Requested temperature out of range'),
    ('M104 S50', 'Requested temperature out of range'),
    ('M950 H1 C"nil"\nM143 H1', 'Heater 1 does not exist'),
    ('M140 S230', 'Requested temperature out of range for heater 2'),
])
def test_configured_limits_and_heater_removal(run_job, command, error):
    output, _ = run_job(f"""\
M143 H1 S220
M143 H1 P1 C1 S60
M143 H1
M104 S200
M105
M950 H2 C"out2" T2
M140 H2
M143 H2 S100
{command}
""", status=1)
    assert 'Heater 1 limits 60.0 to 220.0C' in output
    assert 'T0:200.0 /200.0' in output
    assert error in output


def test_unsupported_commands_report_warnings_and_fan_speed_is_observable(run_job):
    output, _ = run_job("""\
M929
M929 S1
M303 H1
M307 H1
M308 S1
M570 H1
M950 J2 C"io1"
M260 A10 B0
M106 P0 S0.5
M106 P0
""")
    assert 'Event logging is disabled' in output
    for cmd in (929, 303, 307, 308, 570, 950, 260):
        assert f'Warning: M{cmd}: Command is not supported' in output
    assert 'Fan 0 speed: 50.0%' in output
