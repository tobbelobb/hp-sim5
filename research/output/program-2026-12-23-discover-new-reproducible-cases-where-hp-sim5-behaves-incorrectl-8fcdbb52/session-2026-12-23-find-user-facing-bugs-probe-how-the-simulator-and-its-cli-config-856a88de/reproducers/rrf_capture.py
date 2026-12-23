"""Run G-code through the host RRF exactly as scripts/compile_gcode.py:compile_rrf does,
but keep the CAN CSV so per-driver step totals can be read. Helper for the reproducers."""
import shutil
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[5]
RRF_SIMULATOR = ROOT / 'RRF/build/rrf_simulator'


def capture(gcode_text, rrf_config='RRF/run/vsd/sys/config_hp4.g', preheat=False):
    """Return (csv_text, stdout+stderr, returncode)."""
    with tempfile.TemporaryDirectory(prefix='repro-rrf-') as temporary:
        work = Path(temporary)
        shutil.copytree(ROOT / 'RRF/run/vsd/sys', work / 'sys')
        if preheat:
            with (work / 'sys' / Path(rrf_config).name).open('a') as config:
                config.write('\nM109 S200\n')
        (work / 'gcodes').mkdir()
        (work / 'gcodes/job.gcode').write_text(gcode_text)
        csv = work / 'job.csv'
        proc = subprocess.run([str(RRF_SIMULATOR), '--vsd', str(work), '--gcode', 'gcodes/job.gcode',
                               '-c', 'sys/' + Path(rrf_config).name, '--can-log', str(csv)],
                              cwd=ROOT, capture_output=True, text=True)
        return (csv.read_text() if csv.exists() else ''), proc.stdout + proc.stderr, proc.returncode


def step_totals(csv_text):
    """Sum signed steps per CAN address/driver (extruder values are fractional strings)."""
    totals = defaultdict(float)
    for line in csv_text.splitlines():
        fields = line.split(',')
        if len(fields) < 7 or not fields[0].isdigit():
            continue
        address = int(fields[1])
        profile_start = max(7, len(fields) - 2)
        for driver, value in enumerate(fields[6:profile_start]):
            if value.strip():
                totals[(address, driver)] += float(value)
    return dict(totals)


def can_step_totals(can_bytes):
    """Decode a compact .can file (format written by RRF/csv2can.py) into per-driver step sums."""
    import struct
    fields = (('Q', 8), ('i', 4), ('i', 4), ('i', 4), ('f', 4), ('f', 4))
    value_formats = {0: ('b', 1), 1: ('h', 2), 2: ('i', 4), 3: ('f', 4)}
    totals = defaultdict(float)
    pos = 0
    while pos < len(can_bytes):
        mask, count = struct.unpack_from('<BB', can_bytes, pos)
        pos += 2
        for bit, (fmt, size) in enumerate(fields):
            if mask & (1 << bit):
                pos += size
        extended = bool(mask & 0x40)
        for _ in range(count):
            if extended:
                (header,) = struct.unpack_from('<H', can_bytes, pos)
                pos += 2
                address, driver, value_type = header & 0x7F, (header >> 7) & 0x7, (header >> 10) & 0x3
            else:
                header = can_bytes[pos]
                pos += 1
                address, driver, value_type = header & 0x3F, 0, header >> 6
            fmt, size = value_formats[value_type]
            (value,) = struct.unpack_from('<' + fmt, can_bytes, pos)
            pos += size
            totals[(address, driver)] += value
    return dict(totals)
