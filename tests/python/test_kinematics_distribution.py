"""Portable, staged and independently distributed builds of hp_kinematics."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

from hp_kinematics import export

ROOT = Path(__file__).resolve().parents[2]
LIBRARY = ROOT / "hp_kinematics"


def test_library_builds_without_checkout(tmp_path):
    for directory in ("include", "tests", "calibration"):
        shutil.copytree(LIBRARY / directory, tmp_path / directory)
    shutil.copyfile(LIBRARY / "Makefile", tmp_path / "Makefile")
    subprocess.run(["make", "check"], cwd=tmp_path, check=True)


@pytest.mark.parametrize("target", export.DESTINATIONS)
def test_distributions_match_and_compile(target, tmp_path):
    assert export.export(target, root=ROOT)
    subprocess.run([sys.executable, LIBRARY / "export.py", target, "--stage", tmp_path], check=True)
    stage = tmp_path / target
    assert {p.name for p in tmp_path.iterdir()} == {target}
    receipt = json.loads((stage / "hp_kinematics.json").read_text())
    assert receipt["version"] == (LIBRARY / "VERSION").read_text().strip()
    assert len(receipt["sha256"]) >= 7
    flags = (["c++", "-x", "c++", "-std=c++17", "-fno-rtti", "-fno-exceptions", "-DHP_TEST_RRF"]
             if target == "rrf" else ["cc", "-std=c99", "-DHP_TEST_KLIPPER"])
    binary = tmp_path / "probe"
    for include in (stage, ROOT / export.DESTINATIONS[target]):
        subprocess.run([*flags, "-Wall", "-Wextra", "-Werror", "-I", include, LIBRARY / "tests/portable.c",
                        "-lm", "-o", binary], check=True)
        subprocess.run([binary], check=True)


def test_check_reports_all_drift_without_mutation_and_export_is_scoped(tmp_path, capsys):
    target = tmp_path / export.DESTINATIONS["klipper"]
    with pytest.raises(FileNotFoundError, match="Initialize"):
        export.export("klipper", root=tmp_path, write=True)
    target.mkdir(parents=True)
    adapter = target / "kin_winch.c"
    adapter.write_text("local adapter")
    assert export.export("klipper", root=tmp_path, write=True)
    assert export.export("klipper", root=tmp_path)
    (target / "spool_history.h").unlink()
    line = target / "line_transforms.h"
    line.write_text("stale")
    assert not export.export("klipper", root=tmp_path)
    errors = capsys.readouterr().err
    assert "spool_history.h" in errors and "line_transforms.h" in errors
    assert line.read_text() == "stale" and not (target / "spool_history.h").exists()
    assert export.export("klipper", root=tmp_path, write=True)
    assert export.export("klipper", root=tmp_path)
    assert adapter.read_text() == "local adapter"
    line.unlink()
    line.symlink_to(adapter)
    with pytest.raises(ValueError, match="symlink"):
        export.export("klipper", root=tmp_path, write=True)
    assert adapter.read_text() == "local adapter"


def test_rrf_host_stage_is_complete_and_clears_on_next_build(tmp_path):
    export.export("rrf", root=ROOT, stage=tmp_path)
    dest = tmp_path / "host"
    source = ROOT / export.DESTINATIONS["rrf"]
    expected = export.headers("rrf")
    for name in expected:
        (tmp_path / "rrf" / name).write_text("// candidate\n")
    cmake = shutil.which("cmake") or Path(sys.executable).with_name("cmake")
    command = [cmake, f"-DSOURCE_DIR={source}", f"-DDEST_DIR={dest}", "-P", ROOT / "RRF/copy_kinematics.cmake"]
    env = os.environ.copy()
    env["HP_KINEMATICS_STAGE"] = str(tmp_path)
    subprocess.run(command, env=env, check=True)
    assert {p.name: p.read_bytes() for p in dest.iterdir()} == dict.fromkeys(expected, b"// candidate\n")
    del env["HP_KINEMATICS_STAGE"]
    subprocess.run(command, env=env, check=True)
    assert {p.name: p.read_bytes() for p in dest.iterdir()} == expected
