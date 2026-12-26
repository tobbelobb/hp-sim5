"""Run the host adapters against current headers without editing either firmware."""
import os
from pathlib import Path
import shutil
import sys
import tempfile

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from hp_kinematics import export
from scripts.build_test_artifacts import build


def main():
    os.chdir(ROOT)
    # This invocation must build from the staged source, even inside a batch.
    os.environ.pop("HP_SIM5_BATCH_BUILD_DIR", None)
    os.environ.pop("HP_SIM5_RRF_BINARY", None)
    with tempfile.TemporaryDirectory(prefix="hp-kinematics-") as work:
        stage = Path(work)
        for target in export.DESTINATIONS:
            export.export(target, root=ROOT, stage=stage)
        # Quoted includes in kin_winch.c search the source directory first.
        # Stage a fresh chelper package so neither they nor a cached .so can
        # bypass the candidate headers.
        helper = stage / "chelper"
        helper.mkdir()
        for source in (ROOT / export.DESTINATIONS["klipper"]).iterdir():
            if source.suffix in {".c", ".h", ".py"}:
                shutil.copyfile(source, helper / source.name)
        for header in (stage / "klipper").glob("*.h"):
            shutil.copyfile(header, helper / header.name)
        sys.path.insert(0, str(stage))
        import chelper
        chelper.get_ffi()

        os.environ["HP_KINEMATICS_STAGE"] = str(stage)
        try:
            return pytest.main([
                "-q", "-o", "addopts=", "tests/python/test_swivel_pulleys.py",
                "tests/python/test_rrf_spool_history.py", "tests/python/test_rrf_sheave_numeric.py",
                "tests/python/test_kinematics_contract.py",
                "tests/python/test_comparison_ranges.py",
            ])
        finally:
            os.environ.pop("HP_KINEMATICS_STAGE")
            build("rrf")


if __name__ == "__main__":
    sys.exit(main())
