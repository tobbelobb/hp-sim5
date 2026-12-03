import sys
from pathlib import Path

import pytest

from scripts.build_test_artifacts import RRF_BINARY, build

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / 'src/python'))
sys.path.insert(0, str(root / 'public/usd_scenes'))


@pytest.fixture(scope="session")
def firmware_simulator():
    build("rrf")
    return RRF_BINARY
