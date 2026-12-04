import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from generate_physics_dashboard import load_registry


class PhysicsRegistryTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        (self.root / "physics").mkdir()
        for name in ("status", "evidence", "history"):
            shutil.copy(ROOT / "physics" / f"{name}.json", self.root / "physics")
        shutil.copy(ROOT / "PHYSICS_implementation_map.md", self.root)
        data = load_registry(ROOT)
        paths = {s["path"] for s in data["sources"]}
        for p in data["packages"]:
            paths.update([p["work_package"], *p["tests"]])
        paths.update(point["source"] for point in data["history"])
        for path in paths:
            (self.root / path).parent.mkdir(parents=True, exist_ok=True)
            (self.root / path).touch()

    def test_bad_package_reference(self):
        path = self.root / "physics/status.json"
        original = path.read_text()
        for field, invalid in (("exceptions", "EX999"), ("open_gaps", "A999"),
                               ("map_ids", "T0"), ("evidence", "absent"), ("tests", "absent.py")):
            with self.subTest(field=field):
                data = json.loads(original)
                data["packages"][0][field] = [invalid]
                path.write_text(json.dumps(data))
                with self.assertRaisesRegex(ValueError, invalid):
                    load_registry(self.root)

    def test_missing_source(self):
        data = load_registry(self.root)
        (self.root / data["sources"][0]["path"]).unlink()
        with self.assertRaisesRegex(ValueError, "repository file"):
            load_registry(self.root)

    def test_duplicate_measurement(self):
        history = self.root / "physics/history.json"
        with self.assertRaisesRegex(ValueError, "duplicate"):
            load_registry(self.root, additional=history)
