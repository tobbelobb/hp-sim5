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
        shutil.copy(ROOT / "PHYSICS.md", self.root)
        shutil.copy(ROOT / "PHYSICS_implementation_map.md", self.root)
        data = load_registry(ROOT)
        paths = {s["path"] for s in data["sources"]}
        for p in data["packages"]:
            paths.update([p["work_package"], *p["tests"]])
        paths.update(point["source"] for point in data["history"])
        for path in paths:
            (self.root / path).parent.mkdir(parents=True, exist_ok=True)
            (self.root / path).touch()

    def test_package_implementation_follows_map_cells(self):
        def packages():
            return {p["id"]: p["implementation"] for p in load_registry(self.root)["packages"]}

        before = packages()
        self.assertEqual(before["B1"]["sim"], "gated")
        self.assertEqual(before["S5-S6"]["sim"], "mixed")  # S5 active, S6 gated
        self.assertEqual(before["M8-X3"]["flex"], "not-applicable")
        self.assertEqual(before["M4-M6"]["autocal"], "mixed")
        path = self.root / "PHYSICS_implementation_map.md"
        text = path.read_text().replace("◐ per path, default 0 |", "● per path |")
        path.write_text(text)
        self.assertEqual(packages()["S5-S6"]["sim"], "implemented")
        for layer in ("flex", "fwd", "rrf", "klipper"):
            self.assertEqual(packages()["S5-S6"][layer], "gated")
        self.assertEqual(packages()["S5-S6"]["autocal"], "mixed")

    def test_every_phenomenon_reaches_both_public_views(self):
        from generate_physics_dashboard import REPO, markdown, render
        data = load_registry(self.root)
        html, snapshot = render(data, REPO, "../"), markdown(data, "../")
        for row in data["map_rows"]:
            summary = html.split(f'<details id="phenomenon-{row["id"]}"><summary>', 1)[1].split("</summary>", 1)[0]
            self.assertEqual(summary.count('class="layer"'), 6)
            for layer, status in row["implementation"].items():
                self.assertIn(f'>{layer}<small>{status}</small>', summary)
            self.assertIn(f'| {row["id"]} | {row["name"]} |', snapshot)
        path = self.root / "PHYSICS_implementation_map.md"
        path.write_text("\n".join(line for line in path.read_text().splitlines()
                                  if not line.startswith("| L1 |")))
        with self.assertRaisesRegex(ValueError, "disagree.*L1"):
            load_registry(self.root)

    def test_planning_mitigation_is_distinct_from_a_fit_model(self):
        from generate_physics_dashboard import markdown
        data = load_registry(self.root)
        rows = {row["id"]: row for row in data["map_rows"]}
        self.assertEqual(rows["G7"]["implementation"]["sim"], "implemented")
        self.assertEqual(rows["G7"]["implementation"]["autocal"], "mitigation")
        self.assertEqual(rows["L2"]["implementation"]["autocal"], "diagnostic")
        self.assertEqual(rows["L3"]["implementation"]["autocal"], "mitigation")
        self.assertEqual(rows["M3"]["implementation"]["rrf"], "interface")
        snapshot = markdown(data, "../")
        g7 = next(line for line in snapshot.splitlines() if line.startswith("| G7 |"))
        self.assertTrue(g7.endswith("| mitigation |"))

    def test_unrecognized_implementation_mark(self):
        path = self.root / "PHYSICS_implementation_map.md"
        original = path.read_text()
        for cell in ("? general coil stack", "● general coil stack; ★ experimental"):
            with self.subTest(cell=cell):
                path.write_text(original.replace("● general coil stack |", f"{cell} |"))
                with self.assertRaisesRegex(ValueError, "S5 sim: unknown map mark"):
                    load_registry(self.root)

    def test_mixed_cell_and_exception_marks(self):
        path = self.root / "physics/status.json"
        status = json.loads(path.read_text())
        for map_id, layer, state in (("L6", "autocal", "mixed"),
                                     ("M8", "autocal", "diagnostic"),
                                     ("L8", "flex", "exception"),
                                     ("L5", "flex", "proposed-exception")):
            with self.subTest(map_id=map_id, layer=layer):
                status["packages"][0]["map_ids"] = [map_id]
                path.write_text(json.dumps(status))
                package = load_registry(self.root)["packages"][0]
                self.assertEqual(package["implementation"][layer], state)

    def test_handwritten_implementation_conflicts_with_map(self):
        path = self.root / "physics/status.json"
        status = json.loads(path.read_text())
        status["packages"][0]["implementation"] = {"sim": "missing"}
        path.write_text(json.dumps(status))
        with self.assertRaisesRegex(ValueError, "implementation is generated"):
            load_registry(self.root)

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

    def test_source_links_follow_output_location(self):
        import subprocess
        generator = [sys.executable, str(ROOT / "scripts/generate_physics_dashboard.py")]
        subprocess.run([*generator, "--check"], check=True)
        reference = "physics/work_packages/B1.md"
        self.assertIn(f'href="../{reference}"', (ROOT / "physics/dashboard.html").read_text())
        output = self.root / "standalone"
        sha = "1" * 40
        subprocess.run([*generator, "--output-dir", str(output), "--revision", sha], check=True)
        self.assertIn(f'/blob/{sha}/{reference}', (output / "dashboard.html").read_text())

    def test_histories_preserve_success_threshold_failure_and_crash(self):
        from collect_physics_sag import record
        result = self.root / "result.json"
        history = self.root / "live.json"
        commit = "a" * 40
        result.write_text('{"P0":{"value":40,"accepted":true},"P1":{"value":55,"accepted":true}}')
        self.assertTrue(record(result, history, exit_code=0, commit=commit, attempt="100.1"))
        result.write_text('{"P0":{"value":40,"accepted":true},"P1":{"value":99,"accepted":false}}')
        self.assertFalse(record(result, history, exit_code=101, commit=commit, attempt="100.2"))
        result.unlink()
        self.assertFalse(record(result, history, exit_code=101, commit=commit, attempt="100.3"))
        self.assertFalse(record(result, history, exit_code=101, commit=commit, attempt="100.3"))
        from generate_physics_dashboard import REPO, markdown, render
        data = load_registry(self.root, additional=history)
        self.assertIn("Missing or invalid sag output", render(data, REPO, "../"))
        self.assertIn("No measurement", markdown(data, "../"))
        points = data["history"][-6:]
        self.assertEqual([(p["status"], p["value"]) for p in points],
                         [("passed", 40), ("passed", 55), ("passed", 40), ("failed", 99),
                          ("error", None), ("error", None)])
        for point, measurement in zip(points, ("P0", "P1") * 3):
            self.assertEqual(point["protocol"]["simulation_pose"], "P1")
            self.assertEqual(point["protocol"]["measurement_pose"], measurement)
            self.assertIn(f"P1 prediction vs {measurement} measurement", point["series"])
        points[-1]["protocol"]["measurement_pose"] = "P3"
        history.write_text(json.dumps(points))
        with self.assertRaisesRegex(ValueError, "fingerprint"):
            load_registry(self.root, additional=history)

    def test_fingerprints_track_changes_in_fixture_harness_and_tested_revision(self):
        from collect_physics_sag import INPUTS, experiment_fingerprint, fingerprint, sag_protocol
        for path in INPUTS:
            target = self.root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(b"fixture")
        protocol = sag_protocol(self.root, "P1")
        self.assertNotEqual(experiment_fingerprint("a"*40, protocol), experiment_fingerprint("b"*40, protocol))
        for path in INPUTS:
            with self.subTest(path=path):
                (self.root / path).write_bytes(b"new")
                self.assertNotEqual(fingerprint(protocol), fingerprint(sag_protocol(self.root, "P1")))
                (self.root / path).write_bytes(b"fixture")
