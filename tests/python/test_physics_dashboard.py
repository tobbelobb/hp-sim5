import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT))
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
        for p in data["packages"]:
            shutil.copy(ROOT / p["work_package"], self.root / p["work_package"])
        # Files and directories that open milestones expect to change.
        for path in sorted({t for p in data["packages"] for m in p["milestones"] for t in m.get("touches", [])},
                           key=lambda path: -path.count("/")):
            target = self.root / path
            if (ROOT / path).is_dir():
                target.mkdir(parents=True, exist_ok=True)
            elif not target.exists():
                target.parent.mkdir(parents=True, exist_ok=True)
                target.touch()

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
            self.assertEqual(summary.count('class="layer"'), 4)
            # The flex and fwd development repos stay in the page behind the show-development toggle.
            self.assertEqual(summary.count('class="layer dev"'), 2)
            for layer, status in row["implementation"].items():
                self.assertIn(f'>{layer}<small>{status}</small>', summary)
            self.assertIn(f'| {row["id"]} | {row["name"]} |', snapshot)
        path = self.root / "PHYSICS_implementation_map.md"
        path.write_text("\n".join(line for line in path.read_text().splitlines()
                                  if not line.startswith("| L1 |")))
        with self.assertRaisesRegex(ValueError, "disagree.*L1"):
            load_registry(self.root)

    def test_map_gaps_are_visible_with_or_without_a_package(self):
        from generate_physics_dashboard import REPO, markdown, render
        data = load_registry(self.root)
        html, snapshot = render(data, REPO, "../"), markdown(data, "../")
        for map_id, gap in (("G3", "a11"), ("G5", "a13"), ("G6", "ex6"), ("S5", "a15"), ("S4", "a16")):
            row = html.split(f'<details id="phenomenon-{map_id}">', 1)[1].split("</details>", 1)[0]
            self.assertIn(f"PHYSICS_implementation_map.md#{gap}", row)
            row = next(line for line in snapshot.splitlines() if line.startswith(f"| {map_id} |"))
            self.assertIn(f"PHYSICS_implementation_map.md#{gap}", row)
        winding = next(p for p in data["packages"] if p["id"] == "S5-S6")
        self.assertNotIn("A13", winding["open_gaps"])
        self.assertNotIn("A14", winding["open_gaps"])  # closed by the shared material replay
        self.assertEqual(winding["validation"]["cross_layer_parity"], "verified")
        limits = next(p for p in data["packages"] if p["id"] == "L1-L3-S3-S4")
        self.assertIn("A16", limits["open_gaps"])

    def test_bad_phenomenon_gap_references(self):
        path = self.root / "PHYSICS_implementation_map.md"
        original = path.read_text()
        first = next(line for line in original.splitlines() if line.startswith("| G3 |"))
        for old, replacement, error in (
            ("[A11](#a11)", "[A11](#a7)", "G3 invalid map gap reference"),
            ("[A11](#a11)", "[A11](#ax11)", "G3 invalid map gap reference"),
            ("[A11](#a11)", "[A11](#a11", "G3 invalid map gap reference"),
            ("[A11](#a11)", "[A99](#a99)", "G3 unknown map gap A99"),
            ("[A11](#a11)", "[EX99](#ex99)?", "G3 unknown map gap EX99"),
        ):
            with self.subTest(reference=replacement):
                path.write_text(original.replace(first, first.replace(old, replacement)))
                with self.assertRaisesRegex(ValueError, error):
                    load_registry(self.root)

        # A11 is linked only from the matrix, with no package to catch a broken anchor.
        path.write_text(original.replace('<a id="a11"></a>A11', '<a id="a111"></a>A11'))
        with self.assertRaisesRegex(ValueError, "G3 unknown map gap A11"):
            load_registry(self.root)

    def test_planning_mitigation_is_distinct_from_a_fit_model(self):
        from generate_physics_dashboard import markdown
        data = load_registry(self.root)
        rows = {row["id"]: row for row in data["map_rows"]}
        self.assertEqual(rows["G7"]["implementation"]["sim"], "implemented")
        self.assertEqual(rows["G7"]["implementation"]["autocal"], "mitigation")
        self.assertEqual(rows["L2"]["implementation"]["autocal"], "diagnostic")
        self.assertEqual(rows["L3"]["implementation"]["autocal"], "mixed")
        self.assertEqual(rows["M3"]["implementation"]["rrf"], "interface")
        snapshot = markdown(data, "../")
        g7 = next(line for line in snapshot.splitlines() if line.startswith("| G7 |"))
        self.assertIn("| mitigation |", g7)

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
                                     ("M1", "flex", "proposed-exception"),
                                     ("L5", "flex", "exception")):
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

    def test_retired_workflow_fields_are_rejected(self):
        path = self.root / "physics/status.json"
        original = path.read_text()
        for field, value in (("stage", "Integration"), ("parent_issue", 160), ("maturity", "Implemented"),
                             ("owner", "Autocal"), ("next_milestone", "Next"), ("active_prs", [179]),
                             ("prerequisites", [])):
            with self.subTest(field=field):
                data = json.loads(original)
                data["packages"][0][field] = value
                path.write_text(json.dumps(data))
                with self.assertRaisesRegex(ValueError, f"unknown fields.*{field}"):
                    load_registry(self.root)

    def test_overview_comes_from_work_package_and_validation(self):
        packages = {p["id"]: p for p in load_registry(self.root)["packages"]}
        summary = packages["S5-S6"]["summary"]
        self.assertTrue(summary["established"] and summary["remaining"])
        self.assertEqual(summary["evidence"], "Analytic reference and cross-layer parity verified; "
                         "held-out validation partial; physical evidence indirect.")
        path = self.root / packages["S5-S6"]["work_package"]
        text = path.read_text()
        path.write_text(text.replace("**Remaining:**", "Remaining:", 1))
        with self.assertRaisesRegex(ValueError, "exactly one '\\*\\*Remaining:"):
            load_registry(self.root)
        path.write_text(text.replace("**Remaining:** ", "**Remaining:** " + "x" * 200, 1))
        with self.assertRaisesRegex(ValueError, "Remaining line has"):
            load_registry(self.root)

    def write_milestones(self, edit):
        path = self.root / "physics/status.json"
        data = json.loads(path.read_text())
        packages = {p["id"]: p for p in data["packages"]}
        edit({pid: {m["id"]: m for m in p["milestones"]} for pid, p in packages.items()}, packages)
        path.write_text(json.dumps(data))

    def test_milestones_reject_bad_references_states_and_cycles(self):
        path = self.root / "physics/status.json"
        original = path.read_text()

        def need(package, milestone, target):
            def edit(milestones, packages):
                milestones[package][milestone].setdefault("needs", []).append(
                    {"milestone": target, "provides": "Something"})
            return edit

        def set_field(package, milestone, field, value):
            def edit(milestones, packages):
                milestones[package][milestone][field] = value
            return edit

        def drop_milestones(milestones, packages):
            del packages["B1"]["milestones"]

        cases = (
            (need("B1", "worn-top-z", "X9/anything"), "needs unknown milestone X9/anything"),
            (need("B1", "worn-top-z", "worn-top-z"), "needs unknown milestone worn-top-z"),
            (need("B1", "contact-transfer", "S5-S6/material-payout"), "needs S5-S6/material-payout twice"),
            (need("M8-X3", "distal-legs", "B1/worn-top-z"), "milestone dependency cycle"),
            (need("B1", "transmission-law", "B1/held-contact-state"), "B1/transmission-law is done but needs unfinished"),
            (set_field("S5-S6", "slack-evidence", "gaps", []), "S5-S6 has no unfinished milestone for EX6"),
            (set_field("M8-X3", "shared-compliance", "state", "done"), "M8-X3 has no unfinished milestone for A9"),
            (set_field("B1", "worn-top-z", "state", "in-progress"), "invalid state 'in-progress'"),
            (set_field("B1", "worn-top-z", "gaps", ["A999"]), "unknown map gap A999"),
            (set_field("B1", "worn-top-z", "title", "x" * 81), "title must be"),
            (set_field("B1", "worn-top-z", "owner", "Autocal"), "unknown milestone fields.*owner"),
            (set_field("B1", "worn-top-z", "needs", [{"milestone": "M8-X3/typed-readings"}]), "need requires 'milestone' and 'provides'"),
            (drop_milestones, "B1 missing fields.*milestones"),
            (set_field("B1", "held-contact-state", "touches", ["../outside.py"]), "touches invalid repository path"),
            (set_field("B1", "held-contact-state", "touches", "autocal/pose_fit.py"), "touches must be a list"),
            (set_field("B1", "held-contact-state", "decision", "yes"), "decision must be true or false"),
            (set_field("B1", "held-contact-state", "gaps", ["A2", "A2"]), "B1/held-contact-state lists a gap twice"),
        )
        for edit, error in cases:
            with self.subTest(error=error):
                path.write_text(original)
                self.write_milestones(edit)
                with self.assertRaisesRegex(ValueError, error):
                    load_registry(self.root)

    def view(self):
        view = load_registry(self.root)["dependencies"]
        return view, {n["key"]: n for n in view["milestones"]}

    @staticmethod
    def reopen_payout(milestones, packages):
        """Restore the earlier dependency graph, including the deferred home reference."""
        milestones["S5-S6"]["home-reference"]["state"] = "deferred"
        for package, milestone in (("S5-S6", "material-payout"), ("B1", "contact-transfer")):
            milestones[package][milestone].update(state="open", touches=[])

    def test_dependencies_are_derived_from_milestone_states(self):
        view, nodes = self.view()
        self.assertEqual(nodes["B1/worn-top-z"]["status"], "blocked")  # still needs distal legs and held contact
        self.assertEqual(nodes["S5-S6/material-payout"]["status"], "done")
        self.assertEqual(nodes["M8-X3/hardware-readback"]["status"], "deferred")
        self.assertEqual(nodes["B1/contact-transfer"]["status"], "done")
        self.assertEqual(nodes["S5-S6/home-reference"]["status"], "done")
        self.assertEqual(nodes["L1-L3-S3-S4/reeving-conversion"]["status"], "ready")
        self.assertIn("B1/worn-top-z", view["waiting_on_other_packages"])
        self.assertIn({"milestone": "S5-S6/material-payout", "provides": "Typed force-station contract for the winding replay",
                       "source": "M8-X3/force-station"}, view["satisfied"])
        for key in view["ready"]:
            self.assertTrue(all(need["satisfied"] for need in nodes[key]["needs"]))

        self.write_milestones(self.reopen_payout)
        view, nodes = self.view()
        self.assertEqual(nodes["S5-S6/material-payout"]["status"], "ready")
        # Its closed gap adds nothing. Downstream A2 is shown to remove 1.32 mm; A16 has sensitivity alone.
        self.assertAlmostEqual(nodes["S5-S6/material-payout"]["removed_mm"], 1.32, places=2)
        self.assertAlmostEqual(nodes["S5-S6/material-payout"]["unproven_mm"], 0.80, places=2)
        self.assertNotIn("S5-S6/home-reference", view["waiting_on_other_packages"])  # same package only
        for key in ("B1/contact-transfer", "L1-L3-S3-S4/reeving-conversion"):
            self.assertEqual(nodes[key]["status"], "blocked", key)

    def test_b1_exploration_is_independent_of_its_final_validation(self):
        _, nodes = self.view()
        self.assertEqual(nodes["B1/held-contact-state"]["status"], "ready")
        self.assertEqual(nodes["B1/held-contact-state"]["needs"], [])
        worn = {n["milestone"] for n in nodes["B1/worn-top-z"]["needs"]}
        self.assertEqual(worn, {"B1/contact-transfer", "B1/held-contact-state", "M8-X3/distal-legs"})
        # Neither the force transfer study nor A14 waits for populated production readings.
        for key in ("B1/contact-transfer", "S5-S6/material-payout"):
            self.assertFalse({"M8-X3/typed-readings", "M8-X3/distal-legs"} & {n["milestone"] for n in nodes[key]["needs"]}, key)

    def test_open_milestones_can_be_blocked_by_deferred_ones(self):
        def need_hardware(milestones, packages):
            milestones["L6-L7"]["per-path-retention"]["needs"] = [
                {"milestone": "hardware-identification", "provides": "Measured recovery times"}]

        self.write_milestones(need_hardware)
        view, nodes = self.view()
        node = nodes["L6-L7/per-path-retention"]
        self.assertEqual(node["status"], "blocked")
        self.assertNotIn("L6-L7/per-path-retention", view["ready"])
        self.assertIn("L6-L7/hardware-identification", view["bottlenecks"])
        self.assertEqual(nodes["L6-L7/hardware-identification"]["unblocks"], ["L6-L7/per-path-retention"])
        # The deferred prerequisite sits in an earlier graph column than the work it blocks.
        self.assertLess(nodes["L6-L7/hardware-identification"]["step"], node["step"])
        from physics_dependencies import card_lines
        packages = {p["id"]: p for p in load_registry(self.root)["packages"]}
        self.assertNotIn("Ready", dict(card_lines(packages["L6-L7"], view, {"L6-L7": "L6/L7"})))

    def test_makes_ready_differs_from_downstream(self):
        self.write_milestones(self.reopen_payout)
        _, nodes = self.view()
        payout = nodes["S5-S6/material-payout"]
        self.assertEqual(payout["unblocks"], ["B1/contact-transfer", "L1-L3-S3-S4/reeving-conversion"])
        self.assertIn("B1/worn-top-z", payout["downstream"])  # waits on it, but also needs other unfinished work
        self.assertNotIn("B1/worn-top-z", payout["unblocks"])
        self.assertIn("S5-S6/home-reference", payout["downstream"])  # deferred below noise: downstream, never made ready
        self.assertNotIn("S5-S6/home-reference", payout["unblocks"])
        self.assertIn("S5-S6/slack-evidence", payout["downstream"])  # deferred: downstream, never made ready
        self.assertNotIn("S5-S6/slack-evidence", payout["unblocks"])
        self.assertEqual(nodes["M8-X3/typed-readings"]["unblocks"], [])  # only a deferred milestone waits on it
        self.assertIn("M8-X3/hardware-readback", nodes["M8-X3/typed-readings"]["downstream"])

    def test_ready_is_not_presented_as_safe_concurrency(self):
        from generate_physics_dashboard import REPO, markdown, render

        def ready_milestones(milestones, _packages):
            milestones["M8-X3"]["benchmark-conversion"]["state"] = "open"
            for key in ("scene-initialization", "independent-limits", "reeving-conversion"):
                node = milestones["L1-L3-S3-S4"][key]
                node["state"] = "open"
                node.pop("needs", None)

        self.write_milestones(ready_milestones)
        data = load_registry(self.root)
        page, snapshot = render(data, REPO, "../"), markdown(data, "../")
        _, nodes = self.view()
        clashes = {c["milestone"]: c["paths"] for c in nodes["B1/held-contact-state"]["clashes"]}
        self.assertEqual(clashes["M8-X3/distal-legs"], ["autocal/contact_observation.py", "autocal/pose_observations.py", "autocal/range_model.py"])
        self.assertNotIn("L1-L3-S3-S4/scene-initialization", clashes)
        self.assertEqual(nodes["L1-L3-S3-S4/scene-initialization"]["clashes"], [])
        # A directory overlaps every file inside it.
        benchmark = {c["milestone"]: c["paths"] for c in nodes["M8-X3/benchmark-conversion"]["clashes"]}
        self.assertEqual(benchmark["L1-L3-S3-S4/independent-limits"], ["klipper/klippy/kinematics/winch.py"])
        for view in (page, snapshot):
            self.assertNotIn("in parallel", view)
        self.assertIn("It does not mean two ready milestones can safely run at the same time", snapshot)
        self.assertIn("Milestones that share files may conflict if worked on at the same time", page)
        self.assertIn('<span class="clash">Shares files with', page)

    def test_planning_and_wording_only_warn(self):
        def edit(milestones, packages):
            milestones["B1"]["held-contact-state"]["touches"] = ["autocal/no_such_file.py"]
            milestones["B1"]["held-contact-state"]["title"] = "Refit EA with VarPro"
            milestones["L6-L7"]["per-path-retention"]["gaps"] = []
            milestones["omissions"]["slack-strands"]["state"] = "open"  # below-noise gap A8
            del milestones["B1"]["worn-top-z"]["touches"]

        self.write_milestones(edit)
        data = load_registry(self.root)
        warnings = "\n".join(data["warnings"])
        self.assertIn("B1/held-contact-state touches autocal/no_such_file.py, which does not exist", warnings)
        self.assertIn("B1/held-contact-state title uses ['EA', 'VarPro']", warnings)
        self.assertIn("L6-L7/per-path-retention helps close no open gap", warnings)
        self.assertIn("stopping rule: omissions/slack-strands only serves below-noise gaps", warnings)
        nodes = {n["key"]: n for n in data["dependencies"]["milestones"]}
        self.assertIsNone(nodes["B1/worn-top-z"]["touches"])  # scope not yet known
        self.assertEqual(load_registry(ROOT)["warnings"], [])

    def test_touches_compare_canonical_paths(self):
        def edit(milestones, packages):
            scene = milestones["L1-L3-S3-S4"]["scene-initialization"]
            scene["state"] = "open"
            scene["touches"] = ["autocal/./range_model.py/"]

        self.write_milestones(edit)
        _, nodes = self.view()
        self.assertEqual(nodes["L1-L3-S3-S4/scene-initialization"]["touches"], ["autocal/range_model.py"])
        clashes = {c["milestone"]: c["paths"] for c in nodes["L1-L3-S3-S4/scene-initialization"]["clashes"]}
        self.assertEqual(clashes["B1/held-contact-state"], ["autocal/range_model.py"])

    def test_removed_error_counts_each_comparison_once_and_defers_below_noise(self):
        view, nodes = self.view()
        held = nodes["B1/held-contact-state"]
        self.assertEqual(held["own_gaps"], ["A2"])
        self.assertEqual(held["later_gaps"], [])  # worn-top-z serves the same gap
        self.assertAlmostEqual(held["removed_mm"], 1.32, places=2)
        distal = nodes["M8-X3/distal-legs"]
        self.assertEqual((distal["own_gaps"], distal["later_gaps"]), (["A3"], ["A2"]))
        self.assertAlmostEqual(distal["removed_mm"], 1.32, places=2)  # A2 and A3 share one comparison
        self.assertEqual(nodes["M8-X3/typed-readings"]["later_gaps"], [])  # only deferred work waits on it
        # Below-noise gaps are deferred and contribute 0 mm.
        self.assertTrue(nodes["omissions/slack-strands"]["below_noise"])
        self.assertEqual(nodes["omissions/slack-strands"]["removed_mm"], 0.0)
        self.assertIn("omissions/slack-strands", view["deferred_below_noise"])
        self.assertIn("M4-M6/torque-mode-bias", view["deferred_below_noise"])
        order = [(nodes[k]["removed_mm"], nodes[k]["unproven_mm"]) for k in view["ready"]]
        self.assertEqual(order, sorted(order, reverse=True))

        # Splitting the same gap into more milestones changes nothing but the tie-break count.
        def split(milestones, packages):
            packages["B1"]["milestones"].append({"id": "worn-top-z-check", "title": "Check the worn result again",
                                                 "state": "open", "gaps": ["A2"],
                                                 "needs": [{"milestone": "worn-top-z", "provides": "A result"}]})

        self.write_milestones(split)
        _, nodes = self.view()
        self.assertAlmostEqual(nodes["B1/held-contact-state"]["removed_mm"], 1.32, places=2)
        self.assertEqual(nodes["B1/held-contact-state"]["waiting"], 2)

        # Showing that a gap's correction removes error above noise and reopening it moves it to the top.
        path = self.root / "physics/status.json"
        status = json.loads(path.read_text())
        next(g for g in status["gaps"] if g["id"] == "A10")["ablation"].update(sensitivity_mm=100.0, removed_mm=100.0)
        next(m for p in status["packages"] if p["id"] == "omissions"
             for m in p["milestones"] if m["id"] == "guide-friction-windage")["state"] = "open"
        status["gaps"].append({"id": "A2", "title": "Duplicate"})
        path.write_text(json.dumps(status))
        with self.assertRaisesRegex(ValueError, "duplicate gap A2"):
            load_registry(self.root)
        status["gaps"].pop()
        path.write_text(json.dumps(status))
        view, nodes = self.view()
        self.assertEqual(nodes["omissions/guide-friction-windage"]["unblocks"], [])
        self.assertEqual(view["ready"][0], "omissions/guide-friction-windage")
        self.assertLess(view["ready"].index("omissions/guide-friction-windage"), view["ready"].index("B1/held-contact-state"))

    def test_maintainer_decisions_are_listed_apart(self):
        from generate_physics_dashboard import REPO, markdown, render
        data = load_registry(self.root)
        nodes = {n["key"]: n for n in data["dependencies"]["milestones"]}
        decisions = [k for k in data["dependencies"]["ready"] if nodes[k]["decision"]]
        self.assertEqual(set(decisions), {"M4-M6/yield-decision", "omissions/ex3-decision"})
        for key in ("S5-S6/default-decision", "omissions/ex4-decision", "omissions/ex5-decision"):
            self.assertTrue(nodes[key]["decision"])
            self.assertEqual(nodes[key]["status"], "done")
        self.assertEqual(nodes["S5-S6/default-gates"]["status"], "done")
        self.assertEqual(nodes["S5-S6/combined-buildup"]["status"], "ready")
        page, snapshot = render(data, REPO, "../"), markdown(data, "../")
        ready = page.split('<section id="ready"', 1)[1].split("</section>", 1)[0]
        decided, agents = ready.split("Ready for an agent", 1)
        self.assertIn("Needs your decision", decided)
        for key in decisions:
            self.assertIn(f'data-id="{key}"', decided)
            self.assertNotIn(f'data-id="{key}"', agents)
        self.assertIn("Ready · your decision", page)
        self.assertIn("### Needs your decision", snapshot)

    def test_sensitivity_alone_never_outranks_error_shown_to_be_removed(self):
        def edit(removed):
            status = json.loads((self.root / "physics/status.json").read_text())
            next(g for g in status["gaps"] if g["id"] == "A9")["ablation"].update(sensitivity_mm=50.0, removed_mm=removed)
            (self.root / "physics/status.json").write_text(json.dumps(status))
            return self.view()

        for removed in (None, -50.0, 0.4):  # untested, made it worse, improvement within noise
            view, nodes = edit(removed)
            node = nodes["M8-X3/shared-compliance"]
            self.assertEqual((node["removed_mm"], node["unproven_mm"], node["below_noise"]), (0.0, 50.0, False), removed)
            before = view["ready"][:view["ready"].index("M8-X3/shared-compliance")]
            self.assertTrue(before and all(nodes[k]["removed_mm"] > 0 for k in before), removed)
        view, nodes = edit(50.0)
        self.assertEqual(view["ready"][0], "M8-X3/shared-compliance")

    def test_every_open_gap_has_a_registered_ablation_and_a_package(self):
        data = load_registry(self.root)
        gaps = {g["id"]: g for g in data["dependencies"]["gaps"]}
        self.assertTrue(gaps["A14"]["closed"] and gaps["EX1"]["closed"])  # closed finding and approved exception
        self.assertFalse(gaps["EX7"]["closed"])  # provisionally approved stays open
        self.assertTrue(gaps["EX7"]["below_noise"])
        self.assertEqual(gaps["EX7"]["active_removed_mm"], 0.0)
        for gap in gaps.values():
            if not gap["closed"]:
                self.assertTrue(gap["milestones"] and gap["done"] < len(gap["milestones"]), gap["id"])
        path = self.root / "physics/status.json"
        original = path.read_text()

        def edit(change):
            status = json.loads(original)
            change(status)
            path.write_text(json.dumps(status))

        packages = lambda s: {p["id"]: p for p in s["packages"]}
        cases = (
            (lambda s: s["gaps"].pop(0), r"open map gaps \['A1'\] need an entry"),
            (lambda s: s["gaps"].append({"id": "A99", "title": "x"}), "names A99"),
            (lambda s: s["gaps"][1].pop("ablation"), "open gap A2 needs an ablation object"),
            (lambda s: s["gaps"][1].update(importance=4), "retired 1-5 'importance'"),
            (lambda s: s["gaps"][1]["ablation"].update(sensitivity_mm=-1), "measured ablation needs finite sensitivity_mm >= 0"),
            (lambda s: s["gaps"][1]["ablation"].update(removed_mm=99), "no larger than sensitivity_mm"),
            (lambda s: s["gaps"][1]["ablation"].update(impact_mm=1), "retired 'impact_mm'"),
            (lambda s: s["gaps"][1]["ablation"].update(counted_with="A2"), "counted_with must name another"),
            (lambda s: s["gaps"][1]["ablation"].update(metric="bogus"), "ablation metric 'bogus'"),
            (lambda s: s["gaps"][1]["ablation"].update(source="no-such-source"), "not registered in evidence.json"),
            (lambda s: packages(s)["S5-S6"]["open_gaps"].append("A14"), "lists A14, which the map records as closed"),
            (lambda s: packages(s)["omissions"]["open_gaps"].remove("A8"), r"open map gaps \['A8'\] belong to no work package"),
            (lambda s: s.update(extra=[]), "unknown top-level fields"),
        )
        for change, error in cases:
            with self.subTest(error=error):
                edit(change)
                with self.assertRaisesRegex(ValueError, error):
                    load_registry(self.root)
        # Closing a gap in the map needs no registry edit, and a closed gap needs no entry at all.
        edit(lambda s: s["gaps"].remove(next(g for g in s["gaps"] if g["id"] == "A14")))
        gaps = {g["id"]: g for g in load_registry(self.root)["dependencies"]["gaps"]}
        self.assertEqual(gaps["A14"]["title"], "One Autocal material-payout boundary")
        edit(lambda s: next(g for g in s["gaps"] if g["id"] == "EX1").update(ablation={
            "status": "measured", "metric": "print_accuracy_mm", "noise_mm": 0.1,
            "sensitivity_mm": 5.0, "removed_mm": 5.0, "basis": "Closed gap ignores ablation", "source": "physics-gap-ablations",
        }))
        gaps = {g["id"]: g for g in load_registry(self.root)["dependencies"]["gaps"]}
        self.assertEqual(gaps["EX1"]["active_removed_mm"], 0.0)

    def test_glossary_explains_codes_in_titles(self):
        from generate_physics_dashboard import REPO, render
        path = self.root / "physics/status.json"
        status = json.loads(path.read_text())
        packages = {p["id"]: p for p in status["packages"]}
        next(m for m in packages["B1"]["milestones"] if m["id"] == "held-contact-state")["title"] = "Refit EA near G5"
        status["glossary"].append({"term": "EA", "means": "Rope stiffness: elastic modulus times area."})
        path.write_text(json.dumps(status))
        data = load_registry(self.root)
        self.assertEqual(data["warnings"], [])
        page = render(data, REPO, "../")
        ready = page.split('<section id="ready"', 1)[1].split("</section>", 1)[0]
        self.assertIn('data-tip="Rope stiffness: elastic modulus times area.">EA</span>', ready)
        self.assertIn('data-tip="G5: Encoder origin: home-tension stretch">G5</span>', ready)

    def test_ready_list_comes_first_with_full_ids(self):
        from generate_physics_dashboard import REPO, markdown, render
        data = load_registry(self.root)
        page, snapshot = render(data, REPO, "../"), markdown(data, "../")
        main = page.split("<main>", 1)[1]
        self.assertTrue(main.startswith('<section id="ready"'))
        self.assertLess(main.index('id="ready"'), main.index('id="inventory"'))
        first = data["dependencies"]["ready"][0]
        self.assertIn(f'data-id="{first}"', page)
        self.assertIn("| 1 | ", snapshot.split("## Ready to work on", 1)[1])
        self.assertIn(f"`{first}`", snapshot)
        self.assertLess(snapshot.index("## Ready to work on"), snapshot.index("## Coverage"))
        graph = page.split('<section id="dependencies">', 1)[1].split("</section>", 1)[0]
        self.assertIn("Each lane is a work package, each box a milestone, and each arrow a dependency.", graph)
        self.assertIn('<a class="gap" href="#gap-a16">', graph)
        self.assertIn('<a class="gap closed" href="#gap-a14">', graph)
        self.assertIn('<tr id="gap-a16">', graph)
        self.assertIn(">Work package</text>", graph)
        self.assertIn("Phenomena: L1 · L3 · S3 · S4", graph)

    def test_coverage_is_shown_with_evidence_strength(self):
        from generate_physics_dashboard import REPO, markdown, render
        data = load_registry(self.root)
        rows = {row["id"]: row for row in data["map_rows"]}
        self.assertEqual(rows["L1"]["evidence_class"], "real")  # M, R DaRUS-5171
        self.assertEqual(rows["B1"]["evidence_class"], "real")  # R COPacabana; S HP5r
        self.assertEqual(rows["L6"]["evidence_class"], "literature")
        self.assertEqual(rows["M6"]["evidence_class"], "none")  # simulation is not physical evidence
        self.assertEqual(rows["L3"]["evidence_class"], "none")
        for layer, parts in data["coverage_confidence"].items():
            self.assertEqual(sum(parts.values()), data["coverage"][layer], layer)
        page, snapshot = render(data, REPO, "../"), markdown(data, "../")
        self.assertIn("<h3>Coverage by physical evidence</h3>", page)
        self.assertIn("not a check that each part models it correctly", page)
        self.assertIn("| … with real-data evidence |", snapshot)
        path = self.root / "PHYSICS_implementation_map.md"
        path.write_text(path.read_text().replace("| L6 | Line hysteresis | L |", "| L6 | Line hysteresis | X |"))
        with self.assertRaisesRegex(ValueError, "L6: unknown evidence label"):
            load_registry(self.root)

    def test_dependency_graph_and_lists_reach_both_views(self):
        from generate_physics_dashboard import REPO, markdown, render
        data = load_registry(self.root)
        page, snapshot = render(data, REPO, "../"), markdown(data, "../")
        self.assertIn('<a href="#dependencies">Dependencies</a>', page)
        graph = page.split('<section id="dependencies">', 1)[1].split("</section>", 1)[0]
        for node in data["dependencies"]["milestones"]:
            self.assertIn(f'<g class="node {node["status"]}" data-key="{node["key"]}">', graph)
        edges = sum(len(n["needs"]) for n in data["dependencies"]["milestones"])
        self.assertEqual(graph.count('<path class="edge '), edges)
        self.assertIn('class="edge unsatisfied" data-from="M8-X3/distal-legs" data-to="B1/worn-top-z"', graph)
        self.assertIn('class="edge satisfied" data-from="M8-X3/force-station" data-to="S5-S6/material-payout"', graph)
        card = page.split('<details class="card" id="B1">', 1)[1].split("</summary>", 1)[0]
        self.assertIn('Independent check of estimated effector-side loads from M8/X3</a>', card)
        self.assertIn(">Ready<", card)
        self.assertNotIn("Workflow", page)
        self.assertIn("- **Waiting on:** Independent check of estimated effector-side loads from M8/X3", snapshot)
        self.assertIn("```mermaid", snapshot)
        self.assertIn("S5_S6_material_payout -.-> B1_contact_transfer", snapshot)
        self.assertIn("M8_X3_distal_legs --> B1_worn_top_z", snapshot)
        self.assertIn("M8_X3_force_station -.-> S5_S6_material_payout", snapshot)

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
        from generate_physics_dashboard import markdown
        self.assertIn(f"](../{reference})", markdown(load_registry(ROOT), "../"))
        output = self.root / "standalone"
        sha = "1" * 40
        subprocess.run([*generator, "--output-dir", str(output), "--revision", sha], check=True)
        self.assertIn(f'/blob/{sha}/{reference}', (output / "dashboard.html").read_text())
        # The repository keeps one HTML page: a redirect to the published dashboard.
        redirect = (ROOT / "physics/dashboard.html").read_text()
        self.assertIn('url=./', redirect)
        self.assertNotIn("Phenomenon inventory", redirect)
        history = subprocess.run([*generator, "--coverage-history"], capture_output=True, text=True)
        self.assertNotEqual(history.returncode, 0)
        self.assertIn("another --output-dir", history.stderr)

    def test_pages_publisher_replaces_stale_legacy_dashboard(self):
        from prepare_pages import assemble
        site = self.root / "dist"
        (site / "physics").mkdir(parents=True)
        (site / "physics/dashboard.html").write_text("Stale dashboard")
        page = self.root / "dashboard.html"
        page.write_text("Current dashboard")
        assemble(site, page)
        self.assertEqual((site / "physics/index.html").read_bytes(), page.read_bytes())
        self.assertEqual((site / "physics/dashboard.html").read_bytes(), (ROOT / "physics/dashboard.html").read_bytes())
        self.assertIn("https://hangprinter.org/doc/v4/", (site / "hangprinter-org/doc/v4/index.html").read_text())
        self.assertIn("./hp-sim-3d/", (site / "index.html").read_text())

    def test_histories_preserve_success_threshold_failure_and_crash(self):
        from collect_physics_measurements import record as record_kind

        def record(*args, **kwargs):
            return record_kind("sag", *args, date="2026-12-01T10:00:00+01:00", **kwargs)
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
        from collect_physics_measurements import INPUTS, experiment_fingerprint, fingerprint, sag_protocol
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


class ProgressMeasurementTests(unittest.TestCase):
    """Progress tracks: collectors, coverage counting, autocal aggregation and charts."""

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.tmp = Path(directory.name)
        self.commit = "b" * 40

    def collect(self, kind, payload, attempt=None):
        from collect_physics_measurements import record
        attempt = attempt or kind
        result, history = self.tmp / f"{kind}.json", self.tmp / "history.json"
        if payload is None:
            result.unlink(missing_ok=True)
        else:
            result.write_text(json.dumps(payload))
        accepted = record(kind, result, history, exit_code=0, commit=self.commit, attempt=attempt,
                          date="2026-12-08T10:00:00+01:00")
        return accepted, [r for r in json.loads(history.read_text()) if r["attempt"] == attempt]

    def test_iso9283_rows_cover_every_case_and_pose_even_after_a_crash(self):
        from collect_physics_measurements import CALIBRATED_PLANEA_HELD_OUT_CASES

        cases = [c["id"] for c in json.loads(
            (ROOT / "tests/fixtures/reference_data/circpath/cases.json").read_text())["cases"]]
        run = {"reflector_rms_mm": 16.0, "nominal_rms_mm": 27.0, "accepted": True,
               "settled": {p: 1.0 + i for i, p in enumerate(("P1", "P2", "P3", "P4", "P5"))}}
        calibrated = {
            "train_case": "20_Std_Load13900",
            "params": {"anchor_scale": [0.96, 1.0, 0.96], "home_offset_m": [0.0, 0.0, -0.14], "encoder_scale": 0.984},
            "train": {"reflector_rms_mm": 2.63},
            "planeA_held_out": {
                "rms_mm": 2.32, "accepted": True,
                "cases": {c: {"reflector_rms_mm": 2.3, "accepted": True} for c in CALIBRATED_PLANEA_HELD_OUT_CASES},
            },
            "circpath_held_out": {
                "mean_rms_mm": 6.46, "accepted": True,
                "cases": {c: {"reflector_rms_mm": 6.5, "accepted": True} for c in cases},
            },
        }
        payload = {"wasm_source": "rebuilt", "wasm_sha256": "0" * 64,
                   "calibrated": calibrated,
                   "circpath": {c: {"reflector_rms_mm": 25.0, "controller_pose_rms_mm": 30.0, "accepted": True}
                                for c in cases},
                   "planeA": {"planeAEncoders": run, "planeATargets": dict(run, reflector_rms_mm=25.5)}}
        accepted, rows = self.collect("iso9283", payload)
        self.assertTrue(accepted)
        by_metric = {}
        for row in rows:
            by_metric.setdefault(row["metric"], []).append(row)
        holdout = {r["series"]: r["value"] for r in by_metric["iso9283-calibrated-holdout"]}
        self.assertEqual(holdout, {"Held-out PlaneA (7 runs)": 2.32, "Held-out CircPath (8 runs)": 6.46})
        self.assertEqual([r["series"] for r in by_metric["iso9283-calibrated-planea"]],
                         list(CALIBRATED_PLANEA_HELD_OUT_CASES))
        self.assertEqual([r["series"] for r in by_metric["iso9283-calibrated-circpath"]], cases)
        self.assertEqual([r["series"] for r in by_metric["iso9283-circpath"]], cases)
        self.assertEqual([r["series"] for r in by_metric["iso9283-planea-pose"]], ["P1", "P2", "P3", "P4", "P5"])
        trajectory = {r["series"]: r["value"] for r in by_metric["iso9283-trajectory"]}
        self.assertEqual(trajectory["CircPath simulator, mean of 8 cases"], 25.0)
        self.assertEqual(trajectory["PlaneA rigid controller pose"], 27.0)
        self.assertTrue(all(r["context"]["artifact_sha256"] == "0" * 64 for r in by_metric["iso9283-circpath"]))
        crashed, rows = self.collect("iso9283", None, attempt="crash")
        self.assertFalse(crashed)
        expected_count = 2 + len(CALIBRATED_PLANEA_HELD_OUT_CASES) + len(cases) + len(cases) + 2 + 3 + 5
        self.assertEqual(len(rows), expected_count)
        self.assertTrue(all(r["status"] == "error" and r["value"] is None and r["detail"] for r in rows))

    def test_calibrated_holdout_is_the_iso9283_headline(self):
        from generate_physics_dashboard import REPO, render
        from physics_progress import measurement_charts
        data = load_registry(ROOT)
        charts = measurement_charts(data, "iso9283", lambda c: None)
        self.assertEqual(charts[0]["id"], "iso9283-calibrated-holdout")
        self.assertEqual(charts[1]["id"], "iso9283-calibrated-circpath")
        self.assertEqual(charts[2]["id"], "iso9283-calibrated-planea")
        html = render(data, REPO, "../")
        menu = json.loads(html.split('<script type="application/json" id="plot-menu">', 1)[1].split("</script>", 1)[0])
        self.assertEqual(menu[0]["id"], "iso9283")
        self.assertEqual(menu[0]["plots"][0]["id"], "iso9283-calibrated-holdout")

    def test_robustness_rows_follow_thresholds(self):
        from autocal.tools.robustness_cases import ROBUSTNESS_MACHINES, VARIANTS
        payload = {m: {v: {"max_anchor_error_mm": 1.0, "accepted": None} for v in VARIANTS} for m in ROBUSTNESS_MACHINES}
        payload[ROBUSTNESS_MACHINES[0]]["disturbed"] = {"max_anchor_error_mm": 3.0, "accepted": False,
                                                        "rejected_points": 2, "missed": 13}
        accepted, rows = self.collect("robustness", payload)
        self.assertFalse(accepted)
        self.assertEqual(len(rows), len(VARIANTS) * len(ROBUSTNESS_MACHINES))
        failed = [r for r in rows if r["status"] == "failed"]
        self.assertEqual([(r["metric"], r["series"], r["context"]["missed"]) for r in failed],
                         [("robustness-disturbed", ROBUSTNESS_MACHINES[0], 13)])
        self.assertEqual({r["status"] for r in rows} - {"failed"}, {"reported"})

    def test_recorded_rows_validate_against_the_registry(self):
        from collect_physics_measurements import record
        result, history = self.tmp / "r.json", self.tmp / "history.json"
        result.write_text("{}")
        for kind in ("sag", "iso9283", "robustness"):
            record(kind, result, history, exit_code=1, commit=self.commit, attempt="1", root=ROOT,
                   date="2026-12-08T10:00:00+01:00")
        data = load_registry(ROOT, additional=history)
        metrics = {m["id"] for m in data["metrics"]}
        self.assertTrue({r["metric"] for r in data["history"]} <= metrics)

    def test_coverage_counts_only_implemented_or_gated_cells(self):
        from physics_map import coverage, coverage_counts, map_rows, phenomena
        ids = phenomena((ROOT / "PHYSICS.md").read_text())
        rows = map_rows((ROOT / "PHYSICS_implementation_map.md").read_text())
        marks = coverage(rows)
        counts = coverage_counts(ids, marks)
        self.assertEqual(counts["total"], len(ids))
        for layer in ("sim", "rrf", "klipper", "autocal", "flex", "fwd"):
            expected = sum(any(m in {"●", "◐"} for m in marks[i][layer]) for i in ids)
            self.assertEqual(counts[layer], expected)
        # B4 is missing everywhere; M8's autocal cell is diagnostic only; L6 autocal has a gated clause.
        self.assertFalse(marks["B4"]["autocal"] & {"●", "◐"})
        self.assertEqual(marks["M8"]["autocal"], {"◇"})
        self.assertIn("◐", marks["L6"]["autocal"])

    def test_coverage_history_replays_the_map_over_git(self):
        import subprocess
        repo = self.tmp / "repo"
        repo.mkdir()
        git = lambda *a: subprocess.run(["git", *a], cwd=repo, check=True, capture_output=True, text=True)
        git("init", "-q")
        git("config", "user.email", "t@example.com")
        git("config", "user.name", "T")
        (repo / "PHYSICS.md").write_text("# Physical phenomena\n- G1 Old\n")
        (repo / "PHYSICS_implementation_map.md").write_text("no matrix yet\n")
        git("add", ".")
        git("commit", "-qm", "unparseable")
        shutil.copy(ROOT / "PHYSICS.md", repo)
        shutil.copy(ROOT / "PHYSICS_implementation_map.md", repo)
        git("commit", "-qam", "current")
        from physics_progress import coverage_history
        history = coverage_history(repo)
        self.assertEqual(history["skipped_revisions"], 1)
        self.assertEqual(len(history["points"]), 1)
        self.assertEqual(history["points"][0]["counts"], load_registry(ROOT)["coverage"])

    def test_autocal_protocol_changes_preserve_history_and_break_lines(self):
        from physics_dashboard_html import line_chart
        from physics_progress import autocal_charts

        rows = [dict(machine="hangprinter_3", status="ok", accuracy_mm=1.0, commit=f"c{i}",
                     date=f"2026-12-0{i}T00:00:00Z", observation_protocol=protocol)
                for i, protocol in enumerate(("simulator-force", "simulator-force", "hardware-v1", "hardware-v1"), 1)]
        accuracy, _, _ = autocal_charts(rows)
        chart = next(spec for spec in accuracy if spec["id"] == "accuracy-hangprinter_3")
        self.assertEqual(len(chart["series"][0]["points"]), 4)
        self.assertEqual(chart["events"][0]["commit"], "c3")
        self.assertIn("firmware replies and encoder-based estimates", chart["events"][0]["text"])
        html = line_chart(chart, "https://example.invalid")
        path = html.split('<path class="line" ', 1)[1].split('d="', 1)[1].split('"', 1)[0]
        self.assertEqual(path.count("M"), 2)

    def test_autocal_series_use_medians_gaps_and_utc_order(self):
        from physics_progress import autocal_charts
        base = dict(machine="hangprinter_3", status="ok", accuracy_mm=1.0, total_sim_s=600)
        rows = [dict(base, commit="c1", date="2026-12-01T23:30:00+01:00", accuracy_mm=1.0),
                dict(base, commit="c1", date="2026-12-01T23:30:00+01:00", accuracy_mm=3.0),
                dict(base, commit="c0", date="2026-12-01T22:45:00Z", accuracy_mm=9.0,
                     anchor_errors_mm={"A": [3.0, 4.0, 0.0]}, line_stiffness={"error_pct": -5.0}),
                dict(base, commit="c2", date="2026-12-02T10:00:00+01:00", status="timeout")]
        accuracy, robustness, speed = autocal_charts(rows)
        hp3 = next(c for c in accuracy if c["id"] == "accuracy-hangprinter_3")
        largest = next(s for s in hp3["series"] if s["name"] == "Largest coordinate error")["points"]
        # 22:45Z is after 23:30+01:00 (22:30Z); the failed run is a gap, not a value.
        self.assertEqual([(p["commit"], p["value"]) for p in largest], [("c1", 2.0), ("c0", 9.0), ("c2", None)])
        anchor = next(s for s in hp3["series"] if s["name"] == "Anchor A")["points"]
        self.assertEqual([p["value"] for p in anchor if p["value"] is not None], [5.0])
        stiffness = next(c for c in accuracy if c["id"] == "accuracy-stiffness")
        self.assertEqual([s["name"] for s in stiffness["series"]], ["HP3"])
        self.assertEqual(next(c for c in speed if c["id"] == "speed-total")["series"][0]["points"][0]["value"], 10.0)

    def test_rejected_autocal_is_a_labelled_gap_even_when_no_fit_has_passed(self):
        from physics_dashboard_html import line_chart
        from physics_progress import autocal_charts
        machine = 'hangprinter_3_hyst_stickslip'
        rejected = dict(machine=machine, status='rejected', date='2026-12-29T10:00:00Z', commit='c2',
                        observation_protocol='hardware-v1', rejected_fit_mm=dict(
                            uncertainty=1.049, prediction=.0557, coordinate_error=.612))
        good = dict(rejected, commit='c1', date='2026-12-28T10:00:00Z', status='ok', accuracy_mm=.6, total_sim_s=60)
        alone = next(c for c in autocal_charts([rejected])[0] if c['id'] == 'accuracy-' + machine)
        self.assertIn('Calibration rejected', line_chart(alone, 'r'))
        accuracy, robustness, speed = autocal_charts([good, rejected])
        for charts, name in [(accuracy, 'accuracy-' + machine), (robustness, 'robustness-autocal-anchors'),
                             (speed, 'speed-total')]:
            chart = next(c for c in charts if c['id'] == name)
            gap = chart['series'][0]['points'][-1]
            self.assertIsNone(gap['value'])
            self.assertEqual(gap['status'], 'rejected')
            self.assertIn('1.0490', gap['note'])
            html = line_chart(chart, 'r')
            self.assertIn('band rejected', html)
            self.assertIn('Calibration rejected before application', html)

    def test_chart_clips_outliers_hides_dev_layers_and_escapes_names(self):
        from physics_dashboard_html import line_chart
        from physics_progress import chart, point
        points = [point(f"2026-12-{d:02d}T10:00:00+00:00", f"{d:040d}", 1.0 + d / 100) for d in range(1, 12)]
        points.append(point("2026-12-12T10:00:00+00:00", "f" * 40, 1500.0))
        spec = chart("x", "Title", "mm", {"<b>series</b>": points, "Flex compensation dev": points[:3]},
                     hidden={"Flex compensation dev"})
        html = line_chart(spec, "https://example.invalid")
        self.assertIn("1 value above the axis", html)
        self.assertIn('aria-pressed="false"', html)
        self.assertIn('class="series off"', html)
        self.assertNotIn("<b>series</b>", html)
        self.assertIn("1500", html)
        self.assertIn("No measurements recorded yet", line_chart(chart("y", "Empty", "mm", {}), "r"))

    def test_autocal_speed_and_accuracy_include_every_benchmark_case(self):
        from autocal.tools.benchmark_history import MACHINES
        from physics_dashboard_html import line_chart
        from physics_progress import autocal_charts, label

        base = dict(status="ok", accuracy_mm=3.0, total_sim_s=3000, convergence_sim_s=2900,
                    wall_s=420, sweeps=6, line_stiffness={"error_pct": 5})
        rows = [dict(base, machine=machine, commit="old", date="2026-12-09T00:00:00Z")
                for machine in MACHINES]
        rows.extend(dict(base, machine=machine, commit="new", date="2026-12-11T00:00:00Z",
                         total_sim_s=5700, convergence_sim_s=None, wall_s=720, sweeps=16, points=96)
                    for machine in MACHINES)
        accuracy, _, speed = autocal_charts(rows)
        names = [label(machine) for machine in MACHINES]
        self.assertEqual([chart["id"].removeprefix("accuracy-") for chart in accuracy[:-1]], list(MACHINES))
        self.assertEqual([series["name"] for series in accuracy[-1]["series"]], names)
        readings = {"speed-total": [50, 95], "speed-converged": [2900 / 60, None],
                    "speed-wall": [7, 12], "speed-sweeps": [6, 16], "speed-points": [None, 96]}
        self.assertEqual({chart["id"] for chart in speed}, readings.keys())
        for chart in speed:
            with self.subTest(chart=chart["id"]):
                self.assertEqual([series["name"] for series in chart["series"]], names)
                for series in chart["series"]:
                    self.assertFalse(series["hidden"])
                    self.assertEqual([p["value"] for p in series["points"]], readings[chart["id"]])
                html = line_chart(chart, "https://example.invalid")
                self.assertEqual(html.count('aria-pressed="true"'), len(MACHINES))
                self.assertIn("HP3 stress", html)
                self.assertIn("HP5r stress", html)

    def test_summary_keeps_revisions_when_the_first_member_is_missing(self):
        from physics_progress import mean_points, point, protocol_events

        baseline = point("2026-12-09T00:00:00Z", "old", 2, protocol="a")
        incomplete = point("2026-12-10T00:00:00Z", "partial", 3, protocol="a")
        later = point("2026-12-11T00:00:00Z", "new", 4, protocol="b")
        protocols = {"a": {"step": 1}, "b": {"step": 2}}
        summary = mean_points([[baseline, later], [baseline, incomplete, later]], ["A", "B"], protocols)
        self.assertEqual([(p["commit"], p["value"], p["status"]) for p in summary],
                         [("old", 2, "ok"), ("partial", None, "unavailable"), ("new", 4, "ok")])
        events = protocol_events([{"name": "Mean", "points": summary}], protocols)
        self.assertEqual([event["commit"] for event in events], ["new"])


class ReviewRegressionTests(unittest.TestCase):
    """Protocol identity, explicit gaps, robustness fingerprints and viewer placement."""

    def test_protocols_never_share_a_line(self):
        from physics_progress import measurement_charts
        from physics_dashboard_html import line_chart
        data = load_registry(ROOT)
        protocols = {"f1": {"inputs_sha256": {"scripts/measure.mjs": "a" * 64}},
                     "f2": {"inputs_sha256": {"scripts/measure.mjs": "b" * 64}}}
        rows = []
        for i, (fp, value) in enumerate((("f1", 30.0), ("f1", 29.0), ("f2", 20.0), ("f2", 19.0))):
            rows.append(dict(metric="iso9283-circpath", series="20_Std_Load13900", commit=f"{i:040d}", value=value,
                             status="passed", fingerprint=fp * 32, protocol=protocols[fp],
                             date=f"2026-12-0{i + 1}T00:00:00+00:00"))
        # Two protocols on one commit: the chart shows one and names the other's value.
        rows.append(dict(rows[2], commit=rows[1]["commit"], date=rows[1]["date"], value=21.0))
        charts = {c["id"]: c for c in measurement_charts(dict(data, history=rows), "iso9283", lambda c: None)}
        chart = charts["iso9283-circpath"]
        series = next(s for s in chart["series"] if s["name"] == "13.9 kg, standard preload")
        chart = dict(chart, series=[series])
        self.assertEqual([p["value"] for p in series["points"]], [30.0, 21.0, 20.0, 19.0])
        self.assertIn("another protocol measured 29", series["points"][1]["note"])
        (event,) = chart["events"]
        self.assertEqual(event["commit"], rows[1]["commit"])
        self.assertIn("measure.mjs differs", event["text"])
        html = line_chart(chart, "https://example.invalid")
        path = html.split('<path class="line" ', 1)[1].split('d="', 1)[1].split('"', 1)[0]
        self.assertEqual(path.count("M"), 2)
        self.assertIn('class="event"', html)
        self.assertIn("protocol changed", html)

    def test_successful_runs_without_a_value_are_explained_gaps(self):
        from physics_progress import autocal_charts
        base = dict(machine="hangprinter_4", status="ok", accuracy_mm=1.0, total_sim_s=600, convergence_sim_s=300)
        rows = [dict(base, commit="c1", date="2026-12-01T00:00:00+00:00"),
                dict(base, commit="c2", date="2026-12-02T00:00:00+00:00", convergence_sim_s=None,
                     anchor_errors_mm={"A": [0, 0, 1.0]}),
                dict(base, commit="c3", date="2026-12-03T00:00:00+00:00", status="timeout"),
                dict(base, commit="c4", date="2026-12-04T00:00:00+00:00", line_stiffness={"error_pct": -1.0})]
        accuracy, _, speed = autocal_charts(rows)
        converged = next(c for c in speed if c["id"] == "speed-converged")["series"][0]["points"]
        self.assertEqual([(p["commit"], p["status"]) for p in converged],
                         [("c1", "ok"), ("c2", "unavailable"), ("c3", "error"), ("c4", "ok")])
        self.assertIn("never reached 2 mm", converged[1]["note"])
        self.assertIn("timeout", converged[2]["note"])
        stiffness = next(c for c in accuracy if c["id"] == "accuracy-stiffness")["series"][0]["points"]
        self.assertEqual([p["note"] for p in stiffness[:2]], [
            "not scored: before the per-parameter scorer and not backfilled",
            "autocal left M666 S at its configured value"])

    def test_robustness_protocol_covers_dataset_truth_and_limit(self):
        import collect_physics_measurements as collect
        from autocal.tools.robustness_cases import LIMIT_MM, TRUTH, dataset_path
        rows = list(collect.robustness_observations({}, ROOT))
        row = next(r for r in rows if r["metric"] == "robustness-disturbed" and r["series"] == "hangprinter_4")
        protocol = row["protocol"]
        self.assertIn(dataset_path("disturbed", "hangprinter_4"), protocol["inputs_sha256"])
        self.assertEqual(protocol["truth_mm"], TRUTH["hangprinter_4"])
        self.assertEqual(protocol["limit_mm"], LIMIT_MM["hangprinter_4"])
        self.assertTrue(protocol["acceptance"])
        other = next(r for r in rows if r["metric"] == "robustness-disturbed" and r["series"] == "hangprinter_3")
        self.assertNotEqual(collect.fingerprint(protocol), collect.fingerprint(other["protocol"]))

    def test_rewritten_history_retains_archived_chart_labels(self):
        from unittest.mock import patch
        import physics_progress as progress

        old = "a" * 40
        day = "2026-12-01T10:00:00+00:00"
        sections = [{"charts": [{"series": [{"points": [{"commit": old}]}]}]}]
        missing = subprocess.CalledProcessError(1, ["git", "show"])
        with patch.object(progress, "_archived_labels", return_value=({old: day}, {old: "Original"})), \
                patch.object(progress, "commit_info", return_value={}), \
                patch.object(progress, "_git", side_effect=missing):
            self.assertEqual(progress.commit_subjects(ROOT, sections), {old: "Original"})
            self.assertEqual(progress.commit_dates(ROOT)(old), day)

    def test_backfill_completeness_is_per_observation_and_protocol(self):
        import backfill_physics_measurements as backfill
        commit = "c" * 40
        expected = backfill.expected("iso9283", "rebuilt")
        rows = [dict(metric=m, series=s, fingerprint=f, commit=commit, status="passed") for m, s, f in expected]
        self.assertFalse(backfill.missing(rows, commit, "iso9283", "rebuilt"))
        rows[0]["status"] = "error"
        self.assertEqual(len(backfill.missing(rows, commit, "iso9283", "rebuilt")), 1)
        # Another protocol (committed WebAssembly) is measured separately.
        self.assertEqual(backfill.missing(rows, commit, "iso9283", "committed"),
                         backfill.expected("iso9283", "committed"))

    def test_degenerate_charts_still_render(self):
        from physics_dashboard_html import line_chart
        from physics_progress import chart, point
        day = "2026-12-0{}T00:00:00+00:00".format
        # A log axis over identical values.
        flat = chart("a", "A", "mm", {"S": [point(day(1), "1" * 40, 1.0), point(day(2), "2" * 40, 1.0)]}, scale="log")
        self.assertIn("<svg", line_chart(flat, "r"))
        from physics_dashboard_html import _log_ticks
        tiny = _log_ticks(1e-13, 1.0)
        self.assertTrue(all(t > 0 for t in tiny) and tiny[0] <= 1e-13 and tiny[-1] >= 1.0)
        # A series whose only point is cropped as a leading failure.
        cropped = chart("b", "B", "min", {"HP3": [point(day(1), "1" * 40, None, "error", "timeout")],
                                          "HP4": [point(day(2), "2" * 40, 5.0), point(day(3), "3" * 40, 6.0)]})
        html = line_chart(cropped, "r")
        self.assertIn('<span class="now">failed</span>', html)
        # One plotted revision keeps the CSV payload without a plot.
        single = chart("c", "C", "mm", {"S": [point(day(1), "1" * 40, None, "error", "x"), point(day(2), "2" * 40, 3.0)]})
        html = line_chart(single, "r")
        self.assertNotIn("<svg", html)
        self.assertIn('"all":', html)

    def test_package_metrics_are_a_scorecard_by_work_package(self):
        from physics_dashboard_html import package_metrics
        data = load_registry(ROOT)
        sag = [dict(metric="payload-sag", series="S", commit=f"{i:040d}", value=49.8, status="passed", attempt=str(i),
                    source="src/wasm/cable_solver/tests/darus4614_copacabana.rs", protocol={"t": 1},
                    fingerprint="f" * 64, experiment_fingerprint=f"{i:064d}") for i in range(3)]
        html = package_metrics(dict(data, history=data["history"] + sag), "r", lambda p: p,
                               lambda ids: "", {})
        self.assertEqual(html.count('class="pkg-group"'), 6)
        self.assertIn("Not measured yet", html)
        self.assertIn("CI, every commit", html)
        self.assertIn("· 3 revisions", html)
        self.assertIn("over limit", html)
        self.assertEqual(html.count('id="metric-'), len([m for m in data["metrics"] if not m.get("track")]))

    def test_progress_plots_follow_package_metrics_in_one_viewer(self):
        from generate_physics_dashboard import REPO, render
        html = render(load_registry(ROOT), REPO, "../")
        self.assertLess(html.index('id="benchmarks"'), html.index('id="plots"'))
        self.assertEqual(html.count('class="plot-app"'), 1)
        self.assertEqual(html.count('role="tab"'), 5)
        menu = json.loads(html.split('<script type="application/json" id="plot-menu">', 1)[1].split("</script>", 1)[0])
        self.assertEqual([c["id"] for c in menu], ["iso9283", "coverage", "accuracy", "robustness", "speed"])
        self.assertEqual(menu[1]["plots"][0]["label"], "Phenomena modelled per layer")


class AttemptPrecedenceTests(unittest.TestCase):
    def rows(self):
        base = dict(metric="iso9283-circpath", series="20_Std_Load13900", commit="1" * 40, fingerprint="f" * 64,
                    date="2026-12-01T00:00:00+00:00")
        return base

    def chosen(self, history):
        from physics_progress import measurement_charts
        data = load_registry(ROOT)
        chart = next(c for c in measurement_charts(dict(data, history=history), "iso9283", lambda c: None)
                     if c["id"] == "iso9283-circpath")
        series = next(s for s in chart["series"] if s["name"] == "13.9 kg, standard preload")
        (point,) = series["points"]
        return series, point

    def test_payload_lines_average_their_runs_and_hide_each_run(self):
        from physics_progress import measurement_charts
        from physics_dashboard_html import line_chart
        base = self.rows()
        runs = ["20_Std_Load13900", "40_Apc_Load13900_V25", "41_Apc_Load13900_V50", "42_Apc_Load13900_V75"]
        history = [dict(base, series=name, value=20.0 + i, status="passed") for i, name in enumerate(runs)]
        history.append(dict(base, series="10_Std_Load29100", value=30.0, status="passed"))
        data = load_registry(ROOT)
        chart = next(c for c in measurement_charts(dict(data, history=history), "iso9283", lambda c: None)
                     if c["id"] == "iso9283-circpath")
        series = {s["name"]: s for s in chart["series"]}
        self.assertEqual(list(series)[:2], ["13.9 kg payload", "29.1 kg payload"])
        self.assertEqual(series["13.9 kg payload"]["points"][0]["value"], 21.5)
        heavy = series["29.1 kg payload"]["points"][0]
        self.assertIsNone(heavy["value"])
        self.assertEqual(heavy["note"], "3 of 4 runs have no value")
        run = series["13.9 kg, adaptive preload 50 %"]
        self.assertTrue(run["hidden"] and run["detail"])
        self.assertEqual(run["colour"], series["13.9 kg payload"]["colour"])
        self.assertFalse(series["13.9 kg payload"]["hidden"])
        html = line_chart(chart, "https://example.invalid")
        legend, more = html.split('<details class="more">', 1)
        self.assertIn("13.9 kg payload", legend)
        self.assertNotIn("adaptive preload", legend)
        self.assertIn("Show each run · 5", more)

    def test_payload_line_breaks_when_any_run_changes_protocol(self):
        from physics_progress import measurement_charts
        runs = ["20_Std_Load13900", "40_Apc_Load13900_V25", "41_Apc_Load13900_V50", "42_Apc_Load13900_V75"]
        history = []
        for i in range(2):
            for name in runs:
                # Only the second run's solver input changes on the later revision.
                digest = ("b" if i and name == runs[1] else "a") * 64
                history.append(dict(metric="iso9283-circpath", series=name, commit=f"{i:040d}", value=25.0,
                                    status="passed", fingerprint=f"{name}{digest}",
                                    protocol={"inputs_sha256": {"solver.wasm": digest}},
                                    date=f"2026-12-0{i + 1}T00:00:00+00:00"))
        data = load_registry(ROOT)
        chart = next(c for c in measurement_charts(dict(data, history=history), "iso9283", lambda c: None)
                     if c["id"] == "iso9283-circpath")
        light = next(s for s in chart["series"] if s["name"] == "13.9 kg payload")
        first, second = (p["protocol"] for p in light["points"])
        self.assertNotEqual(first, second)
        (event,) = chart["events"]
        self.assertIn("solver.wasm", event["text"])

    def test_successful_retry_wins_regardless_of_order(self):
        base = self.rows()
        failed = dict(base, attempt="A", value=None, status="error", detail="crashed", recorded_at="2026-12-02T00:00:00+00:00")
        retry = dict(base, attempt="B", value=25.0, status="passed", recorded_at="2026-12-03T00:00:00+00:00")
        for history in ([failed, retry], [retry, failed]):
            _, point = self.chosen(history)
            self.assertEqual(point["value"], 25.0)
            self.assertIn("1 other failed attempt", point["note"])
        newer = dict(retry, attempt="C", value=24.0, recorded_at="2026-12-04T00:00:00+00:00")
        self.assertEqual(self.chosen([newer, retry])[1]["value"], 24.0)

    def test_a_protocol_that_never_measured_stays_visible(self):
        from physics_dashboard_html import line_chart
        base = self.rows()
        ok = dict(base, value=25.0, status="passed")
        crashed = [dict(base, commit=c * 40, fingerprint="e" * 64, value=None, status="error", detail="crash",
                        date=f"2026-12-0{i + 2}T00:00:00+00:00") for i, c in enumerate("23")]
        from physics_progress import measurement_charts
        data = load_registry(ROOT)
        chart = next(c for c in measurement_charts(dict(data, history=[ok, *crashed]), "iso9283", lambda c: None)
                     if c["id"] == "iso9283-circpath")
        html = line_chart(chart, "r")
        legend = html.split('<div class="legend">', 1)[1].split("</div>", 1)[0]
        self.assertIn('<span class="now">failed</span>', legend)
        self.assertIn("Runs failed", html)
        self.assertIn('title="crash"', html)

    def test_records_carry_their_time(self):
        from collect_physics_measurements import record
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        history = Path(directory.name) / "h.json"
        record("sag", Path(directory.name) / "missing.json", history, exit_code=1, commit="2" * 40,
               attempt="x", date="2026-12-01T00:00:00+00:00")
        rows = json.loads(history.read_text())
        self.assertTrue(all(row["recorded_at"] for row in rows))
        load_registry(ROOT, additional=history)

    def test_plot_titles_and_notes_enforce_plain_length_bounds(self):
        import shutil
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        copy = Path(directory.name) / "repo"
        shutil.copytree(ROOT / "physics", copy / "physics")
        for name in ("PHYSICS.md", "PHYSICS_implementation_map.md"):
            shutil.copyfile(ROOT / name, copy / name)
        ev_path = copy / "physics/evidence.json"
        ev = json.loads(ev_path.read_text())
        for s in ev["sources"]:
            target = copy / s["path"]
            target.parent.mkdir(parents=True, exist_ok=True)
            if not target.exists():
                target.write_text("placeholder\n")
        st = json.loads((copy / "physics/status.json").read_text())
        for p in st["packages"]:
            for t in p["tests"]:
                target = copy / t
                target.parent.mkdir(parents=True, exist_ok=True)
                if not target.exists():
                    target.write_text("placeholder\n")
        ev["metrics"][0]["note"] = "x" * 281
        ev_path.write_text(json.dumps(ev))
        with self.assertRaisesRegex(ValueError, "human-facing plot notes"):
            load_registry(copy)

    def test_generated_implementation_map_matches_structured_data_and_detects_drift(self):
        from generate_physics_map import main as map_main, render_map
        self.assertEqual(map_main(["--check", "--root", str(ROOT)]), 0)
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        copy = Path(directory.name) / "repo"
        shutil.copytree(ROOT / "physics", copy / "physics")
        shutil.copyfile(ROOT / "PHYSICS.md", copy / "PHYSICS.md")
        (copy / "PHYSICS_implementation_map.md").write_text(render_map(copy), encoding="utf-8")
        self.assertEqual(map_main(["--check", "--root", str(copy)]), 0)
        (copy / "PHYSICS_implementation_map.md").write_text("stale hand edit\n", encoding="utf-8")
        self.assertEqual(map_main(["--check", "--root", str(copy)]), 1)
