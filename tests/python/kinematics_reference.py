"""Portable fixture inputs shared with the JS scene baker and Rust PhysicsWorld."""
import csv
import json
from pathlib import Path

FIXTURES = Path(__file__).resolve().parents[1] / "fixtures/kinematics"
MACHINE = json.loads((FIXTURES / "copacabana_plane_a.json").read_text())
with (FIXTURES / "rigid_poses.csv").open() as stream:
    POSES = [
        {"xyz_mm": [float(row[f"{axis}_mm"]) for axis in "xyz"],
         "relative_payout_mm": [float(row[f"payout_{axis}_mm"]) for axis in "ABCDEFGH"]}
        for row in csv.DictReader(stream)
    ]


def plane_a_targets():
    """Controller XYZ and winch targets, translated from XML origin to P0."""
    with (FIXTURES.parent / "reference_data/darus4614_planeA.csv").open() as stream:
        rows = [r for r in csv.DictReader(stream) if r["experiment"] == "20_Std_Load13900"]
    assert [r["pose"] for r in rows] == [f"P{i}" for i in range(6)]
    for row in rows:
        def delta_mm(column):
            return 1000 * (float(row[column]) - float(rows[0][column]))
        yield {"pose": row["pose"], "xyz_mm": [delta_mm(f"tar_{a}") for a in "xyz"],
               "relative_payout_mm": [delta_mm(f"xtar{i}") for i in range(8)]}
