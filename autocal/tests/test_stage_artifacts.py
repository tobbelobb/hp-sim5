import json

import pytest

from autocal.active_learning import SweepConfig
from autocal.stage_artifacts import read_stage_artifact, write_stage_artifact


def test_joint_checkpoint_reads_both_format_versions(tmp_path):
    path = tmp_path / "joint.json"
    cfg = SweepConfig((0,), (100.,), 1, 2)
    write_stage_artifact(path, "joint_plan_result", {"plan": cfg})
    artifact = read_stage_artifact(path, expected_kind="joint_plan_result")
    assert artifact["format_version"] == 2
    assert artifact["payload"]["plan"] == cfg

    legacy = json.loads(path.read_text())
    legacy["format_version"] = 1
    path.write_text(json.dumps(legacy))
    assert read_stage_artifact(path, expected_kind="joint_plan_result")["payload"]["plan"] == cfg


def test_legacy_spool_checkpoint_points_to_its_source_revision(tmp_path):
    path = tmp_path / "legacy.json"
    path.write_text(json.dumps({
        "format_version": 1, "kind": "fit", "source_revision": "legacy-revision",
        "payload": {"params": {"$type": "SpoolModelParams", "value": {}}},
    }))
    with pytest.raises(ValueError, match=r"retired spool-fit parameters.*source_revision"):
        read_stage_artifact(path)
