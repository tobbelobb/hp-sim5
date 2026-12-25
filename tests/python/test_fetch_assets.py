"""Offline regression tests for restoring the command and research archives."""
import hashlib
from io import BytesIO
import json
from pathlib import Path
import tarfile

import pytest

from scripts import fetch_assets as assets

ROOT = Path(__file__).resolve().parents[2]


def test_catalog_and_ci_use_the_same_pinned_commands():
    groups = assets.load_manifest()["groups"]
    commands = {f["path"]: f for key in ("rrf-can", "mcu") for f in groups[key]["files"]}
    for file in groups["ci"]["files"]:
        assert commands[file["path"]] == file
    catalog = json.loads((ROOT / "machines/catalog.json").read_text())
    for machine in catalog["machines"]:
        for outputs in machine["compiled_commands"].values():
            assert commands.keys() >= set(outputs.values())
        assert commands.keys() >= set(machine.get("reference_replay", {}).get("streams", {}).values())


def archive(tmp_path, name="run.py", alias="run.py"):
    path = tmp_path / "test.tar.gz"
    with tarfile.open(path, "w:gz") as tf:
        script = tarfile.TarInfo(name)
        script.size = 3
        script.mode = 0o755
        tf.addfile(script, BytesIO(b"run"))
        link = tarfile.TarInfo("alias.py")
        link.type = tarfile.SYMTYPE
        link.linkname = alias
        tf.addfile(link)
    return dict(archive_name=path.name, size=path.stat().st_size, source={},
                sha256=assets.sha256_file(path), file_count=2)


def test_archive_only_check_restores_alias_and_protects_edits(tmp_path, monkeypatch):
    root = tmp_path / "checkout"
    root.mkdir()
    entry = archive(tmp_path)
    monkeypatch.setattr(assets, "ROOT", root)
    monkeypatch.setattr(assets, "load_manifest", lambda _: {"groups": {"ci": entry}})
    args = ["--cache-dir", str(tmp_path), "--filter", "alias"]
    with pytest.raises(ValueError, match="requires --cache-dir"):
        assets.main(["--check"])
    assert assets.main(args) == 0
    assert (root / "alias.py").readlink() == Path("run.py")
    assert (root / "run.py").stat().st_mode & 0o111
    (root / "run.py").chmod(0o644)
    with pytest.raises(ValueError, match="executable"):
        assets.main([*args, "--check"])
    assert assets.main(args) == 0
    assert assets.main([*args, "--check"]) == 0
    (root / "run.py").write_bytes(b"new")
    with pytest.raises(ValueError, match="Missing or different"):
        assets.main([*args, "--check"])
    with pytest.raises(FileExistsError):
        assets.main(args)
    assert (root / "run.py").read_bytes() == b"new"
    assert assets.main([*args, "--force"]) == 0
    assert (root / "alias.py").read_bytes() == b"run"
    with pytest.raises(ValueError, match="No files matched"):
        assets.main(["--cache-dir", str(tmp_path), "--check", "--filter", "typo"])


@pytest.mark.parametrize("name,alias", [("../run.py", "run.py"), ("run.py", "../run.py")])
def test_archive_cannot_escape_checkout(tmp_path, name, alias):
    entry = archive(tmp_path, name, alias)
    with pytest.raises(ValueError, match="Unsafe"):
        assets.fetch_group("raw", entry, root=tmp_path / "checkout", cache_dir=tmp_path)
    assert not (tmp_path / "run.py").exists()


def test_indexed_archive_verifies_extracted_bytes(tmp_path):
    entry = archive(tmp_path)
    entry["files"] = [dict(path="run.py", size=3, sha256=hashlib.sha256(b"bad").hexdigest())]
    with pytest.raises(RuntimeError, match="verification failed"):
        assets.fetch_group("ci", entry, root=tmp_path / "checkout", cache_dir=tmp_path)


def test_backfill_recordings_are_available_from_ci():
    from scripts.backfill_physics_measurements import ISO_EXTRA

    paths = {f["path"] for f in assets.load_manifest()["groups"]["ci"]["files"]}
    catalog = json.loads((ROOT / "machines/catalog.json").read_text())
    for machine in catalog["machines"]:
        for path in machine.get("reference_replay", {}).get("streams", {}).values():
            assert path in paths and path in ISO_EXTRA
