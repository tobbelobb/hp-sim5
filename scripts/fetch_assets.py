#!/usr/bin/env python3
"""Fetch and verify externalized bulk assets from content-addressed storage.

Modeled on ai_docs/externally_captured_reference_data/fetch_darus.py:
- Reads SHA-256 pinned entries from assets/manifest.json.
- Supports public HTTPS archives (GitHub Releases) and Google Drive archives
  (gdrive://hp-sim5-artifacts via hp_sim5_sim.storage).
- Verifies every archive and extracted file against its recorded SHA-256 digest.

Examples:
  .venv/bin/python scripts/fetch_assets.py --group ci
  .venv/bin/python scripts/fetch_assets.py --group commands
  .venv/bin/python scripts/fetch_assets.py --group research-raw --filter session-2026-12-08
  .venv/bin/python scripts/fetch_assets.py --check --group ci
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import tarfile
import tempfile
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
MANIFEST_PATH = ROOT / "assets" / "manifest.json"
GROUP_ALIASES = {
    "commands": ("rrf-can", "mcu"),
    "all-public": ("ci", "rrf-can", "mcu"),
}


def sha256_file(path: Path, chunk_bytes: int = 1024 * 1024) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        while chunk := fh.read(chunk_bytes):
            h.update(chunk)
    return h.hexdigest()


def load_manifest(path: Path = MANIFEST_PATH) -> dict:
    if not path.is_file():
        raise FileNotFoundError(f"Asset manifest not found: {path}")
    return json.loads(path.read_text(encoding="utf-8"))


def expand_groups(requested: list[str], available: dict) -> list[str]:
    if not requested:
        return ["ci"]
    out: list[str] = []
    for name in requested:
        if name == "all":
            for key in available:
                if key not in out:
                    out.append(key)
            continue
        targets = GROUP_ALIASES.get(name, (name,))
        for target in targets:
            if target not in available:
                known = ", ".join(sorted([*available, *GROUP_ALIASES, "all"]))
                raise ValueError(f"Unknown asset group {target!r}; choose from: {known}")
            if target not in out:
                out.append(target)
    return out


def _entry_files(entry: dict, filter_substr: str | None) -> list[dict]:
    files = entry.get("files") or []
    if not filter_substr:
        return files
    needle = filter_substr.lower()
    return [item for item in files if needle in item["path"].lower()]


def _files_present_and_valid(root: Path, files: list[dict]) -> tuple[int, list[str]]:
    valid = 0
    missing_or_bad: list[str] = []
    for item in files:
        target = root / item["path"]
        if not target.is_file():
            missing_or_bad.append(item["path"])
            continue
        if target.stat().st_size != item["size"] or sha256_file(target) != item["sha256"]:
            missing_or_bad.append(item["path"])
            continue
        valid += 1
    return valid, missing_or_bad


def _download_https(url: str, dest: Path, expected_sha256: str, expected_size: int) -> None:
    tmp = dest.with_name(dest.name + ".download")
    headers = {"User-Agent": "hp-sim5-fetch-assets/1.0"}
    for attempt in range(5):
        try:
            h = hashlib.sha256()
            req = urllib.request.Request(url, headers=headers)
            with urllib.request.urlopen(req, timeout=180) as resp, tmp.open("wb") as out:
                while chunk := resp.read(1024 * 1024):
                    out.write(chunk)
                    h.update(chunk)
            if tmp.stat().st_size != expected_size or h.hexdigest() != expected_sha256:
                raise ValueError(
                    f"Archive digest mismatch for {url}: "
                    f"size {tmp.stat().st_size} vs {expected_size}, sha256 {h.hexdigest()} vs {expected_sha256}"
                )
            os.replace(tmp, dest)
            return
        except (OSError, ValueError) as exc:
            tmp.unlink(missing_ok=True)
            if attempt == 4:
                raise
            print(f"Retrying {url} ({attempt + 1}/5): {exc}", flush=True)
            time.sleep(2 ** attempt)


def _download_gdrive(store_uri: str, experiment_id: str, rel_path: str, dest: Path, expected_sha256: str) -> None:
    sys.path.insert(0, str(ROOT / "src" / "python"))
    from hp_sim5_sim.storage import store_from_uri

    store = store_from_uri(store_uri)
    store.get_file(experiment_id, rel_path, dest)
    actual = sha256_file(dest)
    if actual != expected_sha256:
        dest.unlink(missing_ok=True)
        raise ValueError(f"Drive archive digest mismatch: {actual} vs {expected_sha256}")


def _archive_members(tf, root, wanted_paths, filter_substr, expected_count):
    root = root.resolve()
    members = {}
    for member in tf:
        if member.isdir():
            continue
        path = Path(member.name)
        if path.is_absolute() or ".." in path.parts or path.as_posix() in members:
            raise ValueError(f"Unsafe or duplicate archive path: {member.name}")
        if not member.isfile() and not member.issym():
            raise ValueError(f"Unexpected archive entry: {member.name}")
        members[path.as_posix()] = member
    if expected_count is not None and len(members) != expected_count:
        raise ValueError(f"Expected {expected_count} files, found {len(members)}")
    selected = {name for name in members if not filter_substr or filter_substr.lower() in name.lower()}
    if wanted_paths is not None:
        selected &= wanted_paths
    # The research archive has a script alias. Only allow a link to a sibling
    # regular file in this same archive, and restore it even for a filtered run.
    for name in list(selected):
        member = members[name]
        if member.issym():
            link = member.linkname
            sibling = (Path(name).parent / link).as_posix()
            if Path(link).name != link or sibling not in members or not members[sibling].isfile():
                raise ValueError(f"Unsafe archive link: {name}")
            selected.add(sibling)
    for name, member in members.items():
        if name in selected:
            target = root / name
            if target.parent.resolve() != target.parent:
                raise ValueError(f"Refusing to follow symlink in {target}")
            yield member, target


def _process_archive(archive_path, root, wanted_paths, filter_substr, expected_count, *, force=False, check=False):
    """Compare or restore files from a digest-verified archive, preserving local work."""
    count = 0
    with tarfile.open(archive_path, "r:gz") as tf:
        for member, target in _archive_members(tf, root, wanted_paths, filter_substr, expected_count):
            count += 1
            if member.issym():
                matches = target.is_symlink() and os.readlink(target) == member.linkname
            else:
                matches = target.is_file() and not target.is_symlink() and target.stat().st_size == member.size
                if matches and not force:
                    with tf.extractfile(member) as src:
                        matches = hashlib.file_digest(src, "sha256").hexdigest() == sha256_file(target)
            if matches and not force:
                if member.isfile() and member.mode & 0o111 and not target.stat().st_mode & 0o111:
                    if check:
                        raise ValueError(f"Missing executable permission: {target}")
                    # Older restores copied script bytes without the executable bit.
                    target.chmod(target.stat().st_mode | 0o100)
                continue
            if check:
                raise ValueError(f"Missing or different: {target}")
            if not force and (target.exists() or target.is_symlink()):
                raise FileExistsError(f"Local changes in {target}. Back them up before using --force.")
            target.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
                staged = Path(tmp) / "asset"
                if member.issym():
                    staged.symlink_to(member.linkname)
                else:
                    with tf.extractfile(member) as src, staged.open("wb") as out:
                        shutil.copyfileobj(src, out, length=1024 * 1024)
                    staged.chmod(0o755 if member.mode & 0o111 else 0o644)
                os.replace(staged, target)
    return count


def fetch_group(
    name: str,
    entry: dict,
    *,
    root: Path = ROOT,
    filter_substr: str | None = None,
    cache_dir: Path | None = None,
    force: bool = False,
) -> int:
    has_file_list = bool(entry.get("files"))
    files = _entry_files(entry, filter_substr)
    if has_file_list and not files and filter_substr:
        print(f"[{name}] no files match filter {filter_substr!r}", flush=True)
        return 0

    if not force and files:
        valid, missing = _files_present_and_valid(root, files)
        if not missing:
            print(f"[{name}] already verified ({valid} files)", flush=True)
            return valid
        print(f"[{name}] {len(missing)}/{len(files)} files missing or outdated", flush=True)

    archive_name = entry["archive_name"]
    expected_sha = entry["sha256"]
    expected_size = entry["size"]
    source = entry["source"]

    tmp_parent = cache_dir if cache_dir else (Path.home() / ".cache" / "hp-sim5-assets")
    tmp_parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=f"hp-assets-{name}-", dir=tmp_parent) as tmp_dir:
        archive_path = (cache_dir / archive_name) if cache_dir else (Path(tmp_dir) / archive_name)
        archive_path.parent.mkdir(parents=True, exist_ok=True)
        if archive_path.is_file() and archive_path.stat().st_size == expected_size and sha256_file(archive_path) == expected_sha:
            print(f"[{name}] using cached {archive_name}", flush=True)
        elif source["type"] == "https":
            print(f"[{name}] downloading {archive_name} ({expected_size / (1024 * 1024):.1f} MiB)...", flush=True)
            _download_https(source["url"], archive_path, expected_sha, expected_size)
        elif source["type"] == "gdrive":
            print(f"[{name}] fetching {archive_name} from {source['store_uri']} ({expected_size / (1024 * 1024):.1f} MiB)...", flush=True)
            _download_gdrive(source["store_uri"], source["experiment_id"], source["rel_path"], archive_path, expected_sha)
        else:
            raise ValueError(f"Unsupported asset source type: {source['type']!r}")

        wanted = {item["path"] for item in files} if has_file_list else None
        count = _process_archive(archive_path, root, wanted, filter_substr, entry.get("file_count"), force=force)

    if files:
        valid, missing = _files_present_and_valid(root, files)
        if missing:
            raise RuntimeError(f"[{name}] post-extract verification failed for {len(missing)} files (e.g. {missing[0]})")
        print(f"[{name}] restored and verified {valid} files", flush=True)
    else:
        print(f"[{name}] extracted {count} files", flush=True)
    return count


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--manifest", type=Path, default=MANIFEST_PATH, help="Path to assets/manifest.json")
    parser.add_argument("--group", "-g", action="append", default=[],
                        help="Asset group to fetch (repeatable; default: ci). Aliases: commands, all-public, all.")
    parser.add_argument("--filter", help="Extract only files whose path contains this substring")
    parser.add_argument("--cache-dir", type=Path, help="Optional directory to cache downloaded archives")
    parser.add_argument("--force", action="store_true", help="Replace local files, including modified ones")
    parser.add_argument("--check", action="store_true", help="Verify local files against manifest without downloading")
    parser.add_argument("--list", action="store_true", help="List available asset groups and local presence")
    args = parser.parse_args(argv)

    manifest = load_manifest(args.manifest)
    groups_map = manifest.get("groups", {})

    if args.list:
        for name, entry in groups_map.items():
            files = entry.get("files") or []
            mb = entry["size"] / (1024 * 1024)
            if files:
                valid, _ = _files_present_and_valid(ROOT, files)
                status = f"{valid:4d}/{len(files):<4d} present"
            else:
                count = entry.get("file_count", 0)
                status = f"archive ({count} files)"
            print(f"{name:16s} {entry['source']['type']:6s} {mb:7.1f} MiB  {status:22s} {entry.get('description', '')}")
        return 0

    selected = expand_groups(args.group, groups_map)

    total = 0
    for name in selected:
        entry = groups_map[name]
        if not args.check:
            total += fetch_group(name, entry, root=ROOT, filter_substr=args.filter,
                                 cache_dir=args.cache_dir, force=args.force)
        elif entry.get("files"):
            files = _entry_files(entry, args.filter)
            valid, missing = _files_present_and_valid(ROOT, files)
            if missing:
                raise ValueError(f"[{name}] {len(missing)} missing or different, including {missing[0]}")
            if valid:
                print(f"[{name}] {valid} verified")
            total += valid
        else:
            if not args.cache_dir:
                raise ValueError(f"[{name}] offline verification requires --cache-dir with {entry['archive_name']}")
            archive = args.cache_dir / entry["archive_name"]
            if archive.stat().st_size != entry["size"] or sha256_file(archive) != entry["sha256"]:
                raise ValueError(f"Invalid cached archive: {archive}")
            count = _process_archive(archive, ROOT, None, args.filter, entry["file_count"], check=True)
            if count:
                print(f"[{name}] {count} verified")
            total += count
    if not total:
        raise ValueError(f"No files matched the requested groups and filter {args.filter!r}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, tarfile.TarError) as error:
        sys.exit(f"Asset restore: {error}")
