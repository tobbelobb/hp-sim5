"""Reclaim unreferenced native addon generations under the physics build lock."""

from collections import defaultdict
from contextlib import closing, contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import sqlite3
import stat
import subprocess
import time
from urllib.parse import urlparse

STORES = (
    'src/wasm/cable_solver/target/native',
    'src/wasm/cable_solver/target/native-portable',
)
RUN_ROOTS = ('output', 'experiments', 'research/output', 'research/sessions',
             'research/archive', 'research-program/archive')
GENERATION = re.compile(r'\.physics-[a-zA-Z0-9]{6}')
PGO_STAGE = re.compile(r'pgo-[a-zA-Z0-9]{6}')
USER = re.compile(r'\.gc-user-([1-9][0-9]*)')
GRACE_SECONDS = 24 * 60 * 60
RETIREMENT = '.gc-unreferenced'
SWEEPING = '.gc-sweeping'
REMOVED_PREFIX = '.gc-removed-'
ARCHIVE_SCAN_SECONDS = 15


def git(root, *args):
    return subprocess.check_output(['git', '-C', root, *args], stderr=subprocess.PIPE)


def common_root(root):
    if (root / '.git').exists():
        common = git(root, 'rev-parse', '--path-format=absolute', '--git-common-dir')
        return Path(os.fsdecode(common.rstrip(b'\n'))).parent
    return root


def build_lock_path(root):
    # Match the original primary-checkout lock, including from raw worktrees.
    return common_root(root) / 'output/build-locks/physics.lock'


@contextmanager
def physics_build_lock(root):
    lock_path = build_lock_path(root)
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield lock


def worktrees(root):
    if not (root / '.git').exists():  # e.g. an unpacked Colab workspace
        return [root]
    records = git(root, 'worktree', 'list', '--porcelain', '-z').split(b'\0\0')
    return [
        Path(os.fsdecode(fields[0].removeprefix(b'worktree '))).resolve(strict=True)
        for record in records if record
        for fields in [record.split(b'\0')]
        if b'bare' not in fields and not any(field.startswith(b'prunable') for field in fields)
    ]


def entries(directory):
    try:
        return list(directory.iterdir())
    except FileNotFoundError:
        return []


def generation_paths(stores):
    for store in stores:
        for directory in entries(store):
            if not GENERATION.fullmatch(directory.name) or not stat.S_ISDIR(directory.lstat().st_mode):
                continue
            # A published generation contains a binary and metadata. Accept a
            # partial publication too, but leave unrelated directory layouts alone.
            if any(not stat.S_ISREG(file.lstat().st_mode)
                   or not (file.name in (RETIREMENT, SWEEPING) or USER.fullmatch(file.name)
                           or re.fullmatch(r'[^/]+\.node(?:\.json)?', file.name))
                   for file in entries(directory)):
                continue
            yield directory


def link_targets(paths):
    for path in paths:
        if path.is_symlink():
            try:
                yield path.resolve(strict=True)
            except (FileNotFoundError, RuntimeError):
                continue


def archive_roots(root, checkouts):
    roots = {checkout / relative for checkout in checkouts for relative in RUN_ROOTS}
    # The experiments subdirectory can also be linked to a local artifact store.
    roots.update(checkout / 'output/experiments' for checkout in checkouts)
    if session := os.environ.get('HP_SIM5_SESSION_DIR'):
        roots.add(Path(session))
    if store := os.environ.get('HP_SIM5_ARTIFACT_STORE'):
        uri = urlparse(store)
        if uri.scheme in ('', 'local', 'file'):
            roots.add(Path(uri.netloc + uri.path if uri.scheme else store) / 'experiments')
    # The launcher can place research sessions outside the checkout.
    for record in (common_root(root) / '.research-state/sessions').glob('*.json'):
        try:
            session = json.loads(record.read_text())
        except FileNotFoundError:
            continue
        if not isinstance(session, dict) or not isinstance(session.get('directory'), str):
            raise ValueError(f'Invalid research session record: {record}')
        roots.add(Path(session['directory']))
    return {path.expanduser().resolve() for path in roots}


def file_version(info):
    return ':'.join(str(value) for value in (info.st_dev, info.st_ino, info.st_size,
                                            info.st_mtime_ns, info.st_ctime_ns))


# The index stores all supported references, independent of the current
# deletion candidates. Consume each record once per version rather than
# searching its contents separately for every generation.
REFERENCE = re.compile(rb'\.physics-[a-zA-Z0-9]{6}|[0-9a-f]{64}|pgo-[a-zA-Z0-9]{6}/(?:instrumented|trained)\.node')
CHUNK_SIZE = 1024 * 1024
REFERENCE_OVERLAP = 63
RECORD_EXTENSIONS = {'.json', '.jsonl', '.log', '.md', '.txt', '.toml', '.yaml', '.yml'}


def record_references(index, path, info):
    key, version = os.fsencode(path), file_version(info)
    row = index.execute('SELECT offset, tail, refs FROM records WHERE path=? AND version=?',
                        (key, version)).fetchone()
    offset, tail, encoded = row or (0, b'', b'')
    if offset == -1:
        return encoded.split()
    refs = set(encoded.split())
    with path.open('rb') as stream:
        if file_version(os.fstat(stream.fileno())) != version:
            raise OSError(f'Archive record changed during cleanup: {path}')
        stream.seek(offset)
        while chunk := stream.read(CHUNK_SIZE):
            data = tail + chunk
            # Save the suffix for patterns that straddle a chunk boundary.
            last = max(0, len(data) - REFERENCE_OVERLAP)
            for match in REFERENCE.finditer(data):
                if match.start() < last:
                    refs.add(match[0])
            tail = data[last:]
            offset += len(chunk)
            index.execute('INSERT OR REPLACE INTO records VALUES (?,?,?,?,?)',
                          (key, version, offset, tail, b'\n'.join(sorted(refs))))
        refs.update(REFERENCE.findall(tail))
        if file_version(os.fstat(stream.fileno())) != version:
            raise OSError(f'Archive record changed during cleanup: {path}')
    index.execute('INSERT OR REPLACE INTO records VALUES (?,?,?,?,?)',
                  (key, version, -1, b'', b'\n'.join(sorted(refs))))
    return refs


def run_references(roots, tokens, protected, index):
    """Match immutable names and legacy digests in local run records."""
    visited = set()
    remaining = set(tokens) - protected
    by_token = defaultdict(set)
    for generation, needles in tokens.items():
        for needle in needles:
            by_token[needle].add(generation)

    pending = sorted(roots, key=lambda path: len(path.parts), reverse=True)
    while pending and remaining:
        directory = pending.pop()
        if directory in visited or any(GENERATION.fullmatch(path.name)
                                       for path in (directory, *directory.parents)):
            continue
        visited.add(directory)
        try:
            children = os.scandir(directory)
        except FileNotFoundError:
            continue
        with children:
            for entry in children:
                if not remaining:
                    return
                record = Path(entry.path)
                try:
                    if entry.is_symlink():
                        target = next(link_targets((record,)), None)
                        if target is None:
                            continue
                        targets = (target, *target.parents)
                        protected.update(targets)
                        remaining.difference_update(targets)
                        if entry.is_dir():
                            pending.append(target)
                            continue
                    elif entry.is_dir():
                        pending.append(record)
                        continue
                    if record.suffix.lower() not in RECORD_EXTENSIONS:
                        continue
                    info = entry.stat()
                    if stat.S_ISREG(info.st_mode):
                        for token in record_references(index, record, info):
                            matches = by_token.get(token, ())
                            protected.update(matches)
                            remaining.difference_update(matches)
                except FileNotFoundError:
                    # Run writers can replace these files atomically.
                    continue


def has_recent_user(generation):
    seen = False
    for path in generation.iterdir():
        if not (user := USER.fullmatch(path.name)):
            continue
        seen = True
        try:
            os.kill(int(user[1]), 0)
        except ProcessLookupError:
            # Start a new grace period after the process is observed to exit.
            path.unlink(missing_ok=True)
        except PermissionError:
            continue
    return seen


def reference_tokens(generation, index):
    tokens = {os.fsencode(generation.name)}
    for binary in generation.glob('*.node'):
        if PGO_STAGE.fullmatch(generation.parent.name):
            # Older records may point at the stage's private alias.
            tokens.add(os.fsencode(f'{generation.parent.name}/{binary.name}'))
        # Hash the bytes so older records still match if sidecar metadata is missing.
        key, version = os.fsencode(binary), file_version(binary.stat())
        row = index.execute('SELECT digest FROM binaries WHERE path=? AND version=?',
                            (key, version)).fetchone()
        if row is None:
            with binary.open('rb') as stream:
                if file_version(os.fstat(stream.fileno())) != version:
                    raise OSError(f'Native addon changed during cleanup: {binary}')
                digest = hashlib.sha256()
                while chunk := stream.read(CHUNK_SIZE):
                    digest.update(chunk)
                if file_version(os.fstat(stream.fileno())) != version:
                    raise OSError(f'Native addon changed during cleanup: {binary}')
            row = (digest.hexdigest().encode(),)
            index.execute('INSERT OR REPLACE INTO binaries VALUES (?,?,?)',
                          (key, version, row[0]))
        tokens.add(row[0])
    return tokens


@contextmanager
def archive_scan_timeout():
    def timeout(*_):
        raise TimeoutError('native cleanup exceeded its time budget')

    previous_handler = signal.signal(signal.SIGALRM, timeout)
    signal.setitimer(signal.ITIMER_REAL, ARCHIVE_SCAN_SECONDS)
    try:
        yield
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_handler)


def collect(root, *, now=None):
    """Mark new orphans, then sweep those still unreferenced after the grace period."""
    with archive_scan_timeout():
        db_path = build_lock_path(root).with_name('native-references.sqlite3')
        db_path.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(db_path)) as index:
            index.execute('CREATE TABLE IF NOT EXISTS records '
                          '(path BLOB PRIMARY KEY, version TEXT, offset INTEGER, tail BLOB, refs BLOB)')
            index.execute('CREATE TABLE IF NOT EXISTS binaries '
                          '(path BLOB PRIMARY KEY, version TEXT, digest BLOB)')
            try:
                return collect_indexed(root, index, now=now)
            finally:
                # Preserve completed records, partial reads and binary hashes
                # even if this build used its cleanup budget.
                index.commit()


def collect_indexed(root, index, *, now=None):
    now = time.time() if now is None else now
    checkouts = worktrees(root)
    stores = {checkout / store for checkout in checkouts for store in STORES}
    # A symlinked store may provide roots, but never expands the deletion scope.
    local_stores = {store for store in stores if store.resolve() == store}
    stages = {path for store in local_stores for path in entries(store)
              if PGO_STAGE.fullmatch(path.name) and stat.S_ISDIR(path.lstat().st_mode)}
    for store in local_stores | stages:
        for path in entries(store):
            if (path.name.startswith(REMOVED_PREFIX)
                    and GENERATION.fullmatch(path.name.removeprefix(REMOVED_PREFIX))
                    and stat.S_ISDIR(path.lstat().st_mode)):
                shutil.rmtree(path)
    candidates = set(generation_paths(local_stores | stages))
    if not candidates:
        return []

    protected = {ancestor for store in stores for target in link_targets(entries(store))
                 for ancestor in (target, *target.parents)}
    ready = {}
    for generation in candidates:
        marker = generation / RETIREMENT
        seal = generation / SWEEPING
        if seal.exists():
            # Recover a sweep interrupted before the atomic move.
            seal.replace(marker)
        if has_recent_user(generation) or generation in protected:
            marker.unlink(missing_ok=True)
            continue
        if not marker.exists():
            marker.touch(exist_ok=False)
            os.utime(marker, (now, now))
        elif now - marker.stat().st_mtime >= GRACE_SECONDS:
            ready[generation] = reference_tokens(generation, index)

    if not ready:
        return []
    run_references(archive_roots(root, checkouts), ready, protected, index)
    removed = []
    for generation in sorted(ready):
        if generation in protected:
            (generation / RETIREMENT).unlink(missing_ok=True)
            continue
        seal = (generation / RETIREMENT).replace(generation / SWEEPING)
        # A loader must create its marker before checking the seal. Any
        # loader that saw no seal is visible in this check.
        if has_recent_user(generation):
            seal.unlink()
            continue
        aliases = []
        if generation.parent in stages:
            # Preserve the profile and training metadata used by the final build.
            aliases = [alias for alias in entries(generation.parent)
                       if any(target == generation or generation in target.parents
                              for target in link_targets((alias,)))]
        # Keep the seal visible at the original path until it becomes
        # impossible to register there, even during recursive removal.
        retired = generation.rename(generation.with_name(f'{REMOVED_PREFIX}{generation.name}'))
        for alias in aliases:
            alias.unlink()
        for binary in retired.glob('*.node'):
            index.execute('DELETE FROM binaries WHERE path=?',
                          (os.fsencode(generation / binary.name),))
        shutil.rmtree(retired)
        removed.append(generation)
    return removed
