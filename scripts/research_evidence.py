"""Back up one investigation to the current developer's artifact store."""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/python'), str(ROOT)]
from hp_sim5_research.archive import INVESTIGATION_DOCUMENTS, read_receipt
from hp_sim5_research.workspace import lock, write_json
from hp_sim5_sim.storage import store_from_uri
from scripts.fetch_assets import _process_archive, sha256_file

KEY = 'hpSim5.researchStore'
DEFAULT = 'gdrive://hp-sim5-research'
ARCHIVE = 'evidence.tar.gz'
RECEIPT = 'raw-evidence.json'
REPORTS = {*INVESTIGATION_DOCUMENTS, 'provenance.json', 'summary-metrics.json'}
SKIP = REPORTS | {RECEIPT, 'program.json', 'scratch', '__pycache__', 'node_modules',
                  'connection.json', 'attachment.json', 'session.json', 'launch.json', 'exit.json',
                  'runtime.log', 'viewer.log', 'events.jsonl', 'prompt.txt', 'manager-question.json',
                  'manager-answer.json', 'id_rsa', 'id_ed25519'}
HOOK = """#!/bin/sh
# hp-sim5 personal research backups
test -f scripts/research_evidence.py || exit 0
git diff --cached --quiet --diff-filter=ACMR -- research/output/ && exit 0
exec .venv/bin/python scripts/research_evidence.py staged
"""


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT)


def config(key, *options):
    result = subprocess.run(['git', 'config', *options, '--get', key], cwd=ROOT, capture_output=True)
    if result.returncode not in (0, 1):
        result.check_returncode()
    return result.stdout.decode().strip()


def configure(uri):
    hook = Path(os.fsdecode(git('rev-parse', '--path-format=absolute', '--git-common-dir')).strip()) / 'hooks/pre-commit'
    owned = not hook.is_symlink() and hook.is_file() and hook.read_text(errors='replace') == HOOK
    if not uri:
        if config(KEY, '--local'):
            git('config', '--local', '--unset', KEY)
        if owned:
            hook.unlink()
        return
    if not (uri.startswith('gdrive://') or uri.startswith('local:///')):
        raise ValueError('Specify a personal gdrive://FOLDER or local:///absolute/path')
    if config('core.hooksPath') or (not owned and (hook.exists() or hook.is_symlink())):
        raise ValueError(f'Existing hooks retained. Add the staged command to pre-commit and set git config --local {KEY} {uri}')
    if not owned:
        hook.parent.mkdir(exist_ok=True)
        with hook.open('x') as out:
            out.write(HOOK)
    hook.chmod(0o755)
    git('config', '--local', KEY, uri)
    print(f'Personal backups enabled for this clone in {uri}')


def investigation(path):
    path = Path(os.path.abspath(path))
    rel = path.relative_to(ROOT / 'research/output')
    if not rel.parts or rel.parts[0].startswith('scratch') or not path.is_dir() or path.resolve() != path:
        raise ValueError(f'Expected an investigation directory under research/output: {path}')
    return path


def raw_files(directory):
    for path in sorted(directory.iterdir()):
        name = path.name.lower()
        if (path.is_symlink() or name.startswith('.') or name in SKIP
                or name.endswith(('.md', '.tmp', '.pyc', '.key', '.pem', '.p12'))
                or any(word in name for word in ('credential', 'token', 'secret', 'password'))):
            continue
        if path.is_dir():
            if ((name.startswith('session-') and directory.name != 'native')
                    or any((path / doc).exists() for doc in (*INVESTIGATION_DOCUMENTS, '.git'))):
                continue
            yield from raw_files(path)
        elif path.is_file():
            yield path


def snapshot(directory, archive):
    count = 0
    with archive.open('wb') as out, gzip.GzipFile(filename='', fileobj=out, mode='wb', mtime=0, compresslevel=3) as gz:
        with tarfile.open(fileobj=gz, mode='w|') as tar:
            for path in raw_files(directory):
                info = tarfile.TarInfo(path.relative_to(directory).as_posix())
                with path.open('rb') as src:
                    before = os.fstat(src.fileno())
                    info.size = before.st_size
                    info.mode = 0o755 if before.st_mode & 0o111 else 0o644
                    tar.addfile(info, src)
                    after = path.lstat()
                    if before.st_mtime_ns != after.st_mtime_ns or not os.path.samestat(before, after):
                        raise RuntimeError(f'File changed during backup: {path}')
                count += 1
    return count


def local_state(directory, uri):
    key = hashlib.sha256(f'{directory}\0{uri}'.encode()).hexdigest()
    return ROOT / '.research-state/evidence' / (key + '.json')


def save(directory, uri, *, automatic=False):
    directory = investigation(directory)
    receipt = directory / RECEIPT
    if receipt.is_symlink():
        raise ValueError(f'Unexpected symlink: {receipt}')
    state = local_state(directory, uri)
    with lock(state.with_suffix('.lock')), tempfile.TemporaryDirectory() as tmp:
        archive = Path(tmp) / ARCHIVE
        count = snapshot(directory, archive)
        if not count:
            return None
        digest = sha256_file(archive)
        data = dict(sha256=digest, size_bytes=archive.stat().st_size, file_count=count)
        previous = read_receipt(receipt) if receipt.exists() else None
        if automatic and previous:
            known = state.exists() and read_receipt(state) == previous
            if known and data == previous:
                return receipt
            # A colleague may have only a subset of the original evidence.
            if not known and previous != data:
                raise ValueError(f'Unrecognized previous backup. Check completeness before running save {directory}')
        store = store_from_uri(uri)
        manifest = store.put_directory('research-' + digest, archive.parent,
                                       metadata={'kind': 'research', 'summary': directory.name})
        record, = manifest['files']
        if record['sha256'] != digest or record['size_bytes'] != data['size_bytes'] or record['rel_path'] != ARCHIVE:
            raise ValueError('Artifact store returned a mismatched backup')
        if previous != data:
            write_json(receipt, data)
        write_json(state, data)
        print(f'{directory.name}: backed up {count} files as research-{digest}', file=sys.stderr)
        return receipt


def restore(directory, uri):
    directory = investigation(directory)
    data = read_receipt(directory / RECEIPT)
    state = local_state(directory, uri)
    with lock(state.with_suffix('.lock')), tempfile.TemporaryDirectory() as tmp:
        archive = Path(tmp) / ARCHIVE
        store_from_uri(uri).get_file('research-' + data['sha256'], ARCHIVE, archive)
        if archive.stat().st_size != data['size_bytes'] or sha256_file(archive) != data['sha256']:
            raise ValueError('Downloaded evidence does not match the Git receipt')
        _process_archive(archive, directory, None, None, data['file_count'])
        write_json(state, data)


def finish(directory):
    if Path(directory).is_relative_to(ROOT / 'research/output') and (uri := config(KEY, '--local')):
        save(directory, uri, automatic=True)


def staged(uri):
    paths = git('diff', '--cached', '--no-renames', '--name-only', '-z', '--diff-filter=AM', '--', 'research/output/')
    reports = [ROOT / os.fsdecode(name) for name in paths.split(b'\0') if name]
    for directory in sorted({p.parent for p in reports if p.name in REPORTS}):
        receipt = save(directory, uri, automatic=True)
        if receipt:
            git('add', '--', str(receipt.relative_to(ROOT)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('enable').add_argument('--store', default=DEFAULT)
    commands.add_parser('disable')
    commands.add_parser('staged')
    for command in ('list', 'save', 'restore'):
        commands.add_parser(command).add_argument('directory', type=Path)
    args = parser.parse_args()
    if args.command in ('enable', 'disable'):
        configure(getattr(args, 'store', None))
    elif args.command == 'list':
        for path in raw_files(investigation(args.directory)):
            print(path.relative_to(ROOT))
    else:
        uri = config(KEY, '--local')
        if args.command == 'staged':
            if uri:
                staged(uri)
        elif args.command == 'restore':
            restore(args.directory, uri or DEFAULT)
        else:
            save(args.directory, uri or DEFAULT)


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        sys.exit(f'Research evidence: {error}')
