"""Exercise the actual Git hook against isolated personal stores, without Drive credentials."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from scripts import research_evidence as evidence


def git(repo, *args, check=True):
    return subprocess.run(['git', '-C', str(repo), '-c', 'user.name=Test', '-c', 'user.email=test@localhost',
                           *args], capture_output=True, text=True, check=check)


@pytest.fixture
def study(tmp_path, monkeypatch):
    repo = tmp_path / 'repo'
    session = repo / 'research/output/program-2026-01-01-one/session-a'
    session.mkdir(parents=True)
    (repo / 'scripts').mkdir()
    shutil.copy(ROOT / 'scripts/research_evidence.py', repo / 'scripts')
    shutil.copy(ROOT / 'scripts/fetch_assets.py', repo / 'scripts')
    shutil.copy(ROOT / '.gitignore', repo)
    (repo / 'src').symlink_to(ROOT / 'src')
    (repo / '.venv/bin').mkdir(parents=True)
    (repo / '.venv/bin/python').symlink_to(sys.executable)
    monkeypatch.setenv('GIT_CONFIG_GLOBAL', '/dev/null')
    git(repo, 'init', '-q')
    monkeypatch.setattr(evidence, 'ROOT', repo)
    (session / 'results.json').write_text('[1, 2]')
    (session / 'report.md').write_text('Results')
    return repo, session, 'local://' + str(tmp_path / 'store')


def test_hook_and_personal_restore(study, tmp_path):
    repo, session, uri = study
    for name in ('connection.json', '.env', 'credentials.json', 'scratch/a', 'session-b/data',
                 'native/attachment.json', 'summary-metrics.json', 'provenance.json'):
        path = session / name
        path.parent.mkdir(exist_ok=True)
        path.write_text('excluded')
    (session / 'external').symlink_to(repo)
    script = session / 'native/reproduce.py'
    script.write_text('print(1)')
    script.chmod(0o755)
    (session.parent / 'program.json').write_text('{}')
    assert git(repo, 'check-ignore', str(session.parent / 'program.json'), check=False).returncode == 1
    assert git(repo, 'check-ignore', 'research/output/program-legacy/program.json').returncode == 0
    receipt = session / evidence.RECEIPT
    evidence.finish(session)
    assert not receipt.exists()
    evidence.configure(uri)
    evidence.configure(uri)
    git(repo, 'add', str(session / 'report.md'))
    git(repo, 'commit', '-qm', 'study')
    assert sorted(Path(p).name for p in git(repo, 'ls-files').stdout.splitlines()) == ['raw-evidence.json', 'report.md']
    original = evidence.read_receipt(receipt)
    archive, = (tmp_path / 'store').rglob(evidence.ARCHIVE)
    with tarfile.open(archive) as tar:
        assert tar.getnames() == ['native/reproduce.py', 'results.json']
    script.touch()
    evidence.finish(session)
    assert evidence.read_receipt(receipt) == original
    script.unlink()
    with pytest.raises(FileNotFoundError):
        evidence.restore(session, 'local://' + str(tmp_path / 'different-user'))
    evidence.restore(session, uri)
    assert script.read_text() == 'print(1)' and script.stat().st_mode & 0o100
    script.write_text('local change')
    with pytest.raises(FileExistsError):
        evidence.restore(session, uri)
    assert script.read_text() == 'local change'
    evidence.finish(session)
    assert original != evidence.read_receipt(receipt)
    assert len(list((tmp_path / 'store').rglob(evidence.ARCHIVE))) == 2
    evidence.configure(None)
    assert not (repo / '.git/hooks/pre-commit').exists()


def test_failed_backup_is_retryable_and_does_not_block_unrelated_commits(study, tmp_path):
    repo, session, uri = study
    (tmp_path / 'store').touch()
    evidence.configure(uri)
    git(repo, 'add', '.gitignore')
    git(repo, 'commit', '-qm', 'unrelated')
    git(repo, 'add', str(session / 'report.md'))
    assert git(repo, 'commit', '-qm', 'study', check=False).returncode
    assert (session / 'results.json').exists() and not (session / evidence.RECEIPT).exists()
    (tmp_path / 'store').unlink()
    git(repo, 'commit', '-qm', 'retry')
    receipt = session / evidence.RECEIPT
    data = evidence.read_receipt(receipt)
    receipt.write_text(json.dumps(dict(data, size_bytes=1)))
    with pytest.raises(ValueError, match='Git receipt'):
        evidence.restore(session, uri)
    with pytest.raises(ValueError, match='previous backup'):
        evidence.finish(session)
    receipt.write_text(json.dumps(dict(data, sha256='../escape')))
    with pytest.raises(ValueError, match='Invalid research'):
        evidence.restore(session, uri)


def test_protect_hooks_and_directories(study):
    repo, session, uri = study
    hook = repo / '.git/hooks/pre-commit'
    hook.write_text('custom')
    with pytest.raises(ValueError, match='Existing hooks'):
        evidence.configure(uri)
    evidence.configure(None)
    assert hook.read_text() == 'custom'
    link = session / 'outside'
    link.symlink_to(repo)
    for path in (repo, repo / 'research/output', link):
        with pytest.raises(ValueError):
            evidence.save(path, uri)
