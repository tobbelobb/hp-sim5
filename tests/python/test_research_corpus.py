"""Audit research reports and catalog links without modifying the corpus."""

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import tarfile
from urllib.parse import unquote, urlsplit
import warnings


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/python'))
from hp_sim5_research.archive import INVESTIGATION_DOCUMENTS, investigation_documents, read_receipt, render_index

LINK = re.compile(r'\]\(\s*(?:<([^>]+)>|([^\s)]+))|^\s*\[[^\]]+\]:\s*(?:<([^>]+)>|(\S+))', re.M)
REVISION = re.compile(
    r'\b(?:commit|revision|sha|head)\b[^\n]*?\b(?=[a-f0-9]*[0-9])[a-f0-9]{7,40}\b'
    r'|/(?:commit|tree|blob)/[a-f0-9]{7,40}\b',
    re.I,
)
ARTIFACT_URI = re.compile(r'(?:gdrive|s3|gs)://[^\s`)>]+|https://(?:drive\.google\.com|dataverse[^/\s]*)/\S+')
ISO_DATE = re.compile(r'^\d{4}-\d{2}-\d{2}$')
PROVENANCE_STATUSES = frozenset({'exploratory', 'reproduced', 'contradicted', 'superseded'})
PROVENANCE_EVIDENCE_TYPES = frozenset({'hardware', 'simulation', 'synthetic', 'theoretical', 'imported', 'replay'})
FORBIDDEN_CORPUS_NAMES = frozenset({'attachment.json', 'connection.json', '.env'})


def links(markdown):
    return [next(value for value in groups if value) for groups in LINK.findall(markdown)]


def local_target(document, url):
    if not url.scheme and not url.netloc:
        return document.parent / unquote(url.path) if url.path else document
    return None


def has_heading(document, fragment):
    headings = re.findall(r'^#{1,6}\s+(.+?)\s*#*$', document.read_text(), re.M)
    slugs = (re.sub(r'[^\w -]', '', heading.lower()).replace(' ', '-') for heading in headings)
    return fragment in slugs


def metadata(directory, files):
    fields = {}
    for name in ('manifest.json', 'provenance.json', 'session.json', 'handoff.json'):
        path = directory / name
        if path not in files:
            continue
        try:
            values = json.loads(path.read_text())
        except (ValueError, OSError):
            continue
        if isinstance(values, dict):
            fields.update({key: value for key, value in values.items() if value})
    return fields


def has_evidence(document, markdown, files):
    if ARTIFACT_URI.search(markdown):
        return True
    candidates = links(markdown) + re.findall(r'`([^\s`]+)`', markdown)
    for link in candidates:
        target = local_target(document, urlsplit(link))
        if target is None:
            continue
        target = target.resolve()
        if target in files and target.suffix.lower() not in {'.md', '.py', '.js', '.sh'}:
            return True
        if target.name in {'evidence', 'runs', 'artifacts'}:
            if any(path.is_relative_to(target) for path in files):
                return True
    return False


def validate_provenance(root, path, files, errors):
    relative = path.relative_to(root)
    try:
        data = json.loads(path.read_text())
    except (ValueError, OSError) as exc:
        errors.append(f'{relative}: invalid JSON ({exc})')
        return
    if not isinstance(data, dict):
        errors.append(f'{relative}: provenance.json must be a JSON object')
        return
    if 'date' in data and (not isinstance(data['date'], str) or not ISO_DATE.fullmatch(data['date'])):
        errors.append(f'{relative}: date must be YYYY-MM-DD (got {data["date"]!r})')
    if 'status' in data and data['status'] not in PROVENANCE_STATUSES:
        errors.append(f'{relative}: unknown status {data["status"]!r}; expected one of {sorted(PROVENANCE_STATUSES)}')
    if 'evidence_type' in data:
        raw = data['evidence_type']
        items = raw if isinstance(raw, list) else [raw]
        if not items or any(not isinstance(item, str) or item not in PROVENANCE_EVIDENCE_TYPES for item in items):
            errors.append(f'{relative}: invalid evidence_type {raw!r}; expected values in {sorted(PROVENANCE_EVIDENCE_TYPES)}')
    if 'canonical_report' in data:
        target_rel = data['canonical_report']
        if not isinstance(target_rel, str) or Path(target_rel).is_absolute():
            errors.append(f'{relative}: canonical_report must be a relative path (got {target_rel!r})')
        else:
            target = (path.parent / target_rel).resolve()
            if not target.is_relative_to(root.resolve()) or target not in files:
                errors.append(f'{relative}: broken canonical_report {target_rel}')


def audit_corpus(root, files, investigation=None):
    errors, gaps = [], []
    identities = defaultdict(set)
    for path in sorted(files):
        name = path.name.lower()
        if name in INVESTIGATION_DOCUMENTS and path.name != name:
            errors.append(f'{path.relative_to(root)}: expected filename {name}')
        if '.research-state' in path.parts or name in FORBIDDEN_CORPUS_NAMES:
            errors.append(f'{path.relative_to(root)}: runtime state or credential file must not live in research/')
        if path.name == 'provenance.json':
            validate_provenance(root, path, files, errors)
        if path.name == 'raw-evidence.json':
            try:
                read_receipt(path)
            except (OSError, ValueError) as error:
                errors.append(f'{path.relative_to(root)}: {error}')
    investigations = investigation_documents(root / 'research/output', files)

    for catalog in (root / 'research/catalog.md', root / 'research/archive/README.md'):
        for link in links(catalog.read_text()):
            url = urlsplit(link)
            target = local_target(catalog, url)
            if target is None:
                continue
            if not target.exists() or (
                url.fragment and target.suffix == '.md' and not has_heading(target, unquote(url.fragment))
            ):
                errors.append(f'{catalog.relative_to(root)}: broken catalog link {link}')

    for directory, documents in investigations.items():
        relative = directory.relative_to(root)
        fields = metadata(directory, files)
        identity = fields.get('investigation_id') or fields.get('session_id')
        if not identity and directory.name.startswith('session-'):
            identity = directory.name.removeprefix('session-')
        if isinstance(identity, str) and identity.strip():
            identities[identity.strip().casefold()].add(directory.resolve().relative_to(root))

        reports = [documents[name] for name in ('report.md', 'research.md') if name in documents]
        if not reports or (investigation is not None and directory != investigation):
            continue
        abstract = documents.get('abstract.md')
        if abstract is None or not abstract.read_text().strip():
            gaps.append(f'{relative}: missing abstract')
        texts = [(path, path.read_text()) for path in reports]
        if not any(fields.get(key) for key in ('source_revision', 'revision', 'git_commit', 'commit')) and not any(
            REVISION.search(markdown) for _, markdown in texts
        ):
            gaps.append(f'{relative}: missing source revision')
        if directory / 'raw-evidence.json' not in files and not any(
            has_evidence(path, markdown, files) for path, markdown in texts
        ):
            gaps.append(f'{relative}: missing evidence references')

    for identity, directories in sorted(identities.items()):
        if len(directories) > 1:
            locations = ', '.join(map(str, sorted(directories)))
            errors.append(f'duplicate investigation identity {identity}: {locations}')
    if investigation is not None and not {'report.md', 'research.md'}.intersection(
        investigations.get(investigation, {})
    ):
        errors.append(f'{investigation.relative_to(root)}: no report.md or research.md found')
    return errors, gaps


def corpus_files():
    paths = subprocess.check_output(
        ['git', 'ls-files', '-z', '--cached', '--others', '--exclude-standard', '--', 'research'],
        cwd=ROOT, text=True,
    )
    return {ROOT / name for name in paths.split('\0') if name and (ROOT / name).is_file()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--investigation', type=Path, metavar='DIRECTORY',
        help='require a report and complete metadata for this directory; still check corpus-wide structural errors',
    )
    parser.add_argument('--archive', type=Path, help='also check evidence links against the pinned research-raw archive')
    args = parser.parse_args(argv)
    investigation = args.investigation
    if investigation is not None:
        investigation = (ROOT / investigation).resolve()
        if not investigation.is_relative_to(ROOT / 'research/output') or not investigation.is_dir():
            parser.error('--investigation must be an existing directory under research/output')

    files = corpus_files()
    if args.archive:
        entry = json.loads((ROOT / 'assets/manifest.json').read_text())['groups']['research-raw']
        with args.archive.open('rb') as stream:
            if hashlib.file_digest(stream, 'sha256').hexdigest() != entry['sha256']:
                parser.error('archive does not match the research-raw digest')
        with tarfile.open(args.archive) as archive:
            files.update(ROOT / m.name for m in archive if m.isfile() or m.issym())
    errors, gaps = audit_corpus(ROOT, files, investigation)
    for label, findings in (('ERROR', errors), ('GAP', gaps)):
        for finding in findings:
            print(f'{label} {finding}')
    print(f'{len(errors)} structural error(s), {len(gaps)} completeness gap(s).')
    return int(bool(errors or (investigation is not None and gaps)))


def test_research_corpus():
    errors, gaps = audit_corpus(ROOT, corpus_files())
    if gaps:
        warnings.warn('Research corpus gaps:\n' + '\n'.join(gaps), stacklevel=1)
    assert not errors, '\n'.join(errors)


def test_corpus_audit_reports_problems_without_removing_files(tmp_path):
    documents = {
        'research/catalog.md': '[Report](output/session-example/REPORT.md#missing)\n'
                               '[Missing](output/missing.md)\n',
        'research/archive/README.md': '',
        'research/output/session-example/REPORT.md': '# Example\n',
        'research/output/program-example/session-example/research.md':
            '# Replay\n\nSource revision `123abcd`. See [results](results.json).\n',
        'research/output/program-example/session-example/abstract.md': '# Replay\n\nStable.\n',
        'research/output/program-example/session-example/results.json': '{}',
    }
    for name, content in documents.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)

    errors, gaps = audit_corpus(tmp_path, {tmp_path / name for name in documents})

    assert len(errors) == 4
    assert any('expected filename report.md' in error for error in errors)
    assert sum('broken catalog link' in error for error in errors) == 2
    assert any('duplicate investigation identity example' in error for error in errors)
    assert gaps == [
        'research/output/session-example: missing abstract',
        'research/output/session-example: missing source revision',
        'research/output/session-example: missing evidence references',
    ]
    assert all((tmp_path / name).read_text() == content for name, content in documents.items())


def test_nested_investigation_passes_audit_and_appears_in_index(tmp_path):
    output = tmp_path / 'research/output'
    investigation = output / 'program-example/production-validation/integrated-pipeline'
    worker = output / 'program-example/workers/attempt-original'
    copy = output / 'program-other/evidence/replay-copy'
    worker_report = 'Source revision: 456abcd\n\n[Results](metrics.json)\n'
    documents = {
        tmp_path / 'research/catalog.md': '[Review](output/program-example/workers/attempt-original/report.md)',
        tmp_path / 'research/archive/README.md': '',
        investigation / 'abstract.md': '# Integrated sensing\n\nValidation passed.\n',
        investigation / 'report.md': 'Source revision: 123abcd\n\n[Results](metrics.json)\n',
        investigation / 'metrics.json': '{}',
        worker / 'abstract.md': '# Worker replay\n\nValidation passed.\n',
        worker / 'report.md': worker_report,
        worker / 'metrics.json': '{}',
        copy / 'abstract.md': '# Copied replay\n\nRetained evidence.\n',
        copy / 'report.md': worker_report,
        copy / 'provenance.json': json.dumps({
            'canonical_report': '../../../program-example/workers/attempt-original/report.md',
        }),
    }
    for path, content in documents.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)

    assert audit_corpus(tmp_path, documents) == ([], [])
    index = render_index(output, 'integrated')
    assert '[Integrated sensing](program-example/production-validation/integrated-pipeline/report.md)' in index
    index = render_index(output, 'replay')
    assert '[Worker replay](program-example/workers/attempt-original/report.md)' in index
    assert 'replay-copy' not in index
    assert 'replay-copy' not in render_index(output)


def test_corpus_audit_rejects_bad_provenance_and_runtime_files(tmp_path):
    documents = {
        tmp_path / 'research/catalog.md': '',
        tmp_path / 'research/archive/README.md': '',
        tmp_path / 'research/output/session-bad/report.md': 'Source revision: 123abcd\n',
        tmp_path / 'research/output/session-bad/abstract.md': '# Bad\n\nSummary.\n',
        tmp_path / 'research/output/session-bad/provenance.json': json.dumps({
            'date': '12/14/2026',
            'status': 'final',
            'evidence_type': 'guesswork',
            'canonical_report': '../missing/report.md',
        }),
        tmp_path / 'research/output/session-bad/attachment.json': '{"token": "secret"}',
    }
    for path, content in documents.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)

    errors, _ = audit_corpus(tmp_path, set(documents))
    assert any('date must be YYYY-MM-DD' in e for e in errors)
    assert any('unknown status' in e for e in errors)
    assert any('invalid evidence_type' in e for e in errors)
    assert any('broken canonical_report' in e for e in errors)
    assert any('runtime state or credential file' in e for e in errors)


def test_personal_evidence_receipt_is_audited_offline(tmp_path):
    study = tmp_path / 'research/output/session-receipt'
    study.mkdir(parents=True)
    (tmp_path / 'research/archive').mkdir()
    (tmp_path / 'research/catalog.md').touch()
    (tmp_path / 'research/archive/README.md').touch()
    (study / 'report.md').write_text('Source revision 123abcd.')
    (study / 'abstract.md').write_text('Example')
    receipt = study / 'raw-evidence.json'
    receipt.write_text(json.dumps({'sha256': 'a' * 64, 'size_bytes': 123, 'file_count': 1}))
    files = {path for path in tmp_path.rglob('*') if path.is_file()}
    assert audit_corpus(tmp_path, files, study) == ([], [])
    receipt.write_text('{}')
    errors, _ = audit_corpus(tmp_path, files, study)
    assert len(errors) == 1 and 'raw-evidence.json' in errors[0]


if __name__ == '__main__':
    raise SystemExit(main())
