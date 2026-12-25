"""Human-readable session names and a catalog built from short research abstracts."""
from datetime import datetime, timezone
import hashlib
from itertools import chain, islice
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import unicodedata
from urllib.parse import quote
import uuid


def session_name(topic):
    ascii_topic = unicodedata.normalize('NFKD', topic).encode('ascii', 'ignore').decode()
    slug = re.sub(r'[^a-z0-9]+', '-', ascii_topic.lower()).strip('-')[:64].rstrip('-') or 'research'
    date = datetime.now(timezone.utc).strftime('%Y-%m-%d')
    return f'{date}-{slug}-{uuid.uuid4().hex[:8]}'


def catalog_root(root):
    root = Path(root)
    if root.name == 'sessions' and root.parent.name == 'research':
        return root.parent
    if root.parent.name.startswith('program-') and root.parent.parent.name == 'output':
        return root.parent.parent
    return root


INVESTIGATION_DOCUMENTS = ('report.md', 'research.md', 'abstract.md')
_EXPORT_DIRS = {'selected', 'submissions', 'fixture-evidence'}


def _excluded_directory(directory):
    return bool(_EXPORT_DIRS.intersection(directory.parts)) or (
        bool(directory.parts) and directory.parts[0].startswith('scratch')
    )


def _investigation_files(root):
    for path, folders, filenames in os.walk(root):
        directory = Path(path)
        folders[:] = [name for name in folders
                      if not _excluded_directory((directory / name).relative_to(root))]
        for name in filenames:
            if name.lower() in INVESTIGATION_DOCUMENTS:
                document = directory / name
                if document.is_file():
                    yield document
        # Inspect legacy aliases without recursing through directory symlinks.
        for name in folders:
            alias = directory / name
            if alias.is_symlink() and alias.is_dir():
                yield from (path for path in alias.iterdir()
                            if path.name.lower() in INVESTIGATION_DOCUMENTS and path.is_file())


def investigation_documents(root, files=None):
    """Group original investigation documents at any depth."""
    root = Path(root)
    if files is None:
        files = _investigation_files(root)
    investigations = {}
    for path in sorted(files):
        name = path.name.lower()
        if name not in INVESTIGATION_DOCUMENTS or not path.is_relative_to(root):
            continue
        directory = path.parent
        if directory != root and not _excluded_directory(directory.relative_to(root)):
            investigations.setdefault(directory, {})[name] = path
    return {directory: documents for directory, documents in investigations.items()
            if not _is_evidence_copy(directory)}


def _is_evidence_copy(directory):
    try:
        provenance = json.loads((directory / 'provenance.json').read_text())
    except (OSError, ValueError):
        return False
    canonical = provenance.get('canonical_report') if isinstance(provenance, dict) else None
    if not isinstance(canonical, str) or not canonical or Path(canonical).is_absolute():
        return False
    original = directory / canonical
    return original.is_file() and original.resolve().parent != directory.resolve()


def _catalog_records(root):
    investigations = investigation_documents(root)
    # Prefer a descriptive alias over its old hash, and include each session once.
    candidates = sorted(investigations, key=lambda p: (bool(re.fullmatch(r'[0-9a-f]{32}', p.name)), p.name))
    seen = set()
    for directory in candidates:
        resolved = directory.resolve()
        if resolved in seen:
            continue
        seen.add(resolved)
        documents = investigations[directory]
        abstract = documents.get('abstract.md')
        summary = (abstract.read_text() if abstract is not None else
                   f'# {directory.name}\n\nStatus: abstract missing. '
                   'Consult the original artifacts; tested hypotheses have not been cataloged.\n')
        report = next(documents[name] for name in INVESTIGATION_DOCUMENTS if name in documents)
        if 'No research result is available yet.' in summary and report == abstract:
            continue
        yield directory, summary, report


def catalog_entries(root):
    for directory, abstract, _ in _catalog_records(catalog_root(root)):
        yield directory, abstract


def _archive_records(root):
    yield from _catalog_records(root)
    # Older archive reports are standalone notebooks without companion abstracts.
    for report in sorted(root.glob('*.md')):
        if report.name.casefold() in {'readme.md', 'index.md', 'topics.md'} or not report.is_file():
            continue
        with report.open(errors='replace') as stream:
            heading = re.search(r'^#\s+([^\n]+)', stream.read(4096), re.M)
        title = heading[1].strip() if heading else report.stem.replace('-', ' ')
        yield report.with_suffix(''), f'# {title}\n', report


def _entry_link(root, abstract, report):
    paragraphs = abstract.strip().split('\n\n')
    title = paragraphs[0].lstrip('# ').strip()
    return paragraphs, f'[{title}]({quote(Path(os.path.relpath(report, root)).as_posix())})'


_REVISION_FIELDS = ('source_revision', 'source_revisions', 'revision', 'git_revision', 'git_commit', 'commit')
_METADATA_FIELDS = ('investigation_id', 'session_id', 'date', 'evidence_type', 'status', 'machine')
_EVIDENCE_TYPES = {'hardware', 'simulation', 'synthetic', 'theoretical', 'imported'}
_FINDING_STATUSES = {'exploratory', 'reproduced', 'contradicted', 'superseded'}


def _entry_metadata(report, abstract):
    fields = {}
    header = ''
    if report.name.lower() != 'abstract.md':
        with report.open(errors='replace') as stream:
            # Older investigations often record provenance at the top of the report.
            header = stream.read(4096)
    for line in (header + '\n' + abstract[:4096]).splitlines():
        label, separator, value = line.partition(':')
        key = label.strip(' *-').casefold().replace(' ', '_')
        if separator and key in _METADATA_FIELDS + _REVISION_FIELDS:
            fields[key] = value.strip().lstrip('*').strip()

    for name in ('manifest.json', 'provenance.json', 'session.json', 'handoff.json'):
        try:
            values = json.loads(report.with_name(name).read_text())
        except (OSError, ValueError):
            continue
        if isinstance(values, dict):
            for key, value in values.items():
                if key in _METADATA_FIELDS + _REVISION_FIELDS and value:
                    fields[key] = value
    return fields


def _metadata_values(value):
    if isinstance(value, str):
        value = value.split(',')
    if not isinstance(value, list):
        return []
    return [item.strip().casefold() for item in value if isinstance(item, str) and item.strip()]


def _search_entries(records, search, machine, status, revision, evidence_type):
    for directory, abstract, report in records:
        if search not in (directory.name + '\n' + abstract).casefold():
            continue
        fields = _entry_metadata(report, abstract)
        revisions = list(dict.fromkeys(
            sha.lower() for key in _REVISION_FIELDS if key in fields
            for sha in re.findall(r'\b[a-f0-9]{7,40}\b', str(fields[key]), flags=re.I)
        ))
        machines = _metadata_values(fields.get('machine'))
        evidence = _EVIDENCE_TYPES.intersection(_metadata_values(fields.get('evidence_type')))
        statuses = _FINDING_STATUSES.intersection(
            item.rstrip('.') for item in _metadata_values(fields.get('status'))
        )
        if (machine and machine not in machines or status and status not in statuses
                or revision and not any(sha.startswith(revision) for sha in revisions)
                or evidence_type and evidence_type not in evidence):
            continue
        name = directory.resolve().name.removeprefix('session-')
        identity = fields.get('investigation_id') or fields.get('session_id') or name
        date = re.match(r'\d{4}-\d{2}-\d{2}', str(fields.get('date', name)))
        details = (
            f'ID {identity} | Date {date[0] if date else "unknown"} | '
            f'Revision {", ".join(revisions) or "unknown"} | '
            f'Evidence {", ".join(sorted(evidence)) or "unknown"} | '
            f'Status {", ".join(sorted(statuses)) or "unknown"}'
        )
        if machines:
            details += f' | Machine {", ".join(machines)}'
        title = abstract.lstrip().partition('\n')[0].lstrip('# ').strip().casefold()
        if search == title:
            rank = 0
        elif search in title:
            rank = 1
        elif search in directory.name.casefold():
            rank = 2
        else:
            rank = 3
        yield rank, (abstract, report, details)


def render_index(root, search=None, *, limit=None, machine=None, status=None,
                 revision=None, evidence_type=None, archive_root=None):
    if limit is not None and limit < 1:
        raise ValueError('limit must be positive')
    root = catalog_root(root)
    parts = ['# Research session catalog\n\n'
             'One result sentence per session; follow the report for evidence.\n']
    searching = any(value is not None for value in (search, limit, machine, status, revision, evidence_type))
    records = _catalog_records(root)
    if searching:
        if archive_root is not None:
            records = chain(records, _archive_records(Path(archive_root)))
        matches = _search_entries(records, *((value or '').casefold() for value in
                                  (search, machine, status, revision, evidence_type)))
        if search:
            matches = sorted(matches, key=lambda match: match[0])
        entries = (entry for _, entry in matches)
    else:
        entries = ((abstract, report, None) for _, abstract, report in records)
    for abstract, report, details in islice(entries, limit):
        paragraphs, link = _entry_link(root, abstract, report)
        summary = next((' '.join(p.split()) for p in paragraphs[1:]
                        if not p.startswith(('#', 'Status:', '[', '|', '-'))), 'No result summary available.')
        summary = re.sub(r'\[([^\]]+)\]\([^)]+\)', r'\1', summary)
        summary = re.split(r'(?<=[.!?])\s+', summary, maxsplit=1)[0]
        parts.append(f'- {link} — {summary}\n' + (f'  {details}\n' if details else ''))
    if searching and len(parts) == 1:
        parts.append('No matching investigations.\n')
    elif limit is not None and next(entries, None) is not None:
        parts.append(f'Results capped at {limit}. Raise --limit or refine the search.\n')
    return '\n'.join(parts).rstrip() + '\n'


def abstract_topics(abstract):
    """Comma-separated words under an abstract's '## Topics' heading."""
    match = re.search(r'^## Topics\s*\n+(.+?)(?:\n\s*\n|\Z)', abstract, re.MULTILINE | re.DOTALL)
    if not match:
        return []
    words = (' '.join(match.group(1).split())).rstrip('.').split(',')
    return [word.strip() for word in words if word.strip()]


def render_topics(root):
    """Topic hubs for browsing sessions in a notes tool such as Obsidian."""
    root = catalog_root(root)
    topics = {}
    for _, abstract, report in _catalog_records(root):
        _, link = _entry_link(root, abstract, report)
        for topic in abstract_topics(abstract):
            topics.setdefault(topic.casefold(), []).append(link)
    parts = ['# Research topics\n\nTopics shared by at least two session abstracts.\n']
    for topic, links in sorted(topics.items(), key=lambda item: (-len(item[1]), item[0])):
        if len(links) < 2:
            continue
        parts.append(f'## {topic}\n\n' + ''.join(f'- {link}\n' for link in links))
    return '\n'.join(parts).rstrip() + '\n'


def _replace_file(root, name, content):
    with tempfile.NamedTemporaryFile(mode='w', dir=root, prefix='.index-', delete=False) as temporary:
        temporary.write(content)
    os.replace(temporary.name, root / name)


def write_index(root):
    root = catalog_root(root)
    root.mkdir(parents=True, exist_ok=True)
    _replace_file(root, 'index.md', render_index(root))
    _replace_file(root, 'topics.md', render_topics(root))
    duplicate = root / 'sessions/index.md'
    if duplicate.is_file() and duplicate.read_text().startswith('# Research session catalog\n'):
        duplicate.unlink()


def saved_autocal_status(path):
    """Read a historical observation without consulting or signalling any PID."""
    path = Path(path)
    result = dict(record=str(path.resolve()), saved_status=None, observation='unavailable',
                  live_status='unknown', scientific_success='not_assessed', diagnostics=[])
    try:
        job = json.loads(path.read_text())
        if not isinstance(job, dict):
            raise ValueError('expected a job object')
    except (OSError, ValueError) as error:
        result['diagnostics'].append(f'{path}: {error}')
        return result
    status = job.get('status')
    result['saved_status'] = status
    if status in ('accepted', 'failed', 'cancelled', 'budget_exhausted'):
        result['observation'] = 'terminal'
    elif status in ('running', 'cancelling'):
        result['observation'] = 'historical_nonterminal'
    else:
        result['observation'] = 'unknown_status'
        result['diagnostics'].append(f'{path}: unrecognized saved autocal status {status!r}')
    for key in ('job_id', 'kind', 'started_unix_s', 'ended_unix_s', 'exit_code', 'stop_reason',
                'settings', 'progress', 'error', 'cleanup_error', 'supervisor_source_sha256'):
        if key in job:
            result[key] = job[key]
    return result


def _handoff_path(value):
    if not isinstance(value, str):
        raise ValueError('Handoff file paths must be strings')
    path = Path(value)
    if not value or path.is_absolute() or '..' in path.parts or path == Path('.'):
        raise ValueError(f'Handoff paths must be relative files without ..: {value!r}')
    if path == Path('handoff.json'):
        raise ValueError('handoff.json is reserved for the export manifest')
    return path


def _sha256(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def export_handoff(session, selection, destination):
    """Copy an explicit evidence selection; preserve missing files in the manifest."""
    session, destination = Path(session).resolve(), Path(destination).resolve()
    if not isinstance(selection, dict):
        raise ValueError('Selection must be a JSON object')
    for key in ('claim', 'scope', 'decision', 'source_revision'):
        if not isinstance(selection.get(key), str) or not selection[key].strip():
            raise ValueError(f'Selection requires a nonempty {key}')
    if not isinstance(selection.get('files', []), list):
        raise ValueError('Selected files must be a list')
    if not isinstance(selection.get('limitations', []), list) or any(
            not isinstance(item, str) for item in selection.get('limitations', [])):
        raise ValueError('Limitations must be a list of strings')
    files = [dict(path=name, role=role) for name, role in
             [('abstract.md', 'abstract'), ('report.md', 'report'), ('research.md', 'notebook')]]
    files += selection.get('files', [])
    paths = set()
    for entry in files:
        if not isinstance(entry, dict):
            raise ValueError('Each selected file must be an object with a relative path')
        path = _handoff_path(entry['path'])
        if path in paths or any(parent in paths for parent in path.parents) or any(path in p.parents for p in paths):
            raise ValueError(f'Duplicate or overlapping handoff file: {path}')
        paths.add(path)
        if not isinstance(entry.get('source', entry['path']), str) or not entry.get('source', entry['path']):
            raise ValueError(f'Invalid source for {path}')
        if not isinstance(entry.get('role', 'evidence'), str):
            raise ValueError(f'Invalid role for {path}')
        if 'sha256' in entry and (not isinstance(entry['sha256'], str) or not re.fullmatch('[0-9a-f]{64}', entry['sha256'])):
            raise ValueError(f'Invalid expected SHA-256 for {path}')
    # Refuse to overwrite an existing bundle or merge it with stale evidence.
    destination.mkdir(parents=True, exist_ok=False)
    manifest = {key: selection[key] for key in ('claim', 'scope', 'decision', 'source_revision')}
    manifest.update(format_version=1, source_session=str(session),
                    limitations=selection.get('limitations', []), files=[])
    for entry in files:
        source = session / entry.get('source', entry['path'])
        target = destination / entry['path']
        record = dict(path=entry['path'], source=str(source), role=entry.get('role', 'evidence'),
                      expected_sha256=entry.get('sha256'), sha256=None, status='missing')
        manifest['files'].append(record)
        try:
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source, target)
            record.update(sha256=_sha256(target), status='copied')
            if record['expected_sha256'] and record['sha256'] != record['expected_sha256']:
                record.update(status='hash_mismatch', diagnostic='Source differs from selected SHA-256')
        except OSError as error:
            record.update(status='unavailable', diagnostic=str(error))
    (destination / 'handoff.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return read_handoff(destination)


def read_handoff(directory):
    """Locate portable records and verify selected bytes without the source tree."""
    directory = Path(directory).resolve()
    result = dict(directory=str(directory), integrity='partial', diagnostics=[], files=[], jobs=[])
    try:
        manifest = json.loads((directory / 'handoff.json').read_text())
        if not isinstance(manifest, dict) or manifest.get('format_version') != 1:
            raise ValueError('expected a version-1 handoff manifest')
        for key in ('claim', 'scope', 'decision', 'source_revision', 'source_session', 'limitations'):
            result[key] = manifest[key]
        if not isinstance(manifest['files'], list) or not manifest['files']:
            raise ValueError('expected a nonempty files list')
        for entry in manifest['files']:
            if not isinstance(entry, dict):
                raise ValueError('expected a file object')
            path = _handoff_path(entry['path'])
            target = directory / path
            record = dict(entry, current_path=str(target))
            result['files'].append(record)
            if entry['status'] != 'copied':
                result['diagnostics'].append(f'{path}: {entry.get("diagnostic", entry["status"])}')
            try:
                if not target.resolve().is_relative_to(directory):
                    raise ValueError('file resolves outside the handoff')
                actual = _sha256(target)
                record['integrity'] = 'ok' if actual == entry['sha256'] else 'hash_mismatch'
                if record['integrity'] != 'ok':
                    result['diagnostics'].append(f'{path}: SHA-256 mismatch; evidence changed after export')
            except (OSError, ValueError) as error:
                record['integrity'] = 'unavailable'
                result['diagnostics'].append(f'{path}: {error}')
            if entry['role'] == 'job' and record['integrity'] == 'ok':
                job = saved_autocal_status(target)
                result['jobs'].append(job)
                result['diagnostics'].extend(job['diagnostics'])
    except (OSError, ValueError, KeyError, TypeError) as error:
        result['diagnostics'].append(f'Invalid handoff manifest: {error}')
    if not result['diagnostics']:
        result['integrity'] = 'verified_selected_files'
    return result


def read_receipt(path):
    """Validate a portable, account-independent research backup reference."""
    import json
    data = json.loads(path.read_text())
    if (not isinstance(data, dict) or set(data) != {'sha256', 'size_bytes', 'file_count'}
            or not isinstance(data['sha256'], str) or not re.fullmatch('[0-9a-f]{64}', data['sha256'])
            or any(type(data[k]) is not int or data[k] <= 0 for k in ('size_bytes', 'file_count'))):
        raise ValueError(f'Invalid research evidence receipt: {path}')
    return data
