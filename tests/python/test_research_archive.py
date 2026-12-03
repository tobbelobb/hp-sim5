import json
import re
import sys

from hp_sim5_research.archive import catalog_entries, render_index, render_topics, session_name, write_index


def test_session_names_are_descriptive_safe_and_unique():
    first = session_name('../../HP3 held-out sweeps / radius & winding')
    assert re.fullmatch(r'\d{4}-\d{2}-\d{2}-hp3-held-out-sweeps-radius-winding-[0-9a-f]{8}', first)
    assert session_name('../../HP3 held-out sweeps / radius & winding') != first
    assert re.fullmatch(r'\d{4}-\d{2}-\d{2}-research-[0-9a-f]{8}', session_name(' / .. '))
    assert len(session_name('long topic ' * 100)) < 90


def test_catalog_deduplicates_aliases_and_keeps_evidence_links(tmp_path):
    sessions = tmp_path / 'sessions'
    session = sessions / ('a' * 32)
    session.mkdir(parents=True)
    (session / 'abstract.md').write_text(
        '# Radius validation\n\nRejected winding hypothesis.\n\n'
        '[Evidence](metrics.json) [Prior](../prior/report.md) '
        '[Paper](https://example.org/paper) [Code](/repo/code.py)\n')
    (session / 'report.md').write_text('Long report with an unrelated word: elasticity')
    alias = sessions / 'hp3-radius-validation'
    alias.symlink_to(session.name, target_is_directory=True)
    entries = list(catalog_entries(tmp_path))
    assert [p for p, _ in entries] == [alias]
    index = render_index(tmp_path)
    assert '[Radius validation](sessions/hp3-radius-validation/report.md)' in index
    assert 'Rejected winding hypothesis.' in index
    assert 'metrics.json' not in index
    assert '[Paper]' not in index
    assert 'Radius validation' in render_index(tmp_path, 'WINDING')
    assert 'Radius validation' not in render_index(tmp_path, 'elasticity')
    write_index(tmp_path)
    assert (tmp_path / 'index.md').read_text() == index
    assert not list(tmp_path.glob('.index-*'))


def test_pending_and_legacy_sessions_do_not_claim_completed_research(tmp_path):
    pending = tmp_path / 'pending'
    pending.mkdir()
    (pending / 'abstract.md').write_text('# HP3 candidate ranking\n\nNo research result is available yet.\n')
    legacy = tmp_path / 'legacy'
    legacy.mkdir()
    (legacy / 'exit.json').write_text('{"returncode": 0}')
    unrelated = tmp_path / 'experiments'
    unrelated.mkdir()
    (unrelated / 'telemetry.jsonl').write_text('{}')
    index = render_index(tmp_path)
    assert 'No research result is available yet' not in index
    assert 'No result summary available' not in index
    assert 'Tested hypotheses' not in index
    assert '[experiments]' not in index


def test_search_limits_filtered_matches_and_shows_recorded_provenance(tmp_path):
    for day, status in (('01', 'exploratory'), ('02', 'reproduced'), ('03', 'reproduced')):
        directory = tmp_path / f'session-2026-10-{day}-friction'
        directory.mkdir()
        (directory / 'abstract.md').write_text('# Friction\n\nOne finding. More detail.\n')
        (directory / 'report.md').write_text('**Source revision:** `123abc456def`\n')
        (directory / 'provenance.json').write_text(json.dumps({
            'investigation_id': f'friction-{day}', 'machine': ['HP5', 'HP4'],
            'evidence_type': 'simulation', 'status': status,
        }))

    index = render_index(tmp_path, 'FRICTION', limit=1, machine='hp5', status='reproduced',
                         revision='123ABC', evidence_type='simulation')
    assert '[Friction](session-2026-10-02-friction/report.md) — One finding.' in index
    assert 'ID friction-02 | Date 2026-10-02 | Revision 123abc456def' in index
    assert 'Evidence simulation | Status reproduced | Machine hp5, hp4' in index
    assert 'friction-01' not in index and 'friction-03' not in index
    assert 'More detail' not in index
    assert 'Results capped at 1.' in index
    assert 'No matching investigations.' in render_index(tmp_path, machine='hp3')
    assert 'Results capped' not in render_index(tmp_path, status='exploratory', limit=1)


def test_search_ranks_titles_and_names_before_abstract_matches(tmp_path):
    for name, title, finding in (
        ('a-body', 'Other work', 'A result about friction.'),
        ('b-friction', 'Cable forces', 'An independent result.'),
        ('c-title', 'Friction validation', 'A reproduced result.'),
        ('d-exact', 'Friction', 'A direct match.'),
    ):
        directory = tmp_path / name
        directory.mkdir()
        (directory / 'abstract.md').write_text(f'# {title}\n\n{finding}\n')

    limited = render_index(tmp_path, 'FRICTION', limit=3)
    assert limited.index('d-exact/') < limited.index('c-title/') < limited.index('b-friction/')
    assert 'a-body/' not in limited and 'Results capped at 3.' in limited
    assert render_index(tmp_path).index('a-body/') < render_index(tmp_path).index('d-exact/')


def test_index_cli_searches_active_and_archived_reports(tmp_path, monkeypatch, capsys):
    from scripts import research_index

    output = tmp_path / 'output'
    archive = tmp_path / 'archive'
    for root in (output, archive):
        session = root / 'session-check'
        session.mkdir(parents=True)
        (session / 'abstract.md').write_text('# Scope check\n\nOne finding.\n')
        (session / 'report.md').write_text('Source revision: 123abcd\n')
    (archive / 'old-check.md').write_text('# Old scope check\n\nSource revision: 123abcd\n')
    (archive / 'README.md').write_text('# Scope check guide\n')
    monkeypatch.setattr(research_index, 'OUTPUT_ROOT', output)
    monkeypatch.setattr(sys, 'argv', ['research_index.py', '--search', 'scope check', '--revision', '123abcd'])

    research_index.main()
    index = capsys.readouterr().out
    assert '[Scope check](session-check/report.md)' in index
    assert '[Scope check](../archive/session-check/report.md)' in index
    assert '[Old scope check](../archive/old-check.md)' in index
    assert 'README.md' not in index


def test_sessions_root_refreshes_only_the_canonical_catalog(tmp_path):
    research = tmp_path / 'research'
    session = research / 'sessions/topic'
    session.mkdir(parents=True)
    (session / 'abstract.md').write_text('# Topic\n\nA result. Another sentence.\n')
    duplicate = research / 'sessions/index.md'
    duplicate.write_text('# Research session catalog\nOld duplicate\n')
    write_index(research / 'sessions')
    assert not duplicate.exists()
    assert '[Topic](sessions/topic/abstract.md) — A result.' in (research / 'index.md').read_text()
    assert 'Another sentence' not in (research / 'index.md').read_text()


def test_topics_group_sessions_by_abstract_topic(tmp_path):
    for name, topics in (('a', 'Winding, HP3.'), ('b', 'hp3')):
        session = tmp_path / f'session-{name}'
        session.mkdir()
        (session / 'abstract.md').write_text(f'# Title {name}\n\nA result.\n\n## Topics\n\n{topics}\n\n## Other\n\nx\n')
    topics = render_topics(tmp_path)
    assert '## winding' not in topics
    assert topics.count('(session-a/abstract.md)') == 1 and '[Title b](session-b/abstract.md)' in topics
    write_index(tmp_path)
    assert (tmp_path / 'topics.md').read_text() == topics
