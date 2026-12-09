import argparse
import glob
import json
import os
import re
import shlex

TEST_INVOCATION = re.compile(
    r"^(?:[\w]+=[^\s]+ +)*(?:timeout +[0-9]+[smh]? +)?"
    r"(?:(?:\S*/)?(?:pytest|jest)(?: |$)|npx +jest(?: |$)|"
    r"(?:\S*/)?python[\d.]* +-m +pytest(?: |$)|npm +(run +)?test(?:[: ]|$)|"
    r"node +--test(?: |$)|cargo +test(?: |$)|(?:\S*/)?test_kinematics\.sh(?: |$))"
)


def runs_test(command):
    """Recognize direct runner invocations in the recorded Bash calls."""
    for line in command.splitlines():
        # A heredoc body is script/data, rather than a shell invocation.
        lexer = shlex.shlex(line, posix=False, punctuation_chars=";&|()<>")
        lexer.whitespace_split = True
        segment = []
        try:
            for token in lexer:
                if token in {";", "&&", "||", "|", "&", "(", ")"} or token.startswith(("<", ">")):
                    if TEST_INVOCATION.match(" ".join(segment)):
                        return True
                    segment.clear()
                    if token.startswith("<<") and token != "<<<":
                        return False
                else:
                    segment.append(token)
        except ValueError:
            continue
        if TEST_INVOCATION.match(" ".join(segment)):
            return True
    return False


DOCS = {'AGENTS.md':'AGENTS', 'research-program/SKILL.md':'SKILL', 'semantic_registry.md':'registry',
        'PHYSICS_implementation_map.md':'map', 'Kinematics_spaces_lists.md':'kspaces', 'PHYSICS.md':'PHYSICS',
        'physics/README.md':'physREADME', 'force_observation.md':'forceobs', 'work_packages/':'package',
        'OSSIFICATION.md':'ossif', 'tests/fixtures/kinematics/README.md':'fixREADME', 'research/output/':'research_out',
        'status.json':'status.json', 'evidence.json':'evidence.json'}
BOOK = ('PHYSICS_implementation_map.md','physics/status.json','physics/evidence.json','physics/dashboard','physics/work_packages','OSSIFICATION.md','PHYSICS.md','semantic_registry.md')
def analyse(d):
    res = json.load(open(f'{d}/result.json'))
    reads, cmds, searches = [], [], []
    for line in open(f'{d}/transcript.jsonl'):
        try: e = json.loads(line)
        except Exception: continue
        if e.get('type') != 'assistant': continue
        for c in e['message'].get('content', []):
            if c.get('type') != 'tool_use': continue
            inp = c.get('input', {})
            if c['name'] == 'Read': reads.append(inp.get('file_path', ''))
            elif c['name'] == 'Bash': cmds.append(inp.get('command', ''))
            elif c['name'] in ('Grep', 'Glob'): searches.append(f"{c['name']} {inp}")
            elif c['name'] == 'Skill': reads.append(f"{inp.get('skill', '')}/SKILL.md")
    blob = "\n".join(reads + cmds + searches)
    # Search references are useful for the document-touch metric, but a search
    # input alone cannot establish that the protocol was read.
    docs = sorted({v for k, v in DOCS.items() if k in blob})
    diff = open(f'{d}/diff.patch').read()
    files = re.findall(r'^diff --git a/(\S+)', diff, re.M)
    u = res.get('usage', {})
    ctx = u.get('input_tokens', 0) + u.get('cache_read_input_tokens', 0) + u.get('cache_creation_input_tokens', 0)
    tests = sum(runs_test(c) for c in cmds)
    return dict(id=os.path.basename(d), cost=round(res.get('total_cost_usd', 0) or 0, 2),
                min=round((res.get('duration_ms') or 0) / 60000, 1), turns=res.get('num_turns'),
                out_tok=u.get('output_tokens'), in_ctx_tok=ctx, tool_calls=len(reads) + len(cmds) + len(searches),
                test_cmds=tests, docs=docs, files=files, book=[f for f in files if f.startswith(BOOK)],
                err=res.get('is_error'), subtype=res.get('subtype'))
if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument("audit_dir", help="Directory containing runs/")
    args = parser.parse_args()
    rows = [
        analyse(os.path.dirname(result))
        for result in sorted(glob.glob(f"{args.audit_dir}/runs/*/result.json"))
        if os.path.getsize(result) > 40
    ]
    for r in rows: print(json.dumps(r))
