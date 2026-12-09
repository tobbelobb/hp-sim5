import json, sys, os, re, glob
AUD = '/home/torbjorn/unhobble-audit'
DOCS = {'AGENTS.md':'AGENTS', 'research-program/SKILL.md':'SKILL', 'semantic_registry.md':'registry',
        'PHYSICS_implementation_map.md':'map', 'Kinematics_spaces_lists.md':'kspaces', 'PHYSICS.md':'PHYSICS',
        'physics/README.md':'physREADME', 'force_observation.md':'forceobs', 'work_packages/':'package',
        'OSSIFICATION.md':'ossif', 'tests/fixtures/kinematics/README.md':'fixREADME', 'research/output/':'research_out',
        'status.json':'status.json', 'evidence.json':'evidence.json'}
BOOK = ('PHYSICS_implementation_map.md','physics/status.json','physics/evidence.json','physics/dashboard','physics/work_packages','OSSIFICATION.md','PHYSICS.md','semantic_registry.md')
def analyse(d):
    res = json.load(open(f'{d}/result.json'))
    reads, cmds = [], []
    for line in open(f'{d}/transcript.jsonl'):
        try: e = json.loads(line)
        except Exception: continue
        if e.get('type') != 'assistant': continue
        for c in e['message'].get('content', []):
            if c.get('type') != 'tool_use': continue
            inp = c.get('input', {})
            if c['name'] == 'Read': reads.append(inp.get('file_path', ''))
            elif c['name'] == 'Bash': cmds.append(inp.get('command', ''))
            elif c['name'] in ('Grep', 'Glob'): cmds.append(f"{c['name']} {inp}")
            elif c['name'] == 'Skill': reads.append('SKILL:' + str(inp.get('skill')))
    blob = '\n'.join(reads + cmds)
    docs = sorted({v for k, v in DOCS.items() if k in blob})
    diff = open(f'{d}/diff.patch').read()
    files = re.findall(r'^diff --git a/(\S+)', diff, re.M)
    u = res.get('usage', {})
    ctx = u.get('input_tokens', 0) + u.get('cache_read_input_tokens', 0) + u.get('cache_creation_input_tokens', 0)
    tests = sum(bool(re.search(r'pytest|jest|npm (run )?test|node --test|cargo test|test_kinematics', c)) for c in cmds)
    return dict(id=os.path.basename(d), cost=round(res.get('total_cost_usd', 0) or 0, 2),
                min=round((res.get('duration_ms') or 0) / 60000, 1), turns=res.get('num_turns'),
                out_tok=u.get('output_tokens'), in_ctx_tok=ctx, tool_calls=len(reads) + len(cmds),
                test_cmds=tests, docs=docs, files=files, book=[f for f in files if f.startswith(BOOK)],
                err=res.get('is_error'), subtype=res.get('subtype'))
if __name__ == '__main__':
    rows = [analyse(d) for d in sorted(glob.glob(f'{AUD}/runs/*')) if os.path.getsize(f'{d}/result.json') > 40]
    for r in rows: print(json.dumps(r))
