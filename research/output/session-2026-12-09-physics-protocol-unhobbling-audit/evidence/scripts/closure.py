"""Markdown link closure from AGENTS.md for a given git ref, excluding historical dirs."""
import re, subprocess, sys, posixpath
ref = sys.argv[1]; maxdepth = int(sys.argv[2]) if len(sys.argv) > 2 else 3
REPO = '/home/torbjorn/repos/hp-sim5'
EXCL = ('research/output/', 'research/archive/', 'research-program/archive/', 'planning/done/')
def show(p):
    r = subprocess.run(['git', '-C', REPO, 'show', f'{ref}:{p}'], capture_output=True, text=True)
    return r.stdout if r.returncode == 0 else None
seen = {}; frontier = [('AGENTS.md', 0)]
while frontier:
    p, d = frontier.pop(0)
    if p in seen: continue
    t = show(p)
    if t is None: continue
    seen[p] = (d, len(t.encode()))
    if d >= maxdepth: continue
    for m in re.findall(r'\]\(([^)#\s]+\.md)(?:#[^)]*)?\)', t):
        if m.startswith('http'): continue
        q = posixpath.normpath(posixpath.join(posixpath.dirname(p), m))
        if q.startswith(EXCL) or q.startswith('..'): continue
        frontier.append((q, d + 1))
tot = 0
for p, (d, n) in sorted(seen.items(), key=lambda x: (x[1][0], x[0])):
    tot += n; print(f'{d} {n:7d} {p}')
print('TOTAL bytes', tot, '~tokens', tot // 4)
