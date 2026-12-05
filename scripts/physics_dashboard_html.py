"""Render the Physics Completion registry as a self-contained, read-only HTML page."""
from collections import defaultdict
from html import escape
import json
from pathlib import PurePosixPath
from urllib.parse import quote


STYLE = """
:root{color-scheme:dark;--bg:#101817;--panel:#192321;--ink:#f2f5ee;--muted:#b0beb6;
--line:#3b4a44;--accent:#8be3c5;--amber:#e6c997}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.5 "Inter",system-ui,sans-serif}
main,header,footer{max-width:74rem;margin:auto;padding:0 clamp(1rem,4vw,3rem)}
header{padding-top:2.5rem}
h1,h2,h3,p,figure,dl{margin:0}
h1,h2,h3{line-height:1.16;letter-spacing:-.03em}
h1{font-size:clamp(2.4rem,6vw,4.7rem);font-weight:620}
h2{font-size:1.85rem;margin:2.6rem 0 1rem}
h3{font-size:1.22rem}
a{color:var(--accent);text-underline-offset:.2em;overflow-wrap:anywhere}
a:focus-visible,summary:focus-visible{outline:2px solid var(--accent);outline-offset:3px}
nav,.quick,.facts{display:flex;flex-wrap:wrap;gap:.45rem 1.15rem}
nav{margin:1rem 0;padding:.8rem 0;border-block:1px solid var(--line)}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,27rem),1fr));gap:.85rem;align-items:start}
.card,.bench{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;overflow:hidden}
summary{cursor:pointer}
.card>summary{list-style:none;padding:1.15rem}
.card>summary::-webkit-details-marker{display:none}
.row{display:flex;align-items:baseline;gap:1rem;justify-content:space-between}
.code,.value{font-family:"IBM Plex Mono",ui-monospace,monospace;font-variant-numeric:tabular-nums}
.code,.muted,dt{color:var(--muted)}
.row strong{font-size:1.2rem}
.facts{margin:.65rem 0;font-size:.85rem;gap:.3rem 1rem}
.facts b{font-weight:550;color:var(--accent)}
.layers{display:grid;grid-template-columns:repeat(6,1fr);gap:.25rem;margin:.75rem 0;font:11px/1.6 ui-monospace,monospace;text-transform:uppercase}
.layer{min-width:0;border-top:4px solid var(--line);color:var(--muted)}
.layer small{display:block;font:10px/1.3 system-ui,sans-serif;text-transform:none;overflow-wrap:anywhere}
.layer[data-status=mitigation],.layer[data-status=interface]{border-color:var(--amber)}
.layer[data-status=implemented]{border-color:var(--accent)}
.layer[data-status=gated]{border-color:var(--accent);border-top-style:dashed}
.layer[data-status=mixed],.layer[data-status=diagnostic]{border-color:var(--amber);border-top-style:dashed}
.layer[data-status=exception],.layer[data-status=proposed-exception]{border-color:var(--amber);border-top-style:dotted}
.layer[data-status=not-applicable]{border-top-style:dotted}
.milestone{display:block;color:var(--muted)}
.expand{color:var(--accent);display:block;font-size:.82rem;margin-top:.7rem}
.expand:after{content:"Show assessment  +"}
.card[open] .expand:after{content:"Hide assessment  −"}
.body,.bench{padding:1.15rem}
.body{border-top:1px solid var(--line)}
dl{display:grid;grid-template-columns:max-content 1fr;gap:.25rem 1rem;margin:.75rem 0 1.1rem}
dd{margin:0}
ul{padding-left:1.25rem}
h4{margin:1rem 0 .35rem;font-size:.85rem;letter-spacing:.025em}
.quick{margin-top:1rem}
.scope{color:var(--muted);margin:.5rem 0}
.value{font-size:1.3rem;color:var(--amber)}
.bench .row{flex-wrap:wrap}
.bench details{margin-top:.7rem}
.bench summary{color:var(--accent)}
.bench figure{margin:.9rem 0;border-top:1px solid var(--line);padding-top:.8rem}
figcaption{font-size:.92rem}
svg{display:block;width:100%;height:auto}
svg text{font:12px ui-monospace,monospace;fill:var(--muted)}
pre{white-space:pre-wrap;overflow-wrap:anywhere;max-width:23rem}
table{border-collapse:collapse;width:100%;font-size:.88rem}
th,td{text-align:left;padding:.3rem .5rem;border-bottom:1px solid var(--line)}
footer{padding-block:2rem;color:var(--muted);font-size:.85rem}
"""


def link(url, label):
    return f'<a href="{escape(url, quote=True)}">{escape(str(label))}</a>'


def chart(rows, unit, repo, blob):
    """The horizontal axis is the recorded sequence, with equal spacing per revision."""
    values = [row['value'] for row in rows if row['value'] is not None]
    low, high = (min(values), max(values)) if values else (0, 1)
    if low == high:
        margin = abs(high) * .1 or 1
        low, high = low - margin, high + margin
    path = []
    move = 'M'
    guides = []
    for fraction in (0, .5, 1):
        y = 18 + 96 * fraction
        value = high - fraction * (high - low)
        guides.append(f'<path d="M75 {y}H432" stroke="var(--line)"/>'
                      f'<text x="69" y="{y+4}" text-anchor="end">{value:.4g}</text>')
    dots = []
    table_rows = []
    for i, row in enumerate(rows):
        x = 75 + (357 * i / (len(rows)-1) if len(rows) > 1 else 178.5)
        revision = row['commit']
        value = row['value']
        status = escape(row['status'])
        if i and rows[i - 1]['fingerprint'] != row['fingerprint']:
            move = 'M'
        if value is None:
            move = 'M'
            reading = escape(row.get("detail", "No measurement"))
        else:
            reading = f'{value:.6g}'
            y = 18 + 96 * (high - value) / (high - low)
            path.append(f'{move}{x:.2f},{y:.2f}')
            move = 'L'
            tip = escape(f"{revision[:8]} · {reading} {unit} · {status}")
            color = 'var(--amber)' if status == 'failed' else 'var(--accent)'
            dots.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="3" fill="{color}"><title>{tip}</title></circle>')
        commit = link(f'{repo}/commit/{revision}', revision[:8])
        if row.get('revision_role'):
            commit += '<br>' + escape(row['revision_role'])
        if row.get('attempt'):
            commit += '<br>' + escape(row['attempt'])
        # Sources may be retrospective reports written after the measured revision.
        source = link(blob(row['source']), 'Evidence')
        fingerprint = escape(row['experiment_fingerprint'])
        inputs = escape(json.dumps(row['protocol'], ensure_ascii=False, indent=2))
        provenance = f'<details><summary>{fingerprint[:12]}</summary><pre>{inputs}</pre></details>'
        table_rows.append(f'<tr><td>{commit}</td><td>{reading}</td><td>{status}</td>'
                          f'<td>{source}{provenance}</td></tr>')
    first, last = rows[0]['commit'][:8], rows[-1]['commit'][:8]
    axis = (f'<text x="75" y="136">{escape(first)}</text>'
            f'<text x="432" y="136" text-anchor="end">{escape(last)}</text>') if len(rows) > 1 else (
            f'<text x="254" y="136" text-anchor="middle">{escape(first)}</text>')
    series = escape(rows[0]['series'])
    unit = escape(unit)
    plot = (f'<svg viewBox="0 0 450 146" role="img" aria-label="{series}, by measured commit">'
            f'{"".join(guides)}<path d="{" ".join(path)}" fill="none" stroke="var(--accent)" '
            f'stroke-width="2"/>{"".join(dots)}{axis}</svg>') if values else ''
    return (f'<figure><figcaption>{series} ({unit})</figcaption>{plot}'
            f'<details{" open" if any(r["status"] in ("failed", "error") for r in rows) else ""}><summary>Results ({len(rows)})</summary><table><thead><tr>'
            f'<th>Commit</th><th>Value ({unit})</th><th>Outcome</th><th>Experiment</th></tr></thead><tbody>'
            f'{"".join(table_rows)}</tbody></table></details></figure>')


def render(data, repo_url, source_base):
    repo = repo_url.rstrip('/')

    def blob(path):
        return source_base + quote(path, safe="/#")

    sources = {s['id']: s for s in data['sources']}

    def evidence(ids):
        items = []
        for source_id in ids:
            source = sources[source_id]
            items.append(f'<li>{link(blob(source["path"]), source["kind"])} · {escape(source["scope"])}</li>')
        return '<ul>' + ''.join(items) + '</ul>'

    layer_names = {'sim': 'Simulator', 'flex': 'Flex', 'fwd': 'Forward', 'rrf': 'RRF',
                   'klipper': 'Klipper', 'autocal': 'Autocal'}
    def layer_indicators(implementation):
        badges = []
        for layer, status in implementation.items():
            label = escape(layer_names[layer])
            state = escape(status)
            badges.append(f'<span class="layer" data-status="{state}" title="{label} · {state}">'
                          f'{escape(layer)}<small>{state}</small></span>')
        return '<span class="layers">' + ''.join(badges) + '</span>'

    matrix = {row["id"]: row for row in data["map_rows"]}
    inventory = []
    for row in matrix.values():
        cells = ''.join(f'<dt>{name}</dt><dd>{escape(row["implementation"][key])} · {escape(row[key])}</dd>'
                        for key, name in layer_names.items())
        metrics = [link('#metric-' + m['id'], m['name']) for m in data['metrics']
                   if row['id'] in m['map_ids']]
        inventory.append(f'<details id="phenomenon-{escape(row["id"])}"><summary>'
                         f'{escape(row["id"])} · {escape(row["name"])}{layer_indicators(row["implementation"])}</summary><dl>{cells}'
                         f'<dt>Evidence</dt><dd>{escape(row["evidence"])}</dd></dl>'
                         f'{" · ".join(metrics)}</details>')
    packages = []
    for package in data['packages']:
        val = package['validation']
        impl = ''.join(f'<dt>{escape(layer_names.get(k, k))}</dt><dd>{escape(v)}</dd>'
                       for k, v in package['implementation'].items())
        definitions = []
        for map_id in package['map_ids']:
            row = matrix[map_id]
            cells = ''.join(f'<dt>{name}</dt><dd>{escape(row[key])}</dd>' for key, name in layer_names.items())
            definitions.append(f'<h4>{escape(map_id)} · {escape(row["name"])}</h4><dl>{cells}</dl>')
        related = [link('#metric-' + m['id'], m['name']) for m in data['metrics']
                   if set(m['map_ids']).intersection(package['map_ids'])]
        validations = ''.join(f'<dt>{escape(k.replace("_", " ").capitalize())}</dt><dd>{escape(v)}</dd>'
                              for k, v in val.items())
        tests = ''.join(f'<li>{link(blob(p), PurePosixPath(p).name)}</li>' for p in package['tests'])
        map_url = blob('PHYSICS_implementation_map.md')
        gaps = [link(map_url + '#' + i.lower(), i) for i in package['open_gaps'] + package['exceptions']]
        issue = package.get('parent_issue')
        links = [link(blob(package['work_package']), 'Work package')]
        if issue:
            links.append(link(f'{repo}/issues/{issue}', f'Issue #{issue}'))
        for pr in package['active_prs']:
            links.append(link(f'{repo}/pull/{pr}', f'PR #{pr}'))
        packages.append(f'''<details class="card" id="{escape(package['id'])}"><summary>
<span class="row"><strong>{escape(package['name'])}</strong><span class="code">{escape('/'.join(package['map_ids']))}</span></span>
{layer_indicators(package['implementation'])}<span class="facts"><b>{escape(package['maturity'])}</b><span>Parity · {escape(val['cross_layer_parity'])}</span>
<span>Evidence · {escape(val['physical_evidence'])}</span></span><span class="milestone">{escape(package['next_milestone'])}</span>
<span class="expand" aria-hidden="true"></span></summary><div class="body">
<h3>Implementation</h3><dl>{impl}</dl>
<details><summary>Mechanisms and activation gates</summary>{''.join(definitions)}</details>
<h3>Validation</h3><dl>{validations}</dl>
<h4>Benchmarks</h4>{' · '.join(related) or 'No scoped metric recorded'}
<h4>Tests</h4><ul>{tests}</ul><h4>Evidence</h4>{evidence(package['evidence'])}
<h4>Map gaps and exceptions</h4>{' · '.join(gaps) or 'None recorded'}
<h4>Workflow</h4>{escape(package['stage'])} · {escape(package['owner'])}
<div class="quick">{''.join(links)}</div></div></details>''')

    series = defaultdict(lambda: defaultdict(list))
    for row in data['history']:
        series[row['metric']][row['series']].append(row)
    benchmarks = []
    for m in data['metrics']:
        plots = ''.join(chart(rows, m['unit'], repo, blob) for rows in series[m['id']].values())
        benchmarks.append(f'''<article class="bench" id="metric-{escape(m['id'])}"><div class="row"><h3>{escape(m['name'])}</h3>
<span class="value"><small class="muted">Baseline </small>{escape(m['baseline'])}</span></div><p>{escape(m['direction'])}</p>
<p class="scope">{escape(m['scope'])}</p><details><summary>Baseline evidence</summary>
{evidence(m['evidence'])}</details>{plots}</article>''')
    return f'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Physics Completion · Hangprinter</title><style>{STYLE}</style></head>
<body><header><h1>Physics Completion</h1><nav aria-label="Dashboard">
<a href="#inventory">Phenomenon inventory</a><a href="#packages">Work packages</a><a href="#benchmarks">Benchmark history</a>
{link(blob("PHYSICS_implementation_map.md"), "Implementation map")}</nav></header>
<main><section id="inventory"><h2>Phenomenon inventory</h2>
<p>{link(blob("Kinematics_spaces_lists.md#the-implemented-motion-transform"), "Motion transform and spaces")} ·
{link(blob("PHYSICS_implementation_map.md#overview-matrix"), "Activation gates, tests and evidence")}</p>
{''.join(inventory)}</section><section id="packages"><h2>Work packages</h2><div class="grid">{''.join(packages)}</div></section>
<section id="benchmarks"><h2>Benchmark history</h2><div class="grid">{''.join(benchmarks)}</div></section></main>
<footer>{link(blob("physics/status.json"), "Status registry")} · {link(blob("physics/evidence.json"), "Evidence registry")}</footer>
</body></html>
'''
