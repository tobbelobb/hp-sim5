"""Render the Physics Completion registry as a self-contained, read-only HTML page."""
from collections import defaultdict
from datetime import datetime, timezone
from html import escape
import json
import math
from pathlib import PurePosixPath
from urllib.parse import quote

import physics_progress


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
svg text{font:13px ui-monospace,monospace;fill:var(--muted)}
pre{white-space:pre-wrap;overflow-wrap:anywhere;max-width:23rem}
table{border-collapse:collapse;width:100%;font-size:.88rem}
th,td{text-align:left;padding:.3rem .5rem;border-bottom:1px solid var(--line)}
footer{padding-block:2rem;color:var(--muted);font-size:.85rem}
.intro{color:var(--muted);max-width:52rem;margin:-.4rem 0 1rem}
h2.track{font-size:1.4rem;margin:2.2rem 0 .7rem}
.charts{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,34rem),1fr));gap:.85rem;align-items:start}
.chart{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;padding:1rem 1.1rem;position:relative;
--c0:#338ced;--c1:#e76624;--c2:#00a888;--c3:#d28e05;--c4:#e24d8b;--c5:#0aac23;--c6:#9887ef;--c7:#eb6263}
.chart h3{font-size:1.05rem}
.chart.compact{background:none;border:0;padding:0;margin-top:.8rem}
.chart.compact svg text{font-size:22px}
.chart .note{color:var(--muted);font-size:.82rem;margin:.3rem 0 .5rem}
.chart .direction{font-size:.78rem;color:var(--muted)}
.legend{display:flex;flex-wrap:wrap;gap:.25rem .4rem;margin:.4rem 0}
.legend button{font:inherit;font-size:.78rem;color:var(--ink);background:none;border:1px solid var(--line);
border-radius:1rem;padding:.1rem .55rem;cursor:pointer;display:flex;align-items:center;gap:.35rem}
.legend button[aria-pressed=false]{color:var(--muted);border-style:dashed}
.legend button[aria-pressed=false] .key{opacity:.25}
.key{display:inline-block;width:14px;height:0;border-top:2px solid var(--k)}
.key.dashed{border-top-style:dashed}
.chart svg .grid{stroke:#2a3833}
.chart svg .axis{stroke:#475651}
.chart svg g.off{display:none}
.chart svg .line{fill:none;stroke-width:2;stroke-linejoin:round;stroke-linecap:round}
.chart svg .hollow{fill:var(--panel);stroke-width:2}
.chart svg .cross{stroke:var(--muted);stroke-width:1;visibility:hidden}
.tip{position:absolute;pointer-events:none;background:#0d1412;border:1px solid var(--line);border-radius:.4rem;
padding:.4rem .55rem;font-size:.78rem;line-height:1.35;visibility:hidden;z-index:2;min-width:10rem;max-width:20rem}
.tip b{font-weight:600}
.tip .row{display:flex;gap:.45rem;align-items:center;justify-content:flex-start}
.empty{color:var(--muted);font-size:.85rem;margin:.6rem 0}
.scroll{overflow-x:auto}
.plot-app{margin-top:2.6rem}
.tabs{display:flex;flex-wrap:wrap;gap:.3rem;border-bottom:1px solid var(--line);margin:.4rem 0 .8rem}
.tabs button{font:inherit;font-size:.95rem;color:var(--muted);background:none;border:0;border-bottom:3px solid transparent;
padding:.45rem .8rem;cursor:pointer}
.tabs button[aria-selected=true]{color:var(--ink);border-bottom-color:var(--accent)}
.tabs button:focus-visible,.picker select:focus-visible,.legend button:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
.picker{display:flex;flex-wrap:wrap;align-items:baseline;gap:.4rem .8rem;margin-bottom:.8rem}
.picker label{color:var(--muted);font-size:.9rem}
.picker select{font:inherit;color:var(--ink);background:var(--panel);border:1px solid var(--line);border-radius:.4rem;
padding:.3rem .5rem;min-width:16rem}
.picker .intro{margin:0;flex-basis:100%}
.plots .plot+.plot{margin-top:.85rem}
.counts td,.counts th{text-align:right}.counts td:first-child,.counts th:first-child{text-align:left}
"""

SCRIPT = """
(() => {
  const app = document.querySelector('.plot-app');
  if (!app) return;
  const menu = JSON.parse(document.getElementById('plot-menu').textContent);
  const select = app.querySelector('#plot-select');
  const intro = app.querySelector('.category-intro');
  const plots = [...app.querySelectorAll('.plot')];
  const tabs = [...app.querySelectorAll('[role=tab]')];
  const show = (categoryId, plotId, scroll) => {
    const category = menu.find(c => c.id === categoryId) || menu[0];
    const plot = category.plots.find(p => p.id === plotId) || category.plots[0];
    tabs.forEach(tab => tab.setAttribute('aria-selected', tab.dataset.category === category.id));
    select.replaceChildren(...category.plots.map(p => { const o = new Option(); o.value = p.id; o.textContent = p.label; return o; }));
    select.value = plot.id;
    intro.textContent = category.intro;
    plots.forEach(p => { p.hidden = p.dataset.plot !== plot.id; });
    if (scroll) app.scrollIntoView();
  };
  const fromHash = scroll => {
    const id = decodeURIComponent(location.hash.replace(/^#chart-/, ''));
    const category = menu.find(c => c.plots.some(p => p.id === id));
    if (category) show(category.id, id, scroll); else if (!scroll) show(menu[0].id);
  };
  tabs.forEach(tab => tab.addEventListener('click', () => show(tab.dataset.category)));
  select.addEventListener('change', () => {
    const category = tabs.find(t => t.getAttribute('aria-selected') === 'true').dataset.category;
    show(category, select.value);
    history.replaceState(null, '', '#chart-' + select.value);
  });
  window.addEventListener('hashchange', () => fromHash(true));
  fromHash(false);
  if (location.hash.startsWith('#chart-')) app.scrollIntoView();
})();
document.querySelectorAll('.chart').forEach(card => {
  const svg = card.querySelector('svg');
  const source = card.querySelector('script[type="application/json"]');
  if (!svg || !source) return;
  const data = JSON.parse(source.textContent);
  card.querySelectorAll('.legend button').forEach(button => button.addEventListener('click', () => {
    const on = button.getAttribute('aria-pressed') !== 'true';
    button.setAttribute('aria-pressed', on);
    svg.querySelector('g[data-series="' + button.dataset.series + '"]').classList.toggle('off', !on);
  }));
  if (!data.x.length) return;
  const tip = card.querySelector('.tip');
  const cross = svg.querySelector('.cross');
  const show = event => {
    const box = svg.getBoundingClientRect();
    const x = (event.clientX - box.left) * data.width / box.width;
    let best = 0;
    data.x.forEach((value, i) => { if (Math.abs(value - x) < Math.abs(data.x[best] - x)) best = i; });
    cross.setAttribute('x1', data.x[best]); cross.setAttribute('x2', data.x[best]);
    cross.style.visibility = 'visible';
    tip.replaceChildren();
    const head = document.createElement('div');
    head.textContent = data.labels[best];
    tip.append(head);
    data.series.forEach((name, s) => {
      const value = data.values[best][s];
      const pressed = card.querySelector('.legend button[data-series="' + s + '"]');
      if (value === null || (pressed && pressed.getAttribute('aria-pressed') === 'false')) return;
      const row = document.createElement('div'); row.className = 'row';
      const key = document.createElement('span'); key.className = 'key'; key.style.setProperty('--k', 'var(--c' + data.colours[s] + ')');
      const strong = document.createElement('b'); strong.textContent = value + ' ' + data.unit;
      const label = document.createElement('span'); label.textContent = name;
      row.append(key, strong, label); tip.append(row);
    });
    const cardBox = card.getBoundingClientRect();
    const left = event.clientX - cardBox.left + 14;
    tip.style.left = Math.min(left, cardBox.width - tip.offsetWidth - 8) + 'px';
    tip.style.top = (event.clientY - cardBox.top + 14) + 'px';
    tip.style.visibility = 'visible';
  };
  const hide = () => { tip.style.visibility = 'hidden'; cross.style.visibility = 'hidden'; };
  svg.addEventListener('pointermove', show);
  svg.addEventListener('pointerleave', hide);
});
"""



def link(url, label):
    return f'<a href="{escape(url, quote=True)}">{escape(str(label))}</a>'


def anchor(metric):
    """Tracked metrics are charts in Progress; package metrics are cards in Package metrics."""
    return ('#chart-' if metric.get('track') else '#metric-') + metric['id']


def provenance(rows, unit, repo, blob):
    """Every recorded attempt with its commit, outcome, evidence and protocol inputs."""
    table_rows = []
    for row in rows:
        revision = row['commit']
        reading = escape(row.get('detail', 'No measurement')) if row['value'] is None else f"{row['value']:.6g}"
        commit = link(f'{repo}/commit/{revision}', revision[:8])
        if row.get('revision_role'):
            commit += '<br>' + escape(row['revision_role'])
        if row.get('attempt'):
            commit += '<br>' + escape(row['attempt'])
        # Sources may be retrospective reports written after the measured revision.
        source = link(blob(row['source']), 'Evidence')
        fingerprint = escape(row['experiment_fingerprint'])
        inputs = escape(json.dumps(row['protocol'], ensure_ascii=False, indent=2))
        details = f'<details><summary>{fingerprint[:12]}</summary><pre>{inputs}</pre></details>'
        table_rows.append(f'<tr><td>{escape(row["series"])}</td><td>{commit}</td><td>{reading}</td>'
                          f'<td>{escape(row["status"])}</td><td>{source}{details}</td></tr>')
    failed = any(r['status'] in ('failed', 'error') for r in rows)
    return (f'<details{" open" if failed else ""}><summary>Results ({len(rows)})</summary><div class="scroll"><table><thead><tr>'
            f'<th>Series</th><th>Commit</th><th>Value ({escape(unit)})</th><th>Outcome</th><th>Experiment</th></tr></thead>'
            f'<tbody>{"".join(table_rows)}</tbody></table></div></details>')


WIDTH, HEIGHT = 900, 300
LEFT, RIGHT, TOP, BOTTOM = 58, 888, 14, 266


def _format(value):
    if value is None:
        return ''
    text = f'{value:.4g}'
    return text if 'e' not in text else f'{value:.3e}'


def _nice_ticks(low, high, count=5):
    span = high - low
    raw = span / max(count - 1, 1)
    magnitude = 10 ** math.floor(math.log10(raw)) if raw > 0 else 1
    step = next(m * magnitude for m in (1, 2, 2.5, 5, 10) if m * magnitude >= raw)
    start = math.floor(low / step) * step
    ticks = []
    value = start
    while value <= high + step * 1e-9:
        ticks.append(round(value, 12))
        value += step
    if ticks[-1] < high:
        ticks.append(ticks[-1] + step)
    return ticks


def _timestamp(date):
    return datetime.fromisoformat(date.replace('Z', '+00:00')).timestamp()


def line_chart(spec, repo, *, empty='No measurements recorded yet.', compact=False):
    """One y-axis line chart over commit date (or recorded order when a date is unknown).
    A compact chart sits inside a card that already shows its title and scope."""
    series = spec['series']
    values = [p['value'] for s in series for p in s['points'] if p['value'] is not None]
    title = escape(spec['title'])
    head = '' if compact else (
        f'<h3>{title}</h3><p class="direction">{escape(spec.get("direction", ""))} · {escape(spec["unit"])}</p>'
        f'<p class="note">{escape(spec.get("note", ""))}</p>')
    kind = 'chart compact' if compact else 'chart'
    if not values:
        return f'<figure class="{kind}" id="chart-{escape(spec["id"])}">{head}<p class="empty">{escape(empty)}</p></figure>'
    use_dates = all(p['date'] for s in series for p in s['points'])
    # Commits in plotting order, shared by all series so the crosshair reads one revision.
    columns = {}
    for s in series:
        for p in s['points']:
            key = (p['date'], p['commit'])
            columns.setdefault(key, len(columns))
    order = sorted(columns, key=lambda k: (_timestamp(k[0]), columns[k]) if use_dates else columns[k])
    if use_dates:
        stamps = [_timestamp(d) for d, _ in order]
        low_x, high_x = min(stamps), max(stamps)
        position = {key: stamp for key, stamp in zip(order, stamps)}
    else:
        position = {key: i for i, key in enumerate(order)}
        low_x, high_x = 0, max(len(order) - 1, 0)
    if low_x == high_x:
        low_x, high_x = low_x - 1, high_x + 1

    def sx(key):
        return LEFT + (RIGHT - LEFT) * (position[key] - low_x) / (high_x - low_x)

    low, high = min(values), max(values)
    # A single wild value (a diverged run) would flatten every other point. Clip far outliers
    # to the top of the axis; the table and tooltip keep the true value.
    ordered = sorted(values)
    typical = ordered[min(len(ordered) - 1, int(.9 * len(ordered)))]
    clip = None
    if len(ordered) >= 10 and typical > 0 and high > 4 * typical:
        clip = high = typical * 1.5
    if spec.get('zero', True):
        low, high = min(low, 0), max(high, 0)
    if low == high:
        low, high = low - (abs(low) * .1 or 1), high + (abs(high) * .1 or 1)
    ticks = _nice_ticks(low, high)
    low, high = ticks[0], ticks[-1]

    def sy(value):
        return BOTTOM - (BOTTOM - TOP) * (min(value, high) - low) / (high - low)

    parts = [f'<line class="grid" x1="{LEFT}" x2="{RIGHT}" y1="{sy(t):.1f}" y2="{sy(t):.1f}"/>'
             f'<text x="{LEFT - 6}" y="{sy(t) + 4:.1f}" text-anchor="end">{_format(t)}</text>' for t in ticks]
    parts.append(f'<line class="axis" x1="{LEFT}" x2="{RIGHT}" y1="{BOTTOM}" y2="{BOTTOM}"/>')
    if use_dates:
        steps = 1 if len(order) == 1 else 4
        ticks_x = [low_x + (high_x - low_x) * i / steps for i in range(steps + 1)] if steps > 1 else [position[order[0]]]
        labels = [(LEFT + (RIGHT - LEFT) * (t - low_x) / (high_x - low_x),
                   datetime.fromtimestamp(t, timezone.utc).strftime('%Y-%m-%d')) for t in ticks_x]
    else:
        picks = dict.fromkeys(order[round(i * (len(order) - 1) / 3)] for i in range(4)) if len(order) > 1 else order
        labels = [(sx(key), key[1][:8]) for key in picks]
    for x, text in labels:
        anchor = 'start' if x < LEFT + 40 else 'end' if x > RIGHT - 40 else 'middle'
        parts.append(f'<line class="axis" x1="{x:.1f}" x2="{x:.1f}" y1="{BOTTOM}" y2="{BOTTOM + 5}"/>'
                     f'<text x="{x:.1f}" y="{BOTTOM + 22}" text-anchor="{anchor}">{escape(text)}</text>')
    for index, s in enumerate(series):
        color = f'var(--c{s.get("colour", index) % 8})'
        dash = ' stroke-dasharray="7 5"' if s.get('dashed') else ''
        path, move, marks = [], 'M', []
        dense = len(s['points']) > 40
        for p in s['points']:
            key = (p['date'], p['commit'])
            if p['value'] is None:
                move = 'M'
                continue
            x, y = sx(key), sy(p['value'])
            path.append(f'{move}{x:.1f},{y:.1f}')
            move = 'L'
            failed = p['status'] == 'failed'
            if clip is not None and p['value'] > clip:
                marks.append(f'<path d="M{x - 5:.1f},{TOP + 7:.1f}L{x:.1f},{TOP - 1:.1f}L{x + 5:.1f},{TOP + 7:.1f}Z" '
                             f'fill="{color}"><title>{escape(_format(p["value"]))} {escape(spec["unit"])}, above the axis</title></path>')
            elif failed or not dense:
                cls = ' class="hollow"' if failed else ''
                fill = '' if failed else f' fill="{color}"'
                marks.append(f'<circle{cls} cx="{x:.1f}" cy="{y:.1f}" r="3.5" stroke="{color}"{fill}/>')
        hidden = ' off' if s.get('hidden') else ''
        parts.append(f'<g class="series{hidden}" data-series="{index}"><path class="line" stroke="{color}"{dash} '
                     f'd="{" ".join(path)}"/>{"".join(marks)}</g>')
    parts.append(f'<line class="cross" x1="0" x2="0" y1="{TOP}" y2="{BOTTOM}"/>')
    clipped = sum(clip is not None and v > clip for v in values)
    if clipped:
        head += f'<p class="note">{clipped} value{"s" if clipped > 1 else ""} above the axis, marked ▲; see the data table.</p>'
    svg = (f'<svg viewBox="0 0 {WIDTH} {HEIGHT}" role="img" aria-label="{title}, by commit">'
           f'{"".join(parts)}</svg>')
    legend = ''.join(
        f'<button type="button" data-series="{i}" aria-pressed="{str(not s.get("hidden")).lower()}"'
        f'{" title=" + chr(34) + "Protocol " + escape(s["protocol"]) + chr(34) if s.get("protocol") else ""}>'
        f'<span class="key{" dashed" if s.get("dashed") else ""}" style="--k:var(--c{s.get("colour", i) % 8})"></span>'
        f'{escape(s["name"])}</button>'
        for i, s in enumerate(series))
    lookup = [{(p['date'], p['commit']): p for p in s['points']} for s in series]
    hover = {'width': WIDTH, 'unit': spec['unit'], 'series': [s['name'] for s in series],
             'colours': [s.get('colour', i) % 8 for i, s in enumerate(series)],
             'x': [round(sx(key), 1) for key in order],
             'labels': [(f'{key[0][:10]} · ' if use_dates else '') + key[1][:8] for key in order],
             'values': [[(None if (p := table.get(key)) is None or p['value'] is None else _format(p['value']))
                         for table in lookup] for key in order]}
    header = ''.join(f'<th>{escape(s["name"])}</th>' for s in series)
    rows = []
    for key in reversed(order):
        cells = []
        for table in lookup:
            p = table.get(key)
            if p is None:
                cells.append('<td></td>')
            elif p['value'] is None:
                note = f': {escape(p["note"])}' if p.get('note') else ''
                cells.append(f'<td>{escape(p["status"])}{note}</td>')
            else:
                flag = ' (failed limit)' if p['status'] == 'failed' else ''
                cells.append(f'<td>{_format(p["value"])}{flag}</td>')
        date = escape(key[0][:10]) + ' ' if use_dates else ''
        commit = link(f'{repo}/commit/{key[1]}', key[1][:8]) if len(key[1]) == 40 else escape(key[1])
        rows.append(f'<tr><td>{date}{commit}</td>{"".join(cells)}</tr>')
    data = json.dumps(hover, separators=(',', ':')).replace('</', '<\\/')
    return (f'<figure class="{kind}" id="chart-{escape(spec["id"])}">{head}<div class="legend">{legend}</div>{svg}'
            f'<div class="tip" role="status"></div><script type="application/json">{data}</script>'
            f'<details><summary>Data table ({len(order)} revisions)</summary><div class="scroll"><table><thead><tr>'
            f'<th>Revision</th>{header}</tr></thead><tbody>{"".join(rows)}</tbody></table></div></details></figure>')


def plot_browser(sections, repo, layer_names):
    """All progress charts in one viewer: a tab per question, a menu of plots, one chart shown.
    Without JavaScript every chart stays visible in order."""
    tabs, panels, menu = [], [], []
    for index, section in enumerate(sections):
        plots = []
        for spec in section['charts']:
            plots.append({'id': spec['id'], 'label': spec.get('menu') or spec['title']})
            panels.append(f'<div class="plot" data-category="{escape(section["id"])}" data-plot="{escape(spec["id"])}">'
                          f'{line_chart(spec, repo)}</div>')
        if section['id'] == 'coverage' and not section['charts']:
            current = section['current']
            names = [('total', 'Defined')] + list(layer_names.items())
            table = ('<table class="counts"><thead><tr><th>Phenomena</th>' +
                     ''.join(f'<th>{escape(name)}</th>' for _, name in names) + '</tr></thead><tbody><tr><td>Now</td>' +
                     ''.join(f'<td>{current[key]}</td>' for key, _ in names) + '</tr></tbody></table>'
                     '<p class="empty">The published dashboard plots these counts over the history of main.</p>')
            plots.append({'id': 'coverage-now', 'label': 'Phenomena modelled per layer'})
            panels.append(f'<div class="plot" data-category="coverage" data-plot="coverage-now">'
                          f'<figure class="chart">{table}</figure></div>')
        elif not plots:
            plots.append({'id': f'{section["id"]}-empty', 'label': 'No history in this build'})
            panels.append(f'<div class="plot" data-category="{escape(section["id"])}" data-plot="{escape(section["id"])}-empty">'
                          '<figure class="chart"><p class="empty">The published dashboard reads this history from the '
                          'benchmark branches.</p></figure></div>')
        menu.append({'id': section['id'], 'intro': section['intro'], 'plots': plots})
        selected = 'true' if index == 0 else 'false'
        tabs.append(f'<button type="button" role="tab" id="tab-{escape(section["id"])}" aria-selected="{selected}" '
                    f'data-category="{escape(section["id"])}">{escape(section.get("tab") or section["title"])}</button>')
    config = json.dumps(menu, separators=(',', ':')).replace('</', '<\\/')
    return (f'<section id="plots" class="plot-app"><h2>Progress plots</h2>'
            f'<p class="intro">How the project moves toward its goals, measured on every main commit. '
            f'Pick a question, then a plot. Click legend entries to show or hide lines.</p>'
            f'<div class="tabs" role="tablist" aria-label="Progress question">{"".join(tabs)}</div>'
            f'<div class="picker"><label for="plot-select">Plot</label><select id="plot-select"></select>'
            f'<p class="intro category-intro"></p></div>'
            f'<div class="plots">{"".join(panels)}</div>'
            f'<script type="application/json" id="plot-menu">{config}</script></section>')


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
        metrics = [link(anchor(m), m['name']) for m in data['metrics'] if row['id'] in m['map_ids']]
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
        related = [link(anchor(m), m['name']) for m in data['metrics']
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

    history = defaultdict(list)
    for row in data['history']:
        history[row['metric']].append(row)
    package_charts = {spec['id']: spec for spec in physics_progress.measurement_charts(data, None, lambda c: None)}
    benchmarks = []
    for m in data['metrics']:
        if m.get('track'):
            continue
        rows = history[m['id']]
        plots = line_chart(package_charts[m['id']], repo, empty='No measured values; see the baseline evidence.',
                           compact=True)
        if rows:
            plots += provenance(rows, m['unit'], repo, blob)
        benchmarks.append(f'''<article class="bench" id="metric-{escape(m['id'])}"><div class="row"><h3>{escape(m['name'])}</h3>
<span class="value"><small class="muted">Baseline </small>{escape(m['baseline'])}</span></div><p>{escape(m['direction'])}</p>
<p class="scope">{escape(m['scope'])}</p><details><summary>Baseline evidence</summary>
{evidence(m['evidence'])}</details>{plots}</article>''')

    sections = data.get('progress') or physics_progress.build(data)
    plot_app = plot_browser(sections, repo, layer_names)
    return f'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Physics Completion · Hangprinter</title><style>{STYLE}</style></head>
<body><header><h1>Physics Completion</h1><nav aria-label="Dashboard">
<a href="#inventory">Phenomenon inventory</a><a href="#packages">Work packages</a><a href="#benchmarks">Package metrics</a><a href="#plots">Progress plots</a>
{link(blob("PHYSICS_implementation_map.md"), "Implementation map")}</nav></header>
<main><section id="inventory"><h2>Phenomenon inventory</h2>
<p>{link(blob("Kinematics_spaces_lists.md#the-implemented-motion-transform"), "Motion transform and spaces")} ·
{link(blob("PHYSICS_implementation_map.md#overview-matrix"), "Activation gates, tests and evidence")}</p>
{''.join(inventory)}</section><section id="packages"><h2>Work packages</h2><div class="grid">{''.join(packages)}</div></section>
<section id="benchmarks"><h2>Package metrics</h2>
<p class="intro">Scoped measurements behind individual work packages. Values from reports keep their original conditions.</p><div class="grid">{''.join(benchmarks)}</div></section>
{plot_app}</main>
<footer>{link(blob("physics/status.json"), "Status registry")} · {link(blob("physics/evidence.json"), "Evidence registry")}</footer>
<script>{SCRIPT}</script>
</body></html>
'''
