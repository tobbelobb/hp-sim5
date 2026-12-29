"""Render the Physics Completion registry as a self-contained, read-only HTML page."""
from collections import defaultdict
from datetime import datetime, timezone
from html import escape
import json
import math
from pathlib import PurePosixPath
from urllib.parse import quote

import physics_dependencies
import physics_progress
from physics_map import gap_references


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
nav,.quick{display:flex;flex-wrap:wrap;gap:.45rem 1.15rem}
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
.layers{display:flex;gap:.25rem;margin:.75rem 0;font:11px/1.6 ui-monospace,monospace;text-transform:uppercase}
.layer{flex:1;min-width:0;border-top:4px solid var(--line);color:var(--muted)}
.layer small{display:block;font:10px/1.3 system-ui,sans-serif;text-transform:none;overflow-wrap:anywhere}
.layer[data-status=mitigation],.layer[data-status=interface]{border-color:var(--amber)}
.layer[data-status=implemented]{border-color:var(--accent)}
.layer[data-status=gated]{border-color:var(--accent);border-top-style:dashed}
.layer[data-status=mixed],.layer[data-status=diagnostic]{border-color:var(--amber);border-top-style:dashed}
.layer[data-status=exception],.layer[data-status=proposed-exception]{border-color:var(--amber);border-top-style:dotted}
.layer[data-status=not-applicable]{border-top-style:dotted}
.overview{display:grid;grid-template-columns:max-content 1fr;gap:.35rem 1rem;margin:.4rem 0 0;font-size:.92rem}
.overview .term{color:var(--muted);font-size:.78rem;letter-spacing:.03em;text-transform:uppercase;padding-top:.12rem}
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
.chart{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;padding:1.1rem 1.2rem .9rem;position:relative;
--c0:#338ced;--c1:#e76624;--c2:#00a888;--c3:#d28e05;--c4:#e24d8b;--c5:#0aac23;--c6:#9887ef;--c7:#eb6263;--ref:#8f9e97}
.chart h3{font-size:1.12rem}
.chart.compact{background:none;border:0;padding:0;margin-top:.8rem}
.chart.compact svg text{font-size:18px}
.chart.compact .keys span:last-child{margin-left:0}
.chart .note{color:var(--muted);font-size:.84rem;margin:.35rem 0 .7rem;max-width:58rem}
.chart .direction{font-size:.78rem;color:var(--muted);margin-top:.1rem}
.legend{display:flex;flex-wrap:wrap;gap:.35rem .45rem;margin:.2rem 0 .3rem}
.legend button{font:inherit;font-size:.82rem;color:var(--ink);background:#141d1b;border:1px solid var(--line);
border-radius:.45rem;padding:.25rem .6rem;cursor:pointer;display:flex;align-items:center;gap:.5rem;line-height:1.3;text-align:left}
.legend button:hover{border-color:#5a6b64}
.legend .name{color:var(--muted)}
.legend .now{font-weight:600;font-variant-numeric:tabular-nums;white-space:nowrap}
.legend .now small,.tip small{font-weight:400;color:var(--muted);font-size:.85em}
.legend button[aria-pressed=false]{background:none;border-style:dashed}
.legend button[aria-pressed=false] .key,.legend button[aria-pressed=false] .now{opacity:.3}
.legend details.more{flex-basis:100%}
.legend details.more>summary{font-size:.8rem;color:var(--muted);margin:.1rem 0 .3rem}
.key{display:inline-block;flex:none;width:16px;height:0;border-top:2.5px solid var(--k);border-radius:2px}
.key.ref{border-top:2px dashed var(--k)}
.chart svg{margin-top:.3rem;cursor:crosshair}
.chart svg text{font:12px "Inter",system-ui,sans-serif;fill:var(--muted);font-variant-numeric:tabular-nums}
.chart svg .grid{stroke:#26332f}
.chart svg .axis{stroke:#475651}
.chart svg g.off{display:none}
.chart svg .line{fill:none;stroke-width:2;stroke-linejoin:round;stroke-linecap:round}
.chart svg .line.ref{stroke-width:1.5;stroke-dasharray:6 5;stroke-linecap:butt}
.chart svg .end,.chart svg .lone{stroke:var(--panel);stroke-width:2}
.chart svg .hollow{fill:var(--panel);stroke-width:2}
.chart svg .band.error{fill:url(#hatch-error)}
.chart svg .band.rejected{fill:rgba(229,171,67,.22)}
.chart svg .band.unavailable{fill:url(#hatch-unavailable)}
.chart svg .band-label{font-size:11px;fill:#8a9a93;letter-spacing:.02em}
.chart svg .event line{stroke:var(--amber);stroke-width:1;stroke-dasharray:2 3;opacity:.75}
.chart svg .event path{fill:var(--amber)}
.chart svg .cross{stroke:#6b7c75;stroke-width:1;visibility:hidden}
.chart svg .dots circle{stroke:var(--panel);stroke-width:2}
.keys{display:flex;flex-wrap:wrap;gap:.2rem 1.2rem;font-size:.75rem;color:var(--muted);margin:.1rem 0 .5rem}
.keys span{display:flex;align-items:center;gap:.4rem}
.keys span:last-child{margin-left:auto}
.k-event{width:0;height:12px;border-left:1px dashed var(--amber)}
.k-band{width:14px;height:10px;border-radius:2px}
.k-band.error{background:repeating-linear-gradient(45deg,rgba(235,98,99,.45) 0 1.5px,transparent 1.5px 4px)}
.k-band.rejected{background:rgba(229,171,67,.45)}
.k-band.unavailable{background:repeating-linear-gradient(45deg,rgba(176,190,182,.35) 0 1.5px,transparent 1.5px 4px)}
.tip{position:absolute;pointer-events:none;background:#0d1412;border:1px solid var(--line);border-radius:.5rem;
padding:.55rem .7rem;font-size:.8rem;line-height:1.4;visibility:hidden;z-index:2;min-width:13rem;max-width:24rem;
box-shadow:0 6px 24px rgba(0,0,0,.45)}
.tip .head{font-weight:600}
.tip .subject{color:var(--muted);margin:.1rem 0 .4rem;display:-webkit-box;-webkit-line-clamp:2;-webkit-box-orient:vertical;overflow:hidden}
.tip .row{display:grid;grid-template-columns:16px auto 1fr;gap:.5rem;align-items:center}
.tip .row b{font-weight:600;font-variant-numeric:tabular-nums;text-align:right;white-space:nowrap}
.tip .row span:last-child{color:var(--muted)}
.tip .why{grid-column:2/4;color:var(--muted);font-size:.74rem;margin:-.15rem 0 .2rem}
.tip .event{color:var(--amber);margin-top:.35rem;font-size:.76rem}
details.table{margin-top:.2rem;border-top:1px solid var(--line);padding-top:.5rem}
details.table summary{font-size:.85rem;color:var(--muted)}
.table-note{font-size:.76rem;color:var(--muted);margin:.4rem 0}
.table-note button{font:inherit;color:var(--accent);background:none;border:0;padding:0;cursor:pointer;text-decoration:underline;
text-underline-offset:.2em}
table.data{font-size:.82rem;font-variant-numeric:tabular-nums}
table.data th,table.data td{padding:.35rem .6rem;vertical-align:top}
table.data thead th{font-weight:550;color:var(--muted);white-space:nowrap;vertical-align:bottom}
table.data thead th .key{margin-right:.4rem;vertical-align:middle}
table.data td{text-align:right;white-space:nowrap}
table.data td.missing{color:#d98b8b;cursor:help}
table.data tbody th{font-weight:400;white-space:nowrap}
table.data .when{color:var(--ink)}
table.data .count,table.data .range{color:var(--muted);font-size:.9em}
table.data .range{display:block}
table.data .tag{display:inline-block;margin-left:.4rem;font-size:.72rem;color:var(--amber);border:1px solid rgba(230,201,151,.4);
border-radius:.3rem;padding:0 .3rem;cursor:help}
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
body:not(.show-dev) .dev{display:none!important}
.devtoggle{margin-left:auto;color:var(--muted);font-size:.85rem;display:flex;align-items:center;gap:.4rem;cursor:pointer}
.devtoggle input{accent-color:var(--accent)}
.tally{color:var(--muted);font-size:.9rem;margin:.2rem 0 1rem}.tally b{color:var(--ink);font-weight:600}
.pkg-group{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;margin-bottom:.85rem;overflow:hidden}
.pkg-group h3{font-size:1.05rem;padding:.9rem 1.1rem .5rem;display:flex;gap:.7rem;align-items:baseline}
.pkg-group h3 a{color:var(--ink);text-decoration:none}.pkg-group h3 a:hover{text-decoration:underline}
.pkg-group h3 .code{font-size:.8rem;font-weight:400}
.metric-head,details.metric>summary{display:grid;grid-template-columns:minmax(12rem,1.25fr) minmax(14rem,1.5fr) minmax(9rem,1fr) 10.5rem;
gap:1rem;padding:.6rem 1.1rem;align-items:start}
.metric-head{font-size:.72rem;letter-spacing:.04em;text-transform:uppercase;color:var(--muted);padding-block:.2rem .4rem}
details.metric{border-top:1px solid var(--line)}
details.metric>summary{list-style:none;position:relative;padding-right:2.2rem}
details.metric>summary::-webkit-details-marker{display:none}
details.metric>summary:after{content:"+";position:absolute;right:1.1rem;top:.6rem;color:var(--muted)}
details.metric[open]>summary:after{content:"−"}
details.metric>summary:hover{background:#1d2926}
.metric .what b{display:block;font-weight:600;line-height:1.3}
.metric .goal,.metric .src span,.metric .base small{display:block;font-size:.78rem;color:var(--muted)}
.metric .base{font-size:.85rem;overflow-wrap:anywhere}
.metric .src b{font-weight:550;font-size:.85rem}
.now-row{display:flex;flex-wrap:wrap;align-items:baseline;gap:.15rem .55rem}.now-row+.now-row{margin-top:.35rem}
.now-row .v{font-size:1.05rem;font-weight:600;font-variant-numeric:tabular-nums;white-space:nowrap}
.now-row .v small{font-weight:400;color:var(--muted);font-size:.8em}
.now-row .series{flex-basis:100%;font-size:.76rem;color:var(--muted);line-height:1.3}
.badge{font-size:.72rem;border-radius:.3rem;padding:0 .35rem;white-space:nowrap;border:1px solid}
.badge.good{color:#8fd694;border-color:rgba(83,197,86,.4)}.badge.bad{color:#f09a9a;border-color:rgba(235,98,99,.45)}
.metric-body{padding:.2rem 1.1rem 1rem;border-top:1px dashed var(--line);font-size:.9rem}
.metric-body>p{color:var(--muted);max-width:52rem;margin:.6rem 0}
.metric-body h4{margin:.8rem 0 .3rem}
.metric-body ul{margin:.2rem 0}
table.results{font-size:.82rem}table.results td{vertical-align:top}table.results .muted{display:block}
table.results .num{text-align:right;white-space:nowrap;font-variant-numeric:tabular-nums}
table.results details summary{color:var(--accent);font-size:.78rem}
@media (max-width:52rem){.metric-head{display:none}.metric-head,details.metric>summary{grid-template-columns:1fr 1fr}}
.ev{font-size:.72rem;color:var(--muted);border:1px solid var(--line);border-radius:.3rem;padding:0 .35rem;margin-left:.5rem;
white-space:nowrap;vertical-align:.1em}
.ev.ev-real{color:var(--accent);border-color:rgba(139,227,197,.45)}.ev.ev-literature{color:#a9d6c6}
.confidence{background:var(--panel);border:1px solid var(--line);border-radius:.7rem;padding:1rem 1.1rem .8rem;margin-bottom:1rem}
.confidence h3{font-size:1.1rem}
.confidence>p{color:var(--muted);font-size:.88rem;margin:.2rem 0 .7rem;max-width:52rem}
.confidence>div{display:grid;grid-template-columns:7.5rem 1fr 13.5rem;gap:.8rem;align-items:center;margin:.3rem 0;font-size:.88rem}
.cbar{display:flex;height:.8rem;border-radius:.25rem;background:#26332f;overflow:hidden}
.cbar i,.ckeys i{display:block;height:100%}
.cb-real{background:var(--accent)}.cb-literature{background:rgba(139,227,197,.5)}
.cb-none{background:repeating-linear-gradient(45deg,rgba(176,190,182,.45) 0 2px,rgba(176,190,182,.12) 2px 5px)}
.cb-gap{background:#26332f}
.cnum{color:var(--muted);font-variant-numeric:tabular-nums}.cnum b{color:var(--ink);font-weight:600}
.ckeys{display:flex;flex-wrap:wrap;gap:.3rem 1.2rem;font-size:.78rem;color:var(--muted);margin:.6rem 0 0}
.ckeys>span{display:flex;align-items:center;gap:.4rem}.ckeys i{width:16px;height:10px;border-radius:2px}
@media (max-width:40rem){.confidence>div{grid-template-columns:5.5rem 1fr}.cnum{grid-column:2}}
.counts td,.counts th{text-align:right}.counts td:first-child,.counts th:first-child{text-align:left}
"""

SCRIPT = """
(() => {
  const open = () => { const el = location.hash && document.getElementById(location.hash.slice(1));
    if (el && el.matches('details.metric')) { el.open = true; el.scrollIntoView(); } };
  window.addEventListener('hashchange', open); open();
})();
(() => {
  const box = document.getElementById('show-dev');
  if (!box) return;
  const apply = on => {
    document.body.classList.toggle('show-dev', on);
    document.querySelectorAll('.legend button.dev').forEach(button => {
      button.setAttribute('aria-pressed', on);
      const group = button.closest('.chart').querySelector('svg g[data-series="' + button.dataset.series + '"]');
      if (group) group.classList.toggle('off', !on);
    });
  };
  let saved = false;
  try { saved = localStorage.getItem('physics-show-dev') === '1'; } catch (e) {}
  box.checked = saved;
  apply(saved);
  box.addEventListener('change', () => {
    apply(box.checked);
    try { localStorage.setItem('physics-show-dev', box.checked ? '1' : '0'); } catch (e) {}
  });
})();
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
  if (!source) return;
  const data = JSON.parse(source.textContent);
  const months = 'Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec'.split(' ');
  const day = d => d ? months[+d.slice(5, 7) - 1] + ' ' + +d.slice(8, 10) : '';
  const shown = s => { const b = card.querySelector('.legend button[data-series="' + s + '"]'); return !b || b.getAttribute('aria-pressed') !== 'false'; };
  const colour = s => data.series[s].colour < 0 ? 'var(--ref)' : 'var(--c' + data.series[s].colour + ')';
  card.querySelectorAll('.legend button').forEach(button => button.addEventListener('click', () => {
    const on = button.getAttribute('aria-pressed') !== 'true';
    button.setAttribute('aria-pressed', on);
    const group = svg && svg.querySelector('g[data-series="' + button.dataset.series + '"]');
    if (group) group.classList.toggle('off', !on);
  }));
  const csv = card.querySelector('button.csv');
  if (csv) csv.addEventListener('click', () => {
    const q = v => /[",\\n]/.test(v) ? '"' + v.replace(/"/g, '""') + '"' : v;
    const lines = [['date', 'commit', 'subject', ...data.series.map(s => s.name + ' (' + data.unit + ')')].map(q).join(',')];
    data.all.forEach(row => lines.push(row.map(v => v === null ? '' : String(v)).map(q).join(',')));
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([lines.join('\\n') + '\\n'], {type: 'text/csv'}));
    a.download = card.id.replace(/^chart-/, '') + '.csv';
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  });
  if (!svg || !data.x.length) return;
  const tip = card.querySelector('.tip');
  const cross = svg.querySelector('.cross');
  const dots = svg.querySelector('.dots');
  const ns = 'http://www.w3.org/2000/svg';
  let current = -1;
  const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text !== undefined) e.textContent = text; return e; };
  const show = event => {
    const box = svg.getBoundingClientRect();
    const x = (event.clientX - box.left) * data.width / box.width;
    let best = 0;
    data.x.forEach((value, i) => { if (Math.abs(value - x) < Math.abs(data.x[best] - x)) best = i; });
    current = best;
    cross.setAttribute('x1', data.x[best]); cross.setAttribute('x2', data.x[best]);
    cross.style.visibility = 'visible';
    dots.replaceChildren();
    tip.replaceChildren();
    tip.append(el('div', 'head', [day(data.date[best]), data.commit[best].slice(0, 8)].filter(Boolean).join(' · ')));
    if (data.subject[best]) tip.append(el('div', 'subject', data.subject[best]));
    const order = data.series.map((s, i) => i).sort((a, b) => (data.series[a].colour < 0) - (data.series[b].colour < 0));
    order.forEach(s => {
      const text = data.text[best][s];
      if (text === null || !shown(s)) return;
      if (data.y[best][s] !== null) {
        const dot = document.createElementNS(ns, 'circle');
        dot.setAttribute('cx', data.x[best]); dot.setAttribute('cy', data.y[best][s]); dot.setAttribute('r', 4.5);
        dot.setAttribute('fill', colour(s)); dots.append(dot);
      }
      const row = el('div', 'row');
      const key = el('span', 'key' + (data.series[s].colour < 0 ? ' ref' : ''));
      key.style.setProperty('--k', colour(s));
      const value = el('b', '', text);
      if (data.value[best][s] !== null) { const u = el('small', '', ' ' + data.unit); value.append(u); }
      row.append(key, value, el('span', '', data.series[s].name));
      tip.append(row);
      if (data.note[best][s]) tip.append(el('div', 'why', data.note[best][s]));
    });
    if (data.event[best]) tip.append(el('div', 'event', data.event[best]));
    const cardBox = card.getBoundingClientRect();
    const left = event.clientX - cardBox.left + 16;
    tip.style.left = Math.max(8, left + tip.offsetWidth > cardBox.width - 8 ? event.clientX - cardBox.left - tip.offsetWidth - 16 : left) + 'px';
    tip.style.top = (event.clientY - cardBox.top + 16) + 'px';
    tip.style.visibility = 'visible';
  };
  const hide = () => { tip.style.visibility = 'hidden'; cross.style.visibility = 'hidden'; dots.replaceChildren(); current = -1; };
  svg.addEventListener('pointermove', show);
  svg.addEventListener('pointerleave', hide);
  svg.addEventListener('click', event => {
    show(event);
    if (current >= 0 && /^[0-9a-f]{40}$/.test(data.commit[current])) window.open(data.repo + '/commit/' + data.commit[current], '_blank', 'noopener');
  });
});
"""



def link(url, label):
    return f'<a href="{escape(url, quote=True)}">{escape(str(label))}</a>'


def anchor(metric):
    """Tracked metrics are charts in Progress; package metrics are cards in Package metrics."""
    return ('#chart-' if metric.get('track') else '#metric-') + metric['id']


# Development repos for flex compensation and the forward transform: reference implementations,
# hidden unless the reader asks for them.
DEV_LAYERS = ('flex', 'fwd')

WIDTH, HEIGHT = 900, 290
LEFT, RIGHT, TOP, BOTTOM = 56, 886, 16, 256
MONTHS = 'Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec'.split()


def _format(value, digits=4):
    if value is None:
        return ''
    if abs(value) >= 1000:
        return f'{value:,.0f}'
    text = f'{value:.{digits}g}'
    return text if 'e' not in text else f'{value:.2e}'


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


def _log_ticks(low, high):
    """1-2-5 ticks from the one at or below low to the one at or above high; decades only when
    that many ticks would crowd the axis."""
    first, last = math.floor(math.log10(low)) - 1, math.ceil(math.log10(high)) + 1
    candidates = [float(f'{m}e{k}') for k in range(first, last + 1) for m in (1, 2, 5)]
    below = max(c for c in candidates if c <= low * (1 + 1e-9))
    above = min(c for c in candidates if c >= high * (1 - 1e-9))
    if above == below:  # All values equal: span to the next tick so the axis has a range.
        above = min(c for c in candidates if c > below)
    ticks = [c for c in candidates if below <= c <= above]
    if len(ticks) > 7:
        ticks = sorted({below, above, *(c for c in ticks if math.log10(c).is_integer())})
    return ticks


def _timestamp(date):
    return datetime.fromisoformat(date.replace('Z', '+00:00')).timestamp()


def _day(date):
    return f'{MONTHS[int(date[5:7]) - 1]} {int(date[8:10])}'


def _reading(point):
    """Distinguish a rejected calibration from a failed run or a missing measurement."""
    if point is None:
        return ''
    if point['value'] is None:
        return {'error': 'failed', 'rejected': 'rejected'}.get(point['status'], '—')
    return _format(point['value']) + (' ○' if point['status'] == 'failed' else '')


def line_chart(spec, repo, *, empty='No measurements recorded yet.', compact=False, subjects=None):
    """One line per series over revisions, each revision an equal slot (or recorded order when a
    date is unknown). Lines step at the revision that changed the value and break at failed runs and
    at measurement-protocol changes. A compact chart sits inside a card that already shows its
    title and scope."""
    subjects = subjects or {}
    series = spec['series']
    unit = spec['unit']
    values = [p['value'] for s in series for p in s['points'] if p['value'] is not None]
    title = escape(spec['title'])
    head = '' if compact else (
        f'<h3>{title}</h3><p class="direction">{escape(spec.get("direction", ""))} · {escape(unit)}</p>'
        f'<p class="note">{escape(spec.get("note", ""))}</p>')
    kind = 'chart compact' if compact else 'chart'
    if not values:
        rejected = [s['name'] for s in series if any(p['status'] == 'rejected' for p in s['points'])]
        if rejected:
            empty = 'Calibration rejected for ' + ', '.join(rejected) + '. No applied calibration to score.'
        return f'<figure class="{kind}" id="chart-{escape(spec["id"])}">{head}<p class="empty">{escape(empty)}</p></figure>'
    use_dates = all(p['date'] for s in series for p in s['points'])
    # Revisions in plotting order, shared by all series so the crosshair reads one revision.
    columns = {}
    for s in series:
        for p in s['points']:
            columns.setdefault((p['date'], p['commit']), len(columns))
    history = sorted(columns, key=lambda k: (_timestamp(k[0]), columns[k]) if use_dates else columns[k])
    lookup = [{(p['date'], p['commit']): p for p in s['points']} for s in series]
    # Revisions before the first value of any series (the measurement did not exist or could not run
    # yet) stay in the table but are not plotted.
    skipped = next(i for i, key in enumerate(history)
                   if any((p := table.get(key)) and p['value'] is not None for table in lookup))
    order = history[skipped:]
    index = {key: i for i, key in enumerate(order)}
    slot = (RIGHT - LEFT) / len(order)

    def sx(i):
        return LEFT + slot * (i + .5)

    log = spec.get('scale') == 'log' and min(values) > 0
    clip = None
    if log:
        ticks = _log_ticks(min(values), max(values))
        low, high = ticks[0], ticks[-1]

        def sy(value):
            value = min(max(value, low), high)
            return BOTTOM - (BOTTOM - TOP) * math.log(value / low) / math.log(high / low)
    else:
        low, high = min(values), max(values)
        # A single wild value (a diverged run) would flatten every other point. Clip far outliers
        # to the top of the axis; the table and tooltip keep the true value.
        ordered = sorted(values)
        typical = ordered[min(len(ordered) - 1, int(.9 * len(ordered)))]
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

    parts = []
    # Revisions where every shown series ran but none produced a value: a shaded band, so a stretch
    # of failures reads as such instead of as a silent gap.
    main = [i for i, s in enumerate(series) if not s.get('hidden') and not s.get('reference')] or \
        [i for i, s in enumerate(series) if not s.get('hidden')]
    bands = []
    for i, key in enumerate(order):
        points = [p for p in (lookup[s].get(key) for s in main) if p]
        state = None
        if points and all(p['value'] is None for p in points):
            statuses = {p['status'] for p in points}
            state = next(iter(statuses)) if statuses in ({'error'}, {'rejected'}) else 'unavailable'
        if state and bands and bands[-1][2] == state and bands[-1][1] == i - 1:
            bands[-1][1] = i
        elif state:
            bands.append([i, i, state])
    for start, end, state in bands:
        x0, width = LEFT + slot * start, slot * (end - start + 1)
        count = end - start + 1
        name = {'error': 'Runs failed', 'rejected': 'Rejected', 'unavailable': 'No value'}[state]
        parts.append(f'<rect class="band {state}" x="{x0:.1f}" y="{TOP}" width="{width:.1f}" height="{BOTTOM - TOP}"/>')
        text = f'{name} · {count} revisions' if count > 1 and width >= 190 else name if width >= 90 else ''
        if text:
            parts.append(f'<text class="band-label" x="{x0 + width / 2:.1f}" y="{TOP + 16}" text-anchor="middle">{text}</text>')
    for t in ticks:
        parts.append(f'<line class="grid" x1="{LEFT}" x2="{RIGHT}" y1="{sy(t):.1f}" y2="{sy(t):.1f}"/>'
                     f'<text x="{LEFT - 8}" y="{sy(t) + 4:.1f}" text-anchor="end">{_format(t)}</text>')
    parts.append(f'<line class="axis" x1="{LEFT}" x2="{RIGHT}" y1="{BOTTOM}" y2="{BOTTOM}"/>')
    labels, last = [], -1e9
    if use_dates:
        for i, key in enumerate(order):
            if (i == 0 or key[0][:10] != order[i - 1][0][:10]) and sx(i) - last >= 76:
                labels.append((sx(i), _day(key[0][:10])))
                last = sx(i)
    else:
        picks = dict.fromkeys(round(i * (len(order) - 1) / 3) for i in range(4)) if len(order) > 1 else [0]
        labels = [(sx(i), order[i][1][:8]) for i in picks]
    for x, text in labels:
        anchor = 'start' if x < LEFT + 30 else 'end' if x > RIGHT - 30 else 'middle'
        parts.append(f'<line class="axis" x1="{x:.1f}" x2="{x:.1f}" y1="{BOTTOM}" y2="{BOTTOM + 5}"/>'
                     f'<text x="{x:.1f}" y="{BOTTOM + 21}" text-anchor="{anchor}">{escape(text)}</text>')
    changes = {}
    for event in spec.get('events', ()):
        key = (event['date'], event['commit'])
        changes[key] = f'{changes[key]} {event["text"]}' if key in changes else event['text']
    events = {index[key]: text for key, text in changes.items() if key in index}
    for i, text in events.items():
        x = LEFT + slot * i
        parts.append(f'<g class="event"><line x1="{x:.1f}" x2="{x:.1f}" y1="{TOP}" y2="{BOTTOM}"/>'
                     f'<path d="M{x:.1f},{TOP - 6}l5,6l-5,6l-5,-6z"/><title>{escape(text)}</title></g>')
    clipped = 0
    over_limit = False
    for si, s in enumerate(series):
        colour = 'var(--ref)' if s.get('reference') else f'var(--c{s.get("colour", si) % 8})'
        segments, current, protocol = [], [], None
        for i, key in enumerate(order):
            p = lookup[si].get(key)
            if p is None:
                continue
            if p['value'] is None:
                if current:
                    segments.append(current)
                current = []
                continue
            # Measurements under different protocols never share a line.
            if current and p.get('protocol') != protocol:
                segments.append(current)
                current = []
            current.append((i, p))
            protocol = p.get('protocol')
        if current:
            segments.append(current)
        path, marks = [], []
        for segment in segments:
            first, p0 = segment[0]
            path.append(f'M{sx(first):.1f},{sy(p0["value"]):.1f}')
            path += [f'H{sx(i):.1f}V{sy(p["value"]):.1f}' for i, p in segment[1:]]
            if len(segment) == 1:
                marks.append(f'<circle class="lone" cx="{sx(first):.1f}" cy="{sy(p0["value"]):.1f}" r="3.5" fill="{colour}"/>')
            for i, p in segment:
                x, y = sx(i), sy(p['value'])
                if clip is not None and p['value'] > clip:
                    clipped += 1
                    marks.append(f'<path d="M{x - 5:.1f},{TOP + 7:.1f}L{x:.1f},{TOP - 1:.1f}L{x + 5:.1f},{TOP + 7:.1f}Z" '
                                 f'fill="{colour}"><title>{escape(_format(p["value"]))} {escape(unit)}, above the axis</title></path>')
                elif p['status'] == 'failed':
                    over_limit = True
                    marks.append(f'<circle class="hollow" cx="{x:.1f}" cy="{y:.1f}" r="4" stroke="{colour}"/>')
        if segments:
            i, p = segments[-1][-1]
            marks.append(f'<circle class="end" cx="{sx(i):.1f}" cy="{sy(p["value"]):.1f}" r="4" fill="{colour}"/>')
        off = ' off' if s.get('hidden') else ''
        ref = ' ref' if s.get('reference') else ''
        parts.append(f'<g class="series{off}" data-series="{si}"><path class="line{ref}" stroke="{colour}" '
                     f'd="{"".join(path)}"/>{"".join(marks)}</g>')
    parts.append(f'<line class="cross" x1="0" x2="0" y1="{TOP}" y2="{BOTTOM}"/><g class="dots"></g>')
    svg = (f'<svg viewBox="0 0 {WIDTH} {HEIGHT}" role="img" aria-label="{title}, by revision">'
           f'{"".join(parts)}</svg>')
    keys = []
    if events:
        keys.append('<span><i class="k-event"></i>Measurement protocol changed; the line breaks there</span>')
    if any(b[2] == 'error' for b in bands):
        keys.append('<span><i class="k-band error"></i>Every run failed</span>')
    if any(b[2] == 'rejected' for b in bands):
        keys.append('<span><i class="k-band rejected"></i>Calibration rejected before application</span>')
    if any(b[2] == 'unavailable' for b in bands):
        keys.append('<span><i class="k-band unavailable"></i>No value (not scored, or some runs failed)</span>')
    if over_limit:
        keys.append('<span>○ Over its acceptance limit</span>')
    if clipped:
        keys.append(f'<span>▲ {clipped} value{"s" if clipped > 1 else ""} above the axis</span>')
    if skipped:
        keys.append(f'<span>{skipped} earlier revision{"s" if skipped > 1 else ""} without a value are only in the data table</span>')
    keys.append('<span>One step per main revision · hover for values · click to open the commit</span>' if use_dates
                else '<span>In recorded order · hover for values</span>')

    position = {key: i for i, key in enumerate(history)}

    def latest(si):
        # From the whole history: a series may have no point in the plotted revisions.
        p = max(series[si]['points'], key=lambda p: position[(p['date'], p['commit'])])
        where = (f'{_day(p["date"][:10])} · ' if use_dates else '') + p['commit'][:8]
        if p['value'] is None:
            return _reading(p), f'Latest revision {where}: {p.get("note") or p["status"]}'
        over = ' ○' if p['status'] == 'failed' else ''
        return (f'{_format(p["value"], 3)}{over} <small>{escape(unit)}</small>',
                f'Latest revision {where}: {_format(p["value"])} {unit}{", over its acceptance limit" if over else ""}')

    def swatch(si, s):
        colour = 'var(--ref)' if s.get('reference') else f'var(--c{s.get("colour", si) % 8})'
        return f'<span class="key{" ref" if s.get("reference") else ""}" style="--k:{colour}"></span>'

    chips, detail_chips = [], []
    for si, s in enumerate(series):
        now, about = latest(si)
        (detail_chips if s.get('detail') else chips).append(f'<button type="button"{" class=dev" if s.get("dev") else ""} data-series="{si}" aria-pressed="{str(not s.get("hidden")).lower()}" '
                     f'title="{escape(about, quote=True)}">{swatch(si, s)}<span class="name">{escape(s["name"])}</span>'
                     f'<span class="now">{now}</span></button>')
    hover = {'unit': unit, 'repo': repo, 'width': WIDTH,
             'x': [round(sx(i), 1) for i in range(len(order))],
             'date': [key[0][:10] if use_dates else '' for key in order],
             'commit': [key[1] for key in order],
             'subject': [subjects.get(key[1], '') for key in order],
             'series': [{'name': s['name'], 'colour': -1 if s.get('reference') else s.get('colour', si) % 8}
                        for si, s in enumerate(series)],
             'value': [[None if (p := table.get(key)) is None else p['value'] for table in lookup] for key in order],
             'text': [[None if (p := table.get(key)) is None else _reading(p) for table in lookup] for key in order],
             'y': [[None if (p := table.get(key)) is None or p['value'] is None else round(sy(p['value']), 1)
                    for table in lookup] for key in order],
             'note': [[None if (p := table.get(key)) is None else p.get('note') for table in lookup] for key in order],
             'event': [events.get(i) for i in range(len(order))],
             # Every revision, including those before the first value, for the CSV download.
             'all': [[key[0][:10] if use_dates else '', key[1], subjects.get(key[1], ''),
                      *[None if (p := table.get(key)) is None else p['value'] if p['value'] is not None
                        else _reading(p) for table in lookup]] for key in history]}
    # The table merges consecutive revisions that read the same, newest first.
    groups = []
    for i, key in enumerate(history):
        cells = tuple(_reading(table.get(key)) for table in lookup)
        if groups and groups[-1]['cells'] == cells and key not in changes:
            groups[-1]['end'] = i
        else:
            groups.append({'start': i, 'end': i, 'cells': cells})

    def revision(i):
        commit = history[i][1]
        return link(f'{repo}/commit/{commit}', commit[:8]) if len(commit) == 40 else escape(commit)

    rows = []
    for group in reversed(groups):
        start, end = group['start'], group['end']
        count = end - start + 1
        if use_dates:
            oldest, newest = _day(history[start][0][:10]), _day(history[end][0][:10])
            when = oldest if oldest == newest else f'{oldest} – {newest}'
        else:
            when = ''
        if count == 1:
            label = f'<span class="when">{when}</span> {revision(end)}'
        else:
            label = (f'<span class="when">{when}</span> <span class="count">{count} revisions</span>'
                     f'<span class="range">{revision(start)} … {revision(end)}</span>')
        change = changes.get(history[start])
        if change:
            label += f'<span class="tag" title="{escape(change, quote=True)}">protocol changed</span>'
        cells = []
        for table in lookup:
            p = table.get(history[end])
            note = p.get('note') if p else None
            missing = ' class="missing"' if p and p['value'] is None else ''
            about = f' title="{escape(note, quote=True)}"' if note else ''
            cells.append(f'<td{missing}{about}>{escape(_reading(p))}</td>')
        rows.append(f'<tr{" class=event" if change else ""}><th scope="row">{label}</th>{"".join(cells)}</tr>')
    header = ''.join(f'<th scope="col">{swatch(si, s)}{escape(s["name"])}</th>' for si, s in enumerate(series))
    data = json.dumps(hover, separators=(',', ':')).replace('</', '<\\/')
    more = (f'<details class="more"><summary>{escape(spec.get("details_label", "Show each line"))} · '
            f'{len(detail_chips)}</summary><div class="legend">{"".join(detail_chips)}</div></details>'
            if detail_chips else '')
    legend = f'<div class="legend">{"".join(chips)}{more}</div>'
    payload = f'<script type="application/json">{data}</script>'
    plot = (payload if len(order) == 1 else  # One revision is a value, not a trend: the chips carry it.
            f'{svg}<p class="keys">{"".join(keys)}</p><div class="tip" role="status"></div>{payload}')
    plural = 's' if len(history) > 1 else ''
    if compact:  # The card's own results table follows.
        return f'<figure class="{kind}" id="chart-{escape(spec["id"])}">{legend}{plot}</figure>'
    return (f'<figure class="{kind}" id="chart-{escape(spec["id"])}">{head}{legend}{plot}'
            f'<details class="table"><summary>Data table · {len(history)} revision{plural}</summary>'
            f'<p class="table-note">Consecutive revisions with identical readings share a row. Hover a cell for notes '
            f'and failure reasons. <button type="button" class="csv">Download all revisions as CSV</button></p>'
            f'<div class="scroll"><table class="data"><thead><tr><th scope="col">Revisions</th>{header}</tr></thead>'
            f'<tbody>{"".join(rows)}</tbody></table></div></details></figure>')


def package_metrics(data, repo, blob, evidence, dates):
    """Work-package acceptance metrics as a scorecard grouped by package: one row per metric with its
    goal, latest result per series, baseline and where the numbers come from. A row expands to the
    scope, evidence and every recorded result, with consecutive identical CI results merged."""
    metrics = [m for m in data['metrics'] if not m.get('track')]
    rows_by_metric = defaultdict(list)
    for position, row in enumerate(data['history']):
        if not physics_progress_tracked(data, row['metric']):
            rows_by_metric[row['metric']].append((position, row))

    def when(row, position):
        date = row.get('date') or dates.get(row['commit'])
        return (_timestamp(date) if date else 0, position)

    def outcome(row):
        if row['value'] is None:
            return '<span class="badge bad">✕ failed to run</span>'
        if row['status'] == 'failed':
            return '<span class="badge bad">✕ over limit</span>'
        if row['status'] == 'passed':
            return '<span class="badge good">✓ within limit</span>'
        return ''

    def reading(row, unit):
        if row['value'] is None:
            return '<span class="muted">no value</span>'
        return f'{escape(_format(row["value"]))} <small>{escape(unit)}</small>'

    def day(row):
        date = row.get('date') or dates.get(row['commit'])
        return _day(date[:10]) if date else ''

    groups = []
    placed = set()
    for package in data['packages']:
        mine = [m for m in metrics if m['id'] not in placed and set(m['map_ids']) & set(package['map_ids'])]
        placed.update(m['id'] for m in mine)
        if mine:
            title = f'<a href="#{escape(package["id"])}">{escape(package["name"])}</a>'
            groups.append((title, '/'.join(package['map_ids']), mine))
    rest = [m for m in metrics if m['id'] not in placed]
    if rest:
        ids = sorted({i for m in rest for i in m['map_ids']})
        groups.append(('Outside the work packages', '/'.join(ids), rest))

    counts = {'metrics': len(metrics), 'measured': 0, 'over': 0, 'ci': 0}
    blocks = []
    for title, ids, mine in groups:
        items = []
        for m in mine:
            recorded = sorted(rows_by_metric[m['id']], key=lambda item: when(item[1], item[0]))
            latest = {}
            for _, row in recorded:
                latest[row['series']] = row
            ci = any(row.get('attempt') for _, row in recorded)
            if latest:
                counts['measured'] += 1
            counts['over'] += any(r['status'] == 'failed' for r in latest.values())
            counts['ci'] += ci
            if latest:
                now = ''.join(f'<div class="now-row"><span class="v">{reading(r, m["unit"])}</span>{outcome(r)}'
                              f'<span class="series">{escape(name)}</span></div>' for name, r in latest.items())
            else:
                now = '<span class="muted">Not measured yet</span>'
            commits = {row['commit'] for _, row in recorded}
            if ci:
                first = day(recorded[0][1])
                source = (f'<b>CI, every commit</b><span>{len(commits)} revision{"s" if len(commits) > 1 else ""}'
                          f'{" since " + first if first else ""}</span>')
            elif recorded:
                newest = recorded[-1][1]
                report = 'report' if len({r['source'] for _, r in recorded}) == 1 else 'reports'
                source = (f'<b>Research {report}</b><span>{len(recorded)} result{"s" if len(recorded) > 1 else ""}'
                          f'{", latest " + day(newest) if day(newest) else ""}</span>')
            else:
                source = '<b>No producer yet</b><span>Baseline from evidence only</span>'
            table = ''
            if recorded:
                # Consecutive results of one series that read the same share a row.
                merged = []
                order = list(dict.fromkeys(row['series'] for _, row in recorded))
                for _, row in sorted(recorded, key=lambda item: order.index(item[1]['series'])):
                    key = (row['series'], row['value'], row['status'], row['source'], row.get('revision_role'),
                           row['fingerprint'])
                    if merged and merged[-1]['key'] == key:
                        merged[-1]['rows'].append(row)
                    else:
                        merged.append({'key': key, 'rows': [row]})
                lines = []
                merged.sort(key=lambda g: (order.index(g['key'][0]), -when(g['rows'][-1], 0)[0]))
                for group in merged:
                    first, last = group['rows'][0], group['rows'][-1]
                    count = len(group['rows'])
                    span = day(first) if day(first) == day(last) else f'{day(first)} – {day(last)}'
                    revs = link(f'{repo}/commit/{last["commit"]}', last['commit'][:8])
                    if count > 1:
                        revs = (f'{link(f"{repo}/commit/{first["commit"]}", first["commit"][:8])} … {revs}'
                                f' <span class="muted">· {count} revisions</span>')
                    role = f'<span class="muted">{escape(last["revision_role"])}</span>' if last.get('revision_role') else ''
                    note = f'<span class="muted">{escape(last["detail"])}</span>' if last.get('detail') else ''
                    inputs = escape(json.dumps(last['protocol'], ensure_ascii=False, indent=2))
                    lines.append(
                        f'<tr><td>{escape(last["series"])}</td><td>{span}<br>{revs}{role}</td>'
                        f'<td class="num">{reading(last, m["unit"])}</td><td>{outcome(last) or "reported"}{note}</td>'
                        f'<td>{link(blob(last["source"]), "Source")}<details><summary>Protocol '
                        f'{escape(last["experiment_fingerprint"][:8])}</summary><pre>{inputs}</pre></details></td></tr>')
                table = ('<div class="scroll"><table class="results"><thead><tr><th>Series</th><th>Revisions</th>'
                         '<th class="num">Value</th><th>Outcome</th><th>Provenance</th></tr></thead>'
                         f'<tbody>{"".join(lines)}</tbody></table></div>')
            else:
                table = '<p class="muted">No result recorded. The baseline comes from the evidence above.</p>'
            items.append(
                f'<details class="metric" id="metric-{escape(m["id"])}"><summary>'
                f'<span class="what"><b>{escape(m["name"])}</b><span class="goal">{escape(m["direction"])}</span></span>'
                f'<span class="now">{now}</span>'
                f'<span class="base">{escape(m["baseline"])}</span>'
                f'<span class="src">{source}</span></summary>'
                f'<div class="metric-body"><p>{escape(m["scope"])}</p><h4>Evidence</h4>{evidence(m["evidence"])}'
                f'<h4>Recorded results</h4>{table}</div></details>')
        blocks.append(f'<div class="pkg-group"><h3>{title} <span class="code">{escape(ids)}</span></h3>'
                      f'<div class="metric-head"><span>Metric and goal</span><span>Latest result</span>'
                      f'<span>Baseline</span><span>Source</span></div>{"".join(items)}</div>')
    summary = (f'<p class="tally"><b>{counts["metrics"]}</b> metrics · <b>{counts["measured"]}</b> measured · '
               f'<b>{counts["metrics"] - counts["measured"]}</b> not measured yet · '
               f'<b>{counts["over"]}</b> over their limit · <b>{counts["ci"]}</b> measured by CI on every commit</p>')
    return ('<section id="benchmarks"><h2>Package metrics</h2>'
            '<p class="intro">The acceptance measurements of individual work packages. Unlike the progress plots, '
            'most are not tracked per commit: they are single results from research runs, transcribed with '
            'their tested revision and inputs. A metric without a result shows the baseline its evidence '
            'reports. Expand a row for its scope, evidence and every recorded result.</p>'
            f'{summary}{"".join(blocks)}</section>')


EVIDENCE_WORDS = {'real': ('Real data', 'The effect was measured, or fitted to data from a real machine. '
                                         'That does not validate each layer\'s model of it.'),
                  'literature': ('Literature', 'Backed by published values or analysis, not by our own measurements.'),
                  'none': ('No physical evidence', 'Only simulation results or nothing yet. Simulation is not physical evidence.')}


def evidence_badge(kind):
    word, tip = EVIDENCE_WORDS[kind]
    return f'<span class="ev ev-{kind}" title="{escape(tip, quote=True)}">{word}</span>'


def coverage_confidence(data, layer_names):
    """Coverage and confidence together: per layer, the modelled phenomena split by how strong their
    physical evidence is, against everything PHYSICS.md defines."""
    total = data['coverage']['total']
    counts = data['coverage_confidence']
    rows = []
    for layer, name in layer_names.items():
        parts = counts[layer]
        modelled = sum(parts.values())
        bars = ''.join(f'<i class="cb-{kind}" style="width:{100 * parts[kind] / total:.2f}%" '
                       f'title="{parts[kind]} {EVIDENCE_WORDS[kind][0].lower()}"></i>' for kind in parts)
        dev = ' class="dev"' if layer in DEV_LAYERS else ''
        rows.append(f'<div{dev}><span class="cname">{escape(name)}</span><span class="cbar">{bars}</span>'
                    f'<span class="cnum"><b>{modelled}</b> modelled · <b>{parts["real"]}</b> with real data</span></div>')
    keys = ''.join(f'<span><i class="cb-{kind}"></i><span class="term" tabindex="0" data-tip="{escape(tip, quote=True)}">'
                   f'{word}</span></span>' for kind, (word, tip) in EVIDENCE_WORDS.items())
    return (f'<div class="confidence"><h3>Coverage by physical evidence</h3><p>How many of the {total} physical effects '
            f'each part of the software models, coloured by the evidence that the effect is real. This is evidence about '
            f'the effect, not a check that each part models it correctly.</p>{"".join(rows)}<p class="ckeys">{keys}<span><i class="cb-gap"></i>Not modelled</span></p></div>')


def physics_progress_tracked(data, metric_id):
    return any(m['id'] == metric_id and m.get('track') for m in data['metrics'])


def plot_browser(sections, repo, layer_names, subjects=None):
    """All progress charts in one viewer: a tab per question, a menu of plots, one chart shown.
    Without JavaScript every chart stays visible in order."""
    tabs, panels, menu = [], [], []
    for index, section in enumerate(sections):
        plots = []
        for spec in section['charts']:
            plots.append({'id': spec['id'], 'label': spec.get('menu') or spec['title']})
            panels.append(f'<div class="plot" data-category="{escape(section["id"])}" data-plot="{escape(spec["id"])}">'
                          f'{line_chart(spec, repo, subjects=subjects)}</div>')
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

    def dev(layer):
        return ' class="dev"' if layer in DEV_LAYERS else ''

    layer_names = {'sim': 'Simulator', 'flex': 'Flex', 'fwd': 'Forward', 'rrf': 'RRF',
                   'klipper': 'Klipper', 'autocal': 'Autocal'}
    def layer_indicators(implementation):
        badges = []
        for layer, status in implementation.items():
            label = escape(layer_names[layer])
            state = escape(status)
            badges.append(f'<span class="layer{" dev" if layer in DEV_LAYERS else ""}" data-status="{state}" title="{label} · {state}">'
                          f'{escape(layer)}<small>{state}</small></span>')
        return '<span class="layers">' + ''.join(badges) + '</span>'

    matrix = {row["id"]: row for row in data["map_rows"]}
    map_url = blob('PHYSICS_implementation_map.md')
    inventory = []
    for row in matrix.values():
        cells = ''.join(f'<dt{dev(key)}>{name}</dt><dd{dev(key)}>{escape(row["implementation"][key])} · {escape(row[key])}</dd>'
                        for key, name in layer_names.items())
        metrics = [link(anchor(m), m['name']) for m in data['metrics'] if row['id'] in m['map_ids']]
        gaps = [link(f'{map_url}#{target}', label) for label, target in gap_references(row)]
        gap_row = f'<dt>Map gaps and exceptions</dt><dd>{" · ".join(gaps)}</dd>' if gaps else ''
        inventory.append(f'<details id="phenomenon-{escape(row["id"])}"><summary>'
                         f'{escape(row["id"])} · {escape(row["name"])}{evidence_badge(row["evidence_class"])}'
                         f'{layer_indicators(row["implementation"])}</summary><dl>{cells}'
                         f'<dt>Evidence</dt><dd>{escape(row["evidence"])}</dd>{gap_row}</dl>'
                         f'{" · ".join(metrics)}</details>')
    packages = []
    labels = {package['id']: physics_dependencies.package_label(package) for package in data['packages']}
    for package in data['packages']:
        val = package['validation']
        impl = ''.join(f'<dt{dev(k)}>{escape(layer_names.get(k, k))}</dt><dd{dev(k)}>{escape(v)}</dd>'
                       for k, v in package['implementation'].items())
        definitions = []
        for map_id in package['map_ids']:
            row = matrix[map_id]
            cells = ''.join(f'<dt{dev(key)}>{name}</dt><dd{dev(key)}>{escape(row[key])}</dd>' for key, name in layer_names.items())
            definitions.append(f'<h4>{escape(map_id)} · {escape(row["name"])}</h4><dl>{cells}</dl>')
        related = [link(anchor(m), m['name']) for m in data['metrics']
                   if set(m['map_ids']).intersection(package['map_ids'])]
        validations = ''.join(f'<dt>{escape(k.replace("_", " ").capitalize())}</dt><dd>{escape(v)}</dd>'
                              for k, v in val.items())
        tests = ''.join(f'<li>{link(blob(p), PurePosixPath(p).name)}</li>' for p in package['tests'])
        gaps = [link(map_url + '#' + i.lower(), i) for i in package['open_gaps'] + package['exceptions']]
        summary = package['summary']
        overview = [('Established', escape(summary['established'])), ('Remaining', escape(summary['remaining']))]
        for term, items in physics_dependencies.card_lines(package, data['dependencies'], labels):
            texts = [f'<a href="#{escape(target, quote=True)}">{escape(text)}</a>' if target else escape(text)
                     for text, target in items]
            overview.append((term, ' · '.join(texts) + ' <a href="#dependencies" title="Dependency graph">↗</a>'))
        overview.append(('Evidence', escape(summary['evidence'])))
        overview_rows = ''.join(f'<span class="term">{term}</span><span>{text}</span>' for term, text in overview)
        packages.append(f'''<details class="card" id="{escape(package['id'])}"><summary>
<span class="row"><strong>{escape(package['name'])}</strong><span class="code">{escape('/'.join(package['map_ids']))}</span></span>
{layer_indicators(package['implementation'])}<span class="overview">{overview_rows}</span>
<span class="expand" aria-hidden="true"></span></summary><div class="body">
<h3>Implementation</h3><dl>{impl}</dl>
<details><summary>Mechanisms and activation gates</summary>{''.join(definitions)}</details>
<h3>Validation</h3><dl>{validations}</dl>
<h4>Benchmarks</h4>{' · '.join(related) or 'No scoped metric recorded'}
<h4>Tests</h4><ul>{tests}</ul><h4>Evidence</h4>{evidence(package['evidence'])}
<h4>Map gaps and exceptions</h4>{' · '.join(gaps) or 'None recorded'}
<div class="quick">{link(blob(package['work_package']), 'Work package')}</div></div></details>''')

    by_id = {p['id']: p for p in data['packages']}
    names = {row['id']: row['name'] for row in data['map_rows']}
    dependency_section = physics_dependencies.html(by_id, data['dependencies'], blob('physics/status.json'), map_url, names)
    ready_section = physics_dependencies.ready_html(by_id, data['dependencies'], data.get('terms', {}),
                                                    physics_dependencies.ABLATION_NOTE)
    confidence = coverage_confidence(data, layer_names)
    package_section = package_metrics(data, repo, blob, evidence, data.get('commit_dates') or {})
    sections = data.get('progress') or physics_progress.build(data)
    plot_app = plot_browser(sections, repo, layer_names, data.get('commit_subjects'))
    return f'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Physics Completion · Hangprinter</title><style>{STYLE}{physics_dependencies.STYLE}</style></head>
<body><svg width="0" height="0" style="position:absolute" aria-hidden="true"><defs>
<pattern id="hatch-error" width="7" height="7" patternUnits="userSpaceOnUse" patternTransform="rotate(45)"><rect width="7" height="7" fill="rgba(235,98,99,.04)"/><line x1="0" y1="0" x2="0" y2="7" stroke="rgba(235,98,99,.22)" stroke-width="1.5"/></pattern>
<pattern id="hatch-unavailable" width="7" height="7" patternUnits="userSpaceOnUse" patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="7" stroke="rgba(176,190,182,.12)" stroke-width="1.5"/></pattern>
</defs></svg><header><h1>Physics Completion</h1><nav aria-label="Dashboard">
<a href="#ready">Ready to work on</a><a href="#inventory">Phenomenon inventory</a><a href="#dependencies">Dependencies</a><a href="#packages">Work packages</a><a href="#benchmarks">Package metrics</a><a href="#plots">Progress plots</a>
{link(blob("PHYSICS_implementation_map.md"), "Implementation map")}
<label class="devtoggle"><input type="checkbox" id="show-dev"> Show development repos (flex, fwd)</label></nav></header>
<main>{ready_section}<section id="inventory"><h2>Phenomenon inventory</h2>
{confidence}
<p>{link(blob("Kinematics_spaces_lists.md#the-implemented-motion-transform"), "Motion transform and spaces")} ·
{link(blob("PHYSICS_implementation_map.md#overview-matrix"), "Activation gates, tests and evidence")}</p>
{''.join(inventory)}</section>{dependency_section}<section id="packages"><h2>Work packages</h2><div class="grid">{''.join(packages)}</div></section>
{package_section}
{plot_app}</main>
<footer>{link(blob("physics/status.json"), "Status registry")} · {link(blob("physics/evidence.json"), "Evidence registry")}</footer>
<script>{SCRIPT}{physics_dependencies.SCRIPT}</script>
</body></html>
'''
