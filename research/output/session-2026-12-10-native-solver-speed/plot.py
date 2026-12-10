"""Render a self-contained summary of native phase time and candidate wall time."""
import argparse
import html
import json
from pathlib import Path

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("summary", type=Path)
p.add_argument("output", type=Path)
args = p.parse_args()
summary = json.loads(args.summary.read_text())
data = summary["workloads"]
palette = ("var(--chart-1)", "var(--chart-2)", "var(--chart-3)", "var(--chart-4)", "var(--chart-5)")
names = {"direct": "3×3 solve", "coupled": "Coupled, 1 µN",
         "tuned": "Coupled, 1 mN", "adaptive-tuned": "Adaptive, 1 mN",
         "adaptive-0.0001": "Adaptive, 0.1 mN"}
cells = []
for k, value in data.items():
    machine, workload = k.split("-")
    label = machine.upper() + (" logo" if workload == "logo" else " torque probe")
    profile = value["profile"]
    sweeps = profile["native_fractions"]["row_sweeps"]
    first = profile["native_fractions"]["first_sweep"]
    parts = [(first, palette[0], f"First sweep {first:.1%}"),
             (sweeps - first, palette[1], f"Later sweeps {sweeps-first:.1%}"),
             (1-sweeps, "var(--muted)", f"Other native work {1-sweeps:.1%}")]
    bars = "".join(f'<span style="width:{w:.5%};background:{c}" title="{html.escape(t)}"></span>' for w,c,t in parts)
    cells.append(f'<div class="name">{label}</div><div class="bar" role="img" aria-label="{label}, {sweeps:.1%} row sweeps">{bars}</div><div class="result">{sweeps:.0%}</div>')
phase_html = "".join(cells)
timing = []
for k, value in data.items():
    machine, workload = k.split("-")
    label = machine.upper() + (" logo" if workload == "logo" else " torque probe")
    rows = []
    for i, (v, name) in enumerate(names.items()):
        r = summary["paired"].get(v + "-" + k)
        if r:
            speed = r["wallMs_speedup"]["median"]
            span = r["wallMs_speedup"]
            title = f"{span['min']:.2f}–{span['max']:.2f}× across {len(r['pairs'])} pairs"
            rows.append(f'<div class="small">{name}</div><div class="track" title="{title}"><span style="width:{min(3,speed)/3:.3%};background:{palette[i%len(palette)]}"></span></div><div class="result">{speed:.2f}×</div>')
    if rows:
        timing.append(f'<section><h3>{label}</h3><div class="grid">{"".join(rows)}</div></section>')

args.output.write_text(f"""<!doctype html>
<html lang="en"><meta charset="utf-8"><title>Native solver benchmark</title>
<style>
:root {{color:var(--foreground);font:14px var(--font-sans);}}
body {{margin:0;}}
h2 {{font-size:16px;margin:12px 0 8px;}}
h3 {{font-size:13px;font-weight:650;margin:10px 0 5px;}}
p {{font-size:12px;margin:5px 0 10px;}}
.grid {{display:grid;grid-template-columns: minmax(116px, 1fr) 4fr 42px;gap:4px 8px;align-items:center;}}
.name {{font-size:12px;}} .small {{font-size:11px;}}
.result {{text-align:right;font-size:12px;font-variant-numeric:tabular-nums;}}
.bar,.track {{display:flex;height:10px;border-radius:4px;overflow:hidden;background:var(--muted);}}
.track {{height:8px;}}
.legend {{display:flex;flex-wrap:wrap;gap:8px;font-size:11px;margin:8px 0;}}
.legend i {{display:inline-block;width:10px;height:7px;margin-right:4px;}}
.cards {{display:grid;grid-template-columns:repeat(auto-fit,minmax(265px,1fr));gap:4px 18px;}}
</style>
<h2>Where native physics spends its time</h2>
<div class="grid">{phase_html}</div>
<div class="legend"><span><i style="background:{palette[0]}"></i>First sweep</span>
<span><i style="background:{palette[1]}"></i>Later sweeps</span><span><i style="background:var(--muted)"></i>Other native work</span></div>
<h2>Headless world speed relative to baseline</h2>
<p>Each track ends at 3×. Each bar shows baseline time divided by candidate time, using the median of five pairs.</p>
<div class="cards">{"".join(timing)}</div>
</html>
""")
