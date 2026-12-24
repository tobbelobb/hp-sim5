// F2: the app's reference path / quality reference (parseGcodeText) drops G2/G3 arcs,
// although the compile path that now feeds every print (scripts/compile_gcode.py -> RRF)
// executes them (see rrf_arc_check.py). A perfectly executed arc-fitted print is then
// scored against chords, and the arc's filament is missing from the reference.
//
// Run: node <this file>    (pure JS, < 1 s). Exit 1 while the defect is present.
import { parseGcodeText } from '../../../../../hp-sim-3d/app/inspectionToolsController.js';
import { QualityMonitor } from '../../../../../hp-sim-3d/app/quality-monitor.js';

const E_PER_MM = 0.05;
// Rounded 40 x 40 mm square, corner radius 10 mm, as arc fitting (PrusaSlicer "Arc fitting",
// ArcWelder, Klipper gcode_arcs users) writes it. Arcs use I/J centre offsets.
const r = 10;
const legs = [
  { kind: 'line', to: [30, 0] },
  { kind: 'arc', cmd: 'G3', to: [40, 10], c: [30, 10] },
  { kind: 'line', to: [40, 30] },
  { kind: 'arc', cmd: 'G3', to: [30, 40], c: [30, 30] },
  { kind: 'line', to: [10, 40] },
  { kind: 'arc', cmd: 'G3', to: [0, 30], c: [10, 30] },
  { kind: 'line', to: [0, 10] },
  { kind: 'arc', cmd: 'G3', to: [10, 0], c: [10, 10] },
];
const start = [10, 0];
let arcGcode = `G90\nM83\nG1 X${start[0]} Y${start[1]} Z0.2 F3000\n`;
let polyGcode = arcGcode;
const truePath = [[...start]];
let p = [...start];
let totalE = 0;
for (const leg of legs) {
  if (leg.kind === 'line') {
    const len = Math.hypot(leg.to[0] - p[0], leg.to[1] - p[1]);
    const e = len * E_PER_MM;
    arcGcode += `G1 X${leg.to[0]} Y${leg.to[1]} E${e.toFixed(5)}\n`;
    polyGcode += `G1 X${leg.to[0]} Y${leg.to[1]} E${e.toFixed(5)}\n`;
    truePath.push([...leg.to]);
    totalE += e;
  } else {
    const e = (Math.PI / 2) * r * E_PER_MM;
    const [i, j] = [leg.c[0] - p[0], leg.c[1] - p[1]];
    arcGcode += `${leg.cmd} X${leg.to[0]} Y${leg.to[1]} I${i} J${j} E${e.toFixed(5)}\n`;
    const a0 = Math.atan2(p[1] - leg.c[1], p[0] - leg.c[0]);
    const n = 32;
    for (let k = 1; k <= n; k += 1) {
      const a = a0 + (Math.PI / 2) * (k / n); // G3 = counter-clockwise
      const q = [leg.c[0] + r * Math.cos(a), leg.c[1] + r * Math.sin(a)];
      polyGcode += `G1 X${q[0].toFixed(5)} Y${q[1].toFixed(5)} E${(e / n).toFixed(6)}\n`;
      truePath.push(q);
    }
    totalE += e;
  }
  p = [...leg.to];
}

const arcRef = parseGcodeText(arcGcode);
const polyRef = parseGcodeText(polyGcode);
const sumE = (ref) => ref.segments.reduce((s, x) => s + x.extrusion, 0);
const sumL = (ref) => ref.segments.reduce((s, x) => s + x.length, 0);
function distToRef(pt, segs) {
  let best = Infinity;
  for (const s of segs) {
    const [ax, ay] = s.start; const bx = s.end[0] - ax; const by = s.end[1] - ay;
    const ll = bx * bx + by * by;
    const t = ll > 0 ? Math.min(1, Math.max(0, ((pt[0] - ax) * bx + (pt[1] - ay) * by) / ll)) : 0;
    best = Math.min(best, Math.hypot(pt[0] - ax - t * bx, pt[1] - ay - t * by));
  }
  return best;
}
// Dense samples of the true (firmware-executed) path.
const dense = [];
for (let k = 0; k + 1 < truePath.length; k += 1) {
  for (let s = 0; s < 10; s += 1) {
    const f = s / 10;
    dense.push([truePath[k][0] + f * (truePath[k + 1][0] - truePath[k][0]), truePath[k][1] + f * (truePath[k + 1][1] - truePath[k][1])]);
  }
}
const maxDev = Math.max(...dense.map((q) => distToRef(q, arcRef.segments)));
const maxDevPoly = Math.max(...dense.map((q) => distToRef(q, polyRef.segments)));

// Score a perfect execution of the true path against each reference (metres, mm of E).
function score(ref) {
  const mon = new QualityMonitor();
  const segs = ref.segments.map((s) => ({ ...s, start: s.start.map((v) => v / 1000), end: s.end.map((v) => v / 1000), length: s.length / 1000 }));
  mon.setReferenceSegments(segs);
  for (let k = 0; k + 1 < truePath.length; k += 1) {
    const a = truePath[k]; const b = truePath[k + 1];
    const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const n = Math.max(1, Math.round(len * 4));
    for (let s = 1; s <= n; s += 1) {
      const f = s / n;
      mon.recordExtrusion({ pos: [(a[0] + f * (b[0] - a[0])) / 1000, (a[1] + f * (b[1] - a[1])) / 1000, 0.0002], length: (len * E_PER_MM) / n });
    }
  }
  mon.runFinalCheck();
  return mon.getMetrics();
}
const mArc = score(arcRef);
const mPoly = score(polyRef);

console.log(`G-code filament: ${totalE.toFixed(3)} mm; path length ${(4 * 20 + 2 * Math.PI * r).toFixed(3)} mm`);
console.log(`reference from arc file : ${arcRef.segments.length} segments, E ${sumE(arcRef).toFixed(3)} mm, length ${sumL(arcRef).toFixed(3)} mm, max distance true path -> reference ${maxDev.toFixed(3)} mm`);
console.log(`reference from polyline : ${polyRef.segments.length} segments, E ${sumE(polyRef).toFixed(3)} mm, length ${sumL(polyRef).toFixed(3)} mm, max distance ${maxDevPoly.toFixed(3)} mm`);
console.log(`quality of a perfect print vs arc-file reference : score ${mArc.score?.toFixed?.(2)}, progress ${(mArc.progress * 100).toFixed(1)} %, within 0.5 mm ${(mArc.withinTolerance * 100).toFixed(1)} %, contour max ${(mArc.contourMax * 1000).toFixed(3)} mm`);
console.log(`quality of a perfect print vs polyline reference : score ${mPoly.score?.toFixed?.(2)}, progress ${(mPoly.progress * 100).toFixed(1)} %, within 0.5 mm ${(mPoly.withinTolerance * 100).toFixed(1)} %, contour max ${(mPoly.contourMax * 1000).toFixed(3)} mm`);
const bad = Math.abs(sumE(arcRef) - totalE) > 0.01 || maxDev > 0.1;
console.log(bad ? 'FAIL: arcs are missing from the reference path' : 'PASS');
process.exit(bad ? 1 : 0);
