import { parseGcodeText } from '../../../hp-sim-3d/app/inspectionToolsController.js';
import { QualityMonitor } from '../../../hp-sim-3d/app/quality-monitor.js';

// The reference path must hold the motion the firmware executes for the job.
const totalE = ({ segments }) => segments.reduce((sum, s) => sum + s.extrusion, 0);
const totalLength = ({ segments }) => segments.reduce((sum, s) => sum + s.length, 0);
const ends = ({ segments }) => segments.map((s) => s.end);

// Each segment starts where the previous one ended.
function expectContinuous({ segments }) {
  for (let k = 1; k < segments.length; k++) {
    expect(segments[k].start).toEqual(segments[k - 1].end);
  }
}

// Rounded 40 mm square, 10 mm corner radius, as slicer arc fitting writes it.
const ROUNDED_SQUARE = [
  'G90', 'M83', 'G1 X10 Y0 Z0.2 F3000',
  'G1 X30 Y0 E1', 'G3 X40 Y10 I0 J10 E0.785398',
  'G1 X40 Y30 E1', 'G3 X30 Y40 I-10 J0 E0.785398',
  'G1 X10 Y40 E1', 'G3 X0 Y30 I0 J-10 E0.785398',
  'G1 X0 Y10 E1', 'G3 X10 Y0 I10 J0 E0.785398',
].join('\n');

function distanceToRoundedSquare([x, y]) {
  const cx = Math.min(30, Math.max(10, x));
  const cy = Math.min(30, Math.max(10, y));
  if (cx !== x && cy !== y) return Math.abs(Math.hypot(x - cx, y - cy) - 10);
  return Math.min(Math.abs(x), Math.abs(x - 40), Math.abs(y), Math.abs(y - 40));
}

describe('reference G-code arcs (G2/G3) as RRF executes them', () => {
  test('a rounded square keeps all filament, the true outline and a continuous path', () => {
    const parsed = parseGcodeText(ROUNDED_SQUARE);
    expect(totalE(parsed)).toBeCloseTo(4 + 4 * 0.785398, 5);
    expect(totalLength(parsed)).toBeCloseTo(80 + 20 * Math.PI, 1);
    expectContinuous(parsed);
    // RRF segments an arc so it deviates at most 0.005 mm from the ideal circle.
    for (const end of ends(parsed)) expect(distanceToRoundedSquare(end)).toBeLessThan(1e-9);
    for (const s of parsed.segments) {
      const mid = [(s.start[0] + s.end[0]) / 2, (s.start[1] + s.end[1]) / 2];
      expect(distanceToRoundedSquare(mid)).toBeLessThan(0.005);
    }
    // The four straight 20 mm legs stay single segments; arc segments are at most 1 mm.
    expect(parsed.segments.filter((s) => s.length > 1).map((s) => s.length)).toEqual([20, 20, 20, 20]);
    expect(parsed.segments.at(-1).end).toEqual([10, 0, 0.2]);
  });

  test('a print that follows the arcs exactly scores a perfect quality', () => {
    const parsed = parseGcodeText(ROUNDED_SQUARE);
    const monitor = new QualityMonitor();
    monitor.setReferenceSegments(parsed.segments.map((s) => ({
      ...s, start: s.start.map((v) => v / 1000), end: s.end.map((v) => v / 1000), length: s.length / 1000,
    })));
    for (const s of parsed.segments) {
      const steps = Math.max(1, Math.round(s.length * 4));
      for (let k = 1; k <= steps; k++) {
        const f = k / steps;
        const pos = s.start.map((v, axis) => (v + f * (s.end[axis] - v)) / 1000);
        monitor.recordExtrusion({ pos, length: s.extrusion / steps });
      }
    }
    monitor.runFinalCheck();
    const metrics = monitor.getMetrics();
    expect(metrics.progress).toBeCloseTo(1, 6);
    expect(metrics.score).toBeGreaterThan(99.9);
  });

  test('G2 turns clockwise and G3 counter-clockwise around an I/J centre', () => {
    const cw = parseGcodeText('M83\nG1 X10 Y0\nG2 X0 Y10 I-10 J0 E1');
    const ccw = parseGcodeText('M83\nG1 X10 Y0\nG3 X0 Y10 I-10 J0 E1');
    // Clockwise from (10,0) to (0,10) about the origin is the long way, through negative Y.
    expect(totalLength(cw)).toBeCloseTo(15 * Math.PI, 1);
    expect(Math.min(...ends(cw).map(([, y]) => y))).toBeCloseTo(-10, 3);
    expect(totalLength(ccw)).toBeCloseTo(5 * Math.PI, 1);
    expect(Math.min(...ends(ccw).map(([, y]) => y))).toBeGreaterThan(0);
    expect(totalE(cw)).toBeCloseTo(1, 9);
    expect(totalE(ccw)).toBeCloseTo(1, 9);
  });

  test('R picks the shorter arc when positive and the longer one when negative', () => {
    const short = parseGcodeText('M83\nG1 X0 Y0\nG2 X10 Y10 R10 E1');
    const long = parseGcodeText('M83\nG1 X0 Y0\nG2 X10 Y10 R-10 E1');
    expect(totalLength(short)).toBeCloseTo(5 * Math.PI, 1);
    expect(totalLength(long)).toBeCloseTo(15 * Math.PI, 1);
    expect(short.segments.at(-1).end).toEqual([10, 10, 0]);
    expect(long.segments.at(-1).end).toEqual([10, 10, 0]);
    // Clockwise from (0,0) to (10,10) with a 10 mm radius: the short arc's centre is (10,0).
    for (const [x, y] of ends(short)) expect(Math.hypot(x - 10, y)).toBeCloseTo(10, 6);
  });

  test('an arc ending where it starts is a full circle, also without X and Y', () => {
    for (const line of ['G3 I5 J0 E2', 'G3 X0 Y0 I5 J0 E2']) {
      const parsed = parseGcodeText(`M83\nG1 X0 Y0 F1200\n${line}\nG1 X0 Y-1 E0.1`);
      const circle = parsed.segments.slice(0, -1);
      expect(circle.reduce((sum, s) => sum + s.length, 0)).toBeCloseTo(10 * Math.PI, 1);
      expect(circle.reduce((sum, s) => sum + s.extrusion, 0)).toBeCloseTo(2, 9);
      expect(parsed.segments.at(-1).start).toEqual([0, 0, 0]);
    }
  });

  test('G91 makes the end point relative, I/J stay relative to the start, and Z climbs a helix', () => {
    const parsed = parseGcodeText('M83\nG1 X10 Y10 Z1\nG91\nG2 X10 Y-10 Z2 I10 J0 E1\nG1 X1 E0.1');
    const arc = parsed.segments.slice(0, -1);
    expect(arc.at(-1).end).toEqual([20, 0, 3]);
    for (const [x, y] of ends({ segments: arc })) expect(Math.hypot(x - 20, y - 10)).toBeCloseTo(10, 6);
    // Z rises in proportion to the angle swept.
    const halfway = arc[Math.floor(arc.length / 2) - 1].end;
    expect(halfway[2]).toBeCloseTo(1 + 2 * (Math.floor(arc.length / 2) / arc.length), 9);
    expect(parsed.segments.at(-1)).toMatchObject({ start: [20, 0, 3], end: [21, 0, 3] });
  });

  test('absolute E spreads the arc filament evenly over its segments', () => {
    const parsed = parseGcodeText('M82\nG92 E10\nG1 X10 Y0\nG3 X-10 Y0 I-10 J0 E13\nG1 X-10 Y-5 E14');
    const arc = parsed.segments.slice(0, -1);
    expect(arc.reduce((sum, s) => sum + s.extrusion, 0)).toBeCloseTo(3, 9);
    for (const s of arc) expect(s.extrusion).toBeCloseTo(3 / arc.length, 12);
    expect(parsed.segments.at(-1).extrusion).toBeCloseTo(1, 9);
  });

  test('segments are as long as RRF makes them: chord error, speed and the 0.02 to 1 mm bounds', () => {
    // Quarter circle, radius 10: sqrt(8 r 0.005) = 0.632 mm, or F/60/200 when shorter.
    const count = (feed) => parseGcodeText(`M83\nG1 X10 Y0 F${feed}\nG3 X0 Y10 I-10 J0 E1`).segments.length;
    expect(count(12000)).toBe(Math.floor((5 * Math.PI) / Math.sqrt(0.4) + 0.8));
    expect(count(3000)).toBe(Math.floor((5 * Math.PI) / 0.25 + 0.8));
    expect(count(60)).toBe(Math.floor((5 * Math.PI) / 0.02 + 0.8));
    const big = parseGcodeText('M83\nG1 X1000 Y0 F12000\nG3 X0 Y1000 I-1000 J0 E1');
    expect(Math.max(...big.segments.map((s) => s.length))).toBeLessThanOrEqual(1 + 1e-9);
  });

  test('G18 and G19 arcs turn in the ZX and YZ planes with K offsets', () => {
    const zx = parseGcodeText('M83\nG18\nG1 X10 Z0\nG3 X0 Z10 I-10 K0 E1');
    for (const [x, y, z] of ends(zx)) {
      expect(y).toBe(0);
      expect(Math.hypot(x, z)).toBeCloseTo(10, 6);
    }
    // In ZX, counter-clockwise from +X to +Z is the long way round (through -Z).
    expect(totalLength(zx)).toBeCloseTo(15 * Math.PI, 1);
    const yz = parseGcodeText('M83\nG19\nG1 Y10 Z0\nG3 Y0 Z10 J-10 K0 E1');
    expect(totalLength(yz)).toBeCloseTo(5 * Math.PI, 1);
  });

  test('an arc RRF rejects leaves the position unchanged', () => {
    for (const line of ['G2 X20 Y0 I1 J0 E1', 'G2 X10 Y0 R5 E1', 'G2 X30 Y0 R2 E1', 'G2 X20 Y0 E1']) {
      const parsed = parseGcodeText(`M83\nG1 X10 Y0\n${line}\nG1 X10 Y5 E1`);
      expect(parsed.segments).toEqual([{ start: [10, 0, 0], end: [10, 5, 0], extrusion: 1, feedRate: null, length: 5 }]);
    }
  });
});

describe('reference G-code arcs as Klipper executes them', () => {
  test('G18 turns in XZ and counts the helical travel in the segment length', () => {
    const { segments } = parseGcodeText('G18\nG1 X10\nG3 X0 Y12 Z10 I-10 K0 E1', { firmware: 'klipper' });
    expect(segments).toHaveLength(Math.floor(Math.hypot(5 * Math.PI, 12)));
    expect(segments[0].end[2]).toBeGreaterThan(0);
    expect(segments.at(-1).end).toEqual([0, 12, 10]);
  });

  test('Klipper uses 1 mm arc segments and follows absolute E through the next line', () => {
    const parsed = parseGcodeText('G1 X10 Y0\nG3 X0 Y10 I-10 J0 E1\nG1 X10 Y5 E2', { firmware: 'klipper' });
    expect(parsed.segments).toHaveLength(16);
    expect(parsed.segments.at(-1)).toMatchObject({ start: [0, 10, 0], end: [10, 5, 0], extrusion: 1 });
    expect(totalE(parsed)).toBeCloseTo(2, 9);
  });

  test('Klipper rejects R arcs and relative arc moves', () => {
    for (const line of ['G2 X10 R5 E1', 'G91\nG3 X10 I5 E1']) {
      expect(parseGcodeText(line, { firmware: 'klipper' }).segments).toEqual([]);
    }
  });
});

describe('reference extrusion mode follows the firmware that runs the job', () => {
  const job = 'G90\nG92 E0\n' + Array.from({ length: 10 }, (_, k) => `G1 X${10 * (k + 1)} Y0 E${k + 1}`).join('\n');

  test('RRF configs set M83, so a job without M82/M83 extrudes relatively', () => {
    expect(totalE(parseGcodeText(job))).toBeCloseTo(55, 9);
    expect(totalE(parseGcodeText(job, { firmware: 'rrf' }))).toBeCloseTo(55, 9);
  });

  test('Klipper starts in absolute extrusion', () => {
    expect(totalE(parseGcodeText(job, { firmware: 'klipper' }))).toBeCloseTo(10, 9);
  });

  test('explicit M82 or M83 in the job wins over either default', () => {
    expect(totalE(parseGcodeText(`M82\n${job}`))).toBeCloseTo(10, 9);
    expect(totalE(parseGcodeText(`M83\n${job}`, { firmware: 'klipper' }))).toBeCloseTo(55, 9);
  });

  // E1, E2, E3 after G91: 6 mm when relative, 3 mm when absolute.
  const relativeMoves = 'G91\nG1 X10 E1\nG1 X10 E2\nG1 X10 E3';

  test('RRF G90/G91 leave E to M82/M83', () => {
    expect(totalE(parseGcodeText(`M82\nG92 E0\n${relativeMoves}`))).toBeCloseTo(3, 9);
    expect(totalE(parseGcodeText(`M83\n${relativeMoves}\nG90\nG1 X50 E4`))).toBeCloseTo(10, 9);
  });

  test('Klipper G91 makes E relative and G90 restores the M82/M83 choice', () => {
    const klipper = { firmware: 'klipper' };
    expect(totalE(parseGcodeText(`M82\nG92 E0\n${relativeMoves}`, klipper))).toBeCloseTo(6, 9);
    // Back in G90 with M82, E9 is absolute: 9 - 6 = 3 more mm.
    expect(totalE(parseGcodeText(`M82\nG92 E0\n${relativeMoves}\nG90\nG1 X50 E9`, klipper))).toBeCloseTo(9, 9);
    expect(totalE(parseGcodeText(`M83\n${relativeMoves}\nG90\nG1 X50 E4`, klipper))).toBeCloseTo(10, 9);
  });
});

describe('reference line numbers and units', () => {
  // A host-style numbered line: XOR of every character before '*'.
  const numberedLine = (n, command) => {
    const body = `N${n} ${command}`;
    let checksum = 0;
    for (const c of body) checksum ^= c.charCodeAt(0);
    return `${body}*${checksum}`;
  };

  test('N line numbers and their checksums are skipped like both firmwares do', () => {
    const plain = parseGcodeText('M83\nG1 X0 Y0 F1200\nG1 X10 Y0 E1\nG1 X10 Y10 E1');
    const numbered = [numberedLine(1, 'M83'), numberedLine(2, 'G1 X0 Y0 F1200'),
      `${numberedLine(3, 'G1 X10 Y0 E1')} ; note`, 'n4 G1 X10 Y10 E1'].join('\n');
    expect(parseGcodeText(numbered)).toEqual(plain);
    expect(parseGcodeText(numbered, { firmware: 'klipper' })).toEqual(plain);
    expect(plain.segments).toHaveLength(2);
  });

  test('RRF drops a numbered line with a wrong checksum; Klipper ignores checksums', () => {
    const good = numberedLine(2, 'G1 X10 Y0 E1');
    const bad = good.replace(/\*(\d+)$/, (_, sum) => `*${(Number(sum) + 1) % 256}`);
    const job = `M83\nG1 X0 Y0\n${bad}\nG1 X10 Y10 E1`;
    expect(parseGcodeText(job).segments.map((s) => s.end)).toEqual([[10, 10, 0]]);
    expect(parseGcodeText(job, { firmware: 'klipper' }).segments.map((s) => s.end)).toEqual([[10, 0, 0], [10, 10, 0]]);
  });

  test('RRF reads distances, centre offsets, E and F in inches after G20', () => {
    const parsed = parseGcodeText('M83\nG20\nG1 X1 Y0 F100\nG1 X2 Y0 E0.1\nG3 X2 Y2 I0 J1 E0.1\nG21\nG1 X0 Y0');
    const [line, ...arc] = parsed.segments;
    expect(line).toMatchObject({ start: [25.4, 0, 0], end: [50.8, 0, 0], feedRate: 2540 });
    expect(line.extrusion).toBeCloseTo(2.54, 9);
    expect(line.length).toBeCloseTo(25.4, 9);
    expect(arc.at(-1).end).toEqual([50.8, 50.8, 0]);
    for (const [x, y] of ends({ segments: arc })) expect(Math.hypot(x - 50.8, y - 25.4)).toBeCloseTo(25.4, 6);
    expect(parseGcodeText('M83\nG20\nG1 X1 Y0 F100\nG1 X2 Y0 E0.1\nG21\nG1 X0 Y0 E1', { includeTravel: true }).segments.at(-1))
      .toMatchObject({ start: [50.8, 0, 0], end: [0, 0, 0], extrusion: 1 });
  });

  test('Klipper rejects G20 and keeps millimetres', () => {
    const parsed = parseGcodeText('M83\nG20\nG1 X1 Y0\nG1 X2 Y0 E0.1', { firmware: 'klipper' });
    expect(parsed.segments).toEqual([{ start: [1, 0, 0], end: [2, 0, 0], extrusion: 0.1, feedRate: null, length: 1 }]);
  });
});
