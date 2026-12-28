import { QualityMonitor } from '../../../hp-sim-3d/app/quality-monitor.js';

describe('QualityMonitor 3D extrusion scoring', () => {
  function createHudElement() {
    const classes = new Set(['sim-hidden']);
    const listeners = new Map();
    return {
      innerHTML: '',
      textContent: '',
      style: {
        setProperty() {},
      },
      classList: {
        add(...names) {
          for (const name of names) {
            classes.add(name);
          }
        },
        remove(...names) {
          for (const name of names) {
            classes.delete(name);
          }
        },
        contains(name) {
          return classes.has(name);
        },
      },
      addEventListener(type, callback) {
        listeners.set(type, callback);
      },
      removeEventListener(type) {
        listeners.delete(type);
      },
      clickSection(section) {
        const callback = listeners.get('click');
        callback?.({
          target: {
            closest(selector) {
              if (selector === '.quality-hud__toggle') {
                return { dataset: { section } };
              }
              return null;
            },
          },
          preventDefault() {},
        });
      },
    };
  }

  // A segment consuming 1 unit of filament per metre.
  function segment(start, end) {
    return { start, end, extrusion: Math.hypot(end[0] - start[0], end[1] - start[1], end[2] - start[2]) };
  }

  // Feed samples the way RemoteSpoolSystem does: the tip at the start of each
  // 0.1 mm step together with that step's extrusion; `offset(point, tangent)`
  // displaces the tip from where it should be.
  function print(monitor, segments, offset = () => [0, 0, 0], step = 0.0001) {
    for (const seg of segments) {
      const d = seg.end.map((value, i) => value - seg.start[i]);
      const length = Math.hypot(...d);
      if (length === 0) {
        const o = offset(seg.start, [0, 0, 0]);
        monitor.recordExtrusion({ pos: seg.start.map((value, i) => value + o[i]), length: seg.extrusion });
        continue;
      }
      const tangent = d.map((value) => value / length);
      const count = Math.round(length / step);
      for (let i = 0; i < count; i += 1) {
        const point = seg.start.map((value, k) => value + d[k] * (i / count));
        const o = offset(point, tangent);
        monitor.recordExtrusion({ pos: point.map((value, k) => value + o[k]), length: seg.extrusion / count });
      }
    }
    monitor.runFinalCheck();
    return monitor.metrics;
  }

  function createMonitor(segments) {
    const monitor = new QualityMonitor();
    monitor.setReferenceSegments(segments);
    return monitor;
  }

  test('machines share a large reference while measuring progress independently', () => {
    const path = [segment([0, 0, 0], [1, 0, 0]), segment([1, 0, 0], [1, 1, 0])];
    const first = new QualityMonitor();
    const second = new QualityMonitor();
    second.setReferenceSegments(path, first.setReferenceSegments(path));
    expect(second.referenceArrays).toBe(first.referenceArrays);
    first.recordExtrusion({ pos: [0, 0, 0], length: 1 });
    expect(first.progress).toBe(0.5);
    expect(second.progress).toBe(0);
    first.clearReference();
    second.recordExtrusion({ pos: [0, 0, 0], length: 0.5 });
    expect(second.progress).toBe(0.25);
  });

  test('skips segments with missing coordinates at either endpoint', () => {
    const reference = [segment([0, 0, 0], [0.01, 0, 0])];
    const monitor = createMonitor([
      { start: [0, 0], end: [0.01, 0, 0], extrusion: 1 },
      { start: [0, 0, 0], end: [0.01, 0], extrusion: 1 },
      // oxlint-disable-next-line no-sparse-arrays -- Missing coordinate in a sparse input.
      { start: [0, , 0], end: [0.01, 0, 0], extrusion: 1 },
      ...reference,
    ]);

    const metrics = print(monitor, reference);
    expect(metrics.progress).toBeCloseTo(1, 9);
    expect(metrics.contourMax).toBeLessThan(1e-9);
    expect(metrics.score).toBeCloseTo(100, 9);
  });

  test('a print on the path scores 100 with zero error and full progress', () => {
    const reference = [segment([0, 0, 0], [0.05, 0, 0]), segment([0.05, 0, 0], [0.05, 0.05, 0])];
    const metrics = print(createMonitor(reference), reference);
    expect(metrics.score).toBeCloseTo(100, 9);
    expect(metrics.contourMax).toBeLessThan(1e-9);
    expect(metrics.trackingMax).toBeLessThan(1e-9);
    expect(metrics.progress).toBeCloseTo(1, 9);
    expect(metrics.cornerCount).toBe(1);
  });

  test.each([.996, 1.004])('a rounded extrusion step before a travel stays on the old line (cursor %s)', cursor => {
    const monitor = createMonitor([
      { start: [0, 0, 0], end: [.01, 0, 0], extrusion: 1 },
      { start: [.6, 0, 0], end: [.6, 0, 0], extrusion: 2 },
    ]);
    monitor.recordExtrusion({ pos: [0, 0, 0], length: cursor });
    monitor.recordExtrusion({ pos: [.01, 0, 0], length: .01 });
    expect(monitor.entryIndex).toBe(0);
    expect(monitor.trackingHistogram.max).toBeLessThan(.001);
    monitor.recordExtrusion({ pos: [.6, 0, 0], length: .01 });
    expect(monitor.entryIndex).toBe(1);
  });

  test('a vertical offset is reported as vertical path deviation and mean Z offset', () => {
    const reference = [segment([0, 0, 0], [0.1, 0, 0])];
    const metrics = print(createMonitor(reference), reference, () => [0, 0, 0.002]);
    expect(metrics.contourRms).toBeCloseTo(0.002, 9);
    expect(metrics.contourVerticalRms).toBeCloseTo(0.002, 9);
    expect(metrics.contourHorizontalRms).toBeCloseTo(0, 9);
    expect(metrics.meanOffset[2]).toBeCloseTo(0.002, 7);
    expect(metrics.withinTolerance).toBe(0);
  });

  test('a rigidly shifted but otherwise perfect print still scores high', () => {
    const reference = [
      segment([0, 0, 0], [0.05, 0, 0]),
      segment([0.05, 0, 0], [0.05, 0.05, 0]),
      segment([0.05, 0.05, 0], [0, 0.05, 0]),
    ];
    const metrics = print(createMonitor(reference), reference, () => [0.001, -0.0005, 0.0003]);
    expect(metrics.shapeP95).toBeLessThan(1e-4);
    expect(metrics.cornerDeviationMax).toBeLessThan(1e-4);
    expect(metrics.score).toBeGreaterThan(90);
  });

  test('a layer shift halfway scores well below a rigid shift, a blow-up near zero', () => {
    const reference = [
      segment([0, 0, 0], [0.05, 0, 0]),
      segment([0.05, 0, 0], [0.05, 0.05, 0]),
      segment([0.05, 0.05, 0], [0, 0.05, 0]),
    ];
    const shifted = print(createMonitor(reference), reference, () => [0.0015, 0, 0]);
    const layerShift = print(createMonitor(reference), reference, (point) => (point[1] > 0.02 ? [0.0015, 0, 0] : [0, 0, 0]));
    const blowUp = print(createMonitor(reference), reference, (point) => (point[1] > 0.01 ? [0.02 * Math.sin(point[1] * 500), 0.02, 0.01] : [0, 0, 0]));
    expect(layerShift.score).toBeLessThan(shifted.score - 15);
    expect(blowUp.score).toBeLessThan(20);
  });

  test('missed steps lower the score', () => {
    const reference = [segment([0, 0, 0], [0.05, 0, 0])];
    const monitor = createMonitor(reference);
    const clean = print(monitor, reference).score;
    monitor.setMotorDiagnosticsProvider(() => ({ totalMissedSteps: 40, motors: [] }));
    expect(monitor.getMetrics().score).toBeLessThan(clean - 5);
  });

  test('lag along the path is position error, not path deviation', () => {
    const reference = [segment([0, 0, 0], [0.1, 0, 0])];
    const metrics = print(createMonitor(reference), reference, (point, tangent) => (
      point[0] >= 0.001 ? tangent.map((value) => -0.001 * value) : [0, 0, 0]
    ));
    expect(metrics.meanLag).toBeGreaterThan(0.00098);
    expect(metrics.trackingP95).toBeGreaterThan(0.00098);
    expect(metrics.contourMax).toBeLessThan(1e-9);
    expect(metrics.withinTolerance).toBe(1);
  });

  test('reports the share within 0.25 mm alongside the share within 0.5 mm', () => {
    const reference = [segment([0, 0, 0], [0.1, 0, 0])];
    const metrics = print(createMonitor(reference), reference, () => [0, 0, 0.0004]);
    expect(metrics.withinTolerance).toBe(1);
    expect(metrics.withinFineTolerance).toBe(0);
  });

  test('the first sample after a travel belongs to the line it starts', () => {
    const reference = [segment([0, 0, 0], [0.01, 0, 0]), segment([0.2, 0.2, 0], [0.21, 0.2, 0])];
    const metrics = print(createMonitor(reference), reference);
    expect(metrics.trackingMax).toBeLessThan(1e-9);
  });

  test('a line that received slightly less filament than planned does not pull the next line back', () => {
    // Firmware rounds E to whole steps; the full logo ends one line 0.015 mm
    // of filament short, which once put a 891 mm position error on the prime
    // after the following travel.
    const planned = [segment([0, 0, 0], [0.01, 0, 0]), { start: [0.5, 0.5, 0], end: [0.5, 0.5, 0], extrusion: 0.002 }];
    const printed = [{ ...planned[0], extrusion: planned[0].extrusion - 0.0015 }, planned[1]];
    const metrics = print(createMonitor(planned), printed);
    // Only the short line's own lag remains, not the 0.7 m back to it.
    expect(metrics.trackingMax).toBeLessThan(0.002);
  });

  test('a line that received slightly more filament than planned resyncs back at the next travel', () => {
    const planned = [
      { start: [0, 0, 0], end: [0.01, 0, 0], extrusion: 1 },
      { start: [0.2, 0, 0], end: [0.21, 0, 0], extrusion: 1 },
      { start: [0.4, 0, 0], end: [0.41, 0, 0], extrusion: 1 },
    ];
    const printed = [
      { ...planned[0], extrusion: 1.02 },
      planned[1],
      planned[2],
    ];
    const monitor = createMonitor(planned);
    const metrics = print(monitor, printed);
    // The +0.02 overshoot on line 0 is cleared at the travel into line 1 instead of accumulating.
    expect(monitor.extrusionCursor).toBeCloseTo(3, 6);
    expect(metrics.trackingMax).toBeLessThan(0.002);
  });

  test('lag or a transient disturbance does not ratchet the extrusion cursor forward across travels', () => {
    // Repeated pairs of lines separated by travels, where a lagging nozzle on
    // line k can pass closer to the next line's start than to line k's end.
    const reference = [];
    for (let i = 0; i < 20; i += 1) {
      const y = i * 0.003;
      reference.push({ start: [0, y, 0], end: [0.04, y, 0], extrusion: 6 });
      reference.push({ start: [0.032, y + 0.0015, 0], end: [0.032, y + 0.0015, 0], extrusion: 2 });
    }
    const monitor = createMonitor(reference);
    let totalSentE = 0;
    let lateRedSamples = 0;
    for (let i = 0; i < reference.length; i += 1) {
      const seg = reference[i];
      const d = seg.end.map((value, k) => value - seg.start[k]);
      const length = Math.hypot(...d);
      const count = length === 0 ? 10 : 80;
      for (let step = 0; step < count; step += 1) {
        const f = length === 0 ? 0 : step / count;
        let x = seg.start[0] + f * d[0];
        let y = seg.start[1] + f * d[1];
        const z = seg.start[2] + f * d[2];
        // Introduce an 8 mm lag / shift on the first 6 segments, then track perfectly.
        if (i < 6 && length > 0) x = Math.max(seg.start[0], x - 0.008);
        if (i >= 2 && i < 6 && length === 0) y += 0.004;
        const event = { pos: [x, y, z], length: seg.extrusion / count };
        monitor.recordExtrusion(event);
        totalSentE += event.length;
        if (i >= 10 && (event.penalty || 0) > 0) lateRedSamples += 1;
      }
    }
    monitor.runFinalCheck();
    expect(Math.abs(monitor.extrusionCursor - totalSentE)).toBeLessThan(0.05);
    expect(lateRedSamples).toBe(0);
  });

  test('following lag beyond contourSearchWindow along a curved multi-segment path stays on-path', () => {
    // Long straight leg followed by short 1 mm curved arc segments, mimicking Benchy's hull.
    const reference = [segment([0, 0, 0], [0.05, 0, 0])];
    const radius = 0.02;
    const steps = 40;
    let prev = [0.05, 0, 0];
    for (let k = 1; k <= steps; k += 1) {
      const angle = -Math.PI / 2 + (Math.PI / 2) * (k / steps);
      const next = [0.05 + radius * Math.cos(angle), radius + radius * Math.sin(angle), 0];
      reference.push(segment(prev, next));
      prev = next;
    }
    const monitor = createMonitor(reference);
    const history = [];
    let cumArc = 0;
    let maxPenalty = 0;
    for (const seg of reference) {
      const d = seg.end.map((value, k) => value - seg.start[k]);
      const length = Math.hypot(...d);
      const count = Math.max(1, Math.round(length / 0.0002));
      for (let i = 0; i < count; i += 1) {
        const pt = seg.start.map((value, k) => value + d[k] * (i / count));
        cumArc += length / count;
        history.push([cumArc, pt]);
        // Pure 8 mm following lag (> 5 mm contourSearchWindow).
        while (history.length > 1 && cumArc - history[0][0] > 0.008) history.shift();
        const event = { pos: history[0][1], length: seg.extrusion / count };
        monitor.recordExtrusion(event);
        if ((event.penalty || 0) > maxPenalty) maxPenalty = event.penalty;
      }
    }
    monitor.runFinalCheck();
    const metrics = monitor.getMetrics();
    expect(metrics.meanLag).toBeGreaterThan(0.006);
    expect(metrics.contourMax).toBeLessThan(1e-4);
    expect(metrics.withinTolerance).toBe(1);
    expect(maxPenalty).toBe(0);
  });

  test('a stalled nozzle on a long straight segment ramps smoothly into red once beyond max lag', () => {
    const reference = [segment([0, 0, 0], [0.1, 0, 0])];
    const monitor = createMonitor(reference);
    const penalties = [];
    const count = 500;
    for (let i = 0; i < count; i += 1) {
      const x = Math.min(0.01, 0.1 * (i / count));
      const event = { pos: [x, 0, 0], length: 0.1 / count };
      monitor.recordExtrusion(event);
      penalties.push(event.penalty || 0);
    }
    monitor.runFinalCheck();
    const metrics = monitor.getMetrics();
    expect(metrics.contourMax).toBeGreaterThan(0.05);
    expect(penalties.at(-1)).toBe(1);
    // Smooth ramp through intermediate pink values rather than an instant 0 -> 1 cliff.
    expect(penalties.some((p) => p > 0.1 && p < 0.9)).toBe(true);
    // Stall begins at x = 10 mm (i = 50, step = 0.2 mm). At 25 mm lag (i = 175)
    // penalty is still 0; at 26.6 mm lag (i = 183, > 25 + 1.5 mm) it is saturated.
    expect(penalties[175]).toBe(0);
    expect(penalties[183]).toBe(1);
  });

  test.each([0.005, 0.01, 0.02, 0.025, 0.1])(
    'a small vertical disturbance on the next layer does not snap back to the start of the previous line (length %s m)',
    (lineLength) => {
      // Two identical lines on consecutive layers separated by 0.2 mm in Z;
      // the first sample on layer 2 is displaced downward by 0.15 mm.
      const reference = [
        segment([0, 0, 0], [lineLength, 0, 0]),
        segment([0, 0, 0.0002], [lineLength, 0, 0.0002]),
      ];
      const monitor = createMonitor(reference);
      const count = 100;
      for (let segIdx = 0; segIdx < reference.length; segIdx += 1) {
        const seg = reference[segIdx];
        for (let i = 0; i < count; i += 1) {
          const x = lineLength * (i / count);
          const z = seg.start[2] - (segIdx === 1 && i === 0 ? 0.00015 : 0);
          monitor.recordExtrusion({ pos: [x, 0, z], length: seg.extrusion / count });
        }
      }
      monitor.runFinalCheck();
      const metrics = monitor.getMetrics();
      expect(metrics.trackingMax).toBeCloseTo(0.00015, 6);
      expect(metrics.contourMax).toBeLessThan(0.0002);
    },
  );

  test('noisy backward motion near the end of a line stays on that line before a travel', () => {
    const reference = [
      { start: [0, 0, 0], end: [0.02, 0, 0], extrusion: 3 },
      { start: [0, 0.002, 0], end: [0.02, 0.002, 0], extrusion: 3 },
    ];
    const monitor = createMonitor(reference);
    // Walk to the end of line 0 so shapeMatchedArc reaches ~19.8 mm.
    for (let i = 0; i < 99; i += 1) {
      monitor.recordExtrusion({ pos: [0.02 * (i / 100), 0, 0], length: 0.03 });
    }
    // Jitter backward by 1 mm right as E reaches / slightly exceeds the travel boundary.
    monitor.recordExtrusion({ pos: [0.0188, 0, 0], length: 0.035 });
    expect(monitor.entryIndex).toBe(0);
    // A second backward-jittered sample slightly over the boundary still stays on line 0.
    monitor.recordExtrusion({ pos: [0.0185, 0, 0], length: 0.01 });
    expect(monitor.entryIndex).toBe(0);
    // Once the nozzle actually travels to the start of line 1, it advances and resyncs.
    monitor.recordExtrusion({ pos: [0, 0.002, 0], length: 0.03 });
    expect(monitor.entryIndex).toBe(1);
    expect(monitor.extrusionCursor).toBeCloseTo(3.03, 6);
  });

  test('a rigid offset combined with following lag keeps shape error near zero', () => {
    // A Y-directed move establishes an 8 mm rigid X offset, followed by an
    // X-directed move where 8 mm of following lag cancels the +8 mm X offset in
    // raw coordinates. Shape matching must track the offset-corrected position
    // independently of the raw nozzle match.
    const reference = [
      segment([0, 0, 0], [0, 0.05, 0]),
      segment([0, 0.05, 0], [0.08, 0.05, 0]),
    ];
    const monitor = createMonitor(reference);
    const offsetX = 0.008;
    const lag = 0.008;
    const step = 0.0002;
    const yCount = Math.round(0.05 / step);
    for (let i = 0; i < yCount; i += 1) {
      const y = Math.max(0, 0.05 * (i / yCount) - lag);
      monitor.recordExtrusion({ pos: [offsetX, y, 0], length: reference[0].extrusion / yCount });
    }
    const xCount = Math.round(0.08 / step);
    for (let i = 0; i < xCount; i += 1) {
      const x = Math.max(0, 0.08 * (i / xCount) - lag);
      monitor.recordExtrusion({ pos: [x + offsetX, 0.05, 0], length: reference[1].extrusion / xCount });
    }
    monitor.runFinalCheck();
    const metrics = monitor.getMetrics();
    expect(metrics.meanOffset[0]).toBeCloseTo(offsetX, 3);
    expect(metrics.shapeP95).toBeLessThan(0.0005);
    expect(metrics.score).toBeGreaterThan(80);
  });

  test('extrusion without motion (a prime) keeps the stream in sync with the path', () => {
    const reference = [
      segment([0, 0, 0], [0.01, 0, 0]),
      { start: [0.02, 0, 0], end: [0.02, 0, 0], extrusion: 0.005 },
      segment([0.02, 0, 0], [0.03, 0, 0]),
    ];
    const metrics = print(createMonitor(reference), reference);
    expect(metrics.trackingMax).toBeLessThan(1e-9);
    expect(metrics.progress).toBeCloseTo(1, 9);
  });

  test('a deviation toward the neighbouring infill line is not mistaken for that line', () => {
    const reference = [
      segment([0, 0, 0], [0.05, 0, 0]),
      segment([0.05, 0, 0], [0.05, 0.002, 0]),
      segment([0.05, 0.002, 0], [0, 0.002, 0]),
    ];
    const metrics = print(createMonitor(reference), reference, (point) => (
      point[1] === 0 && point[0] < 0.04 ? [0, 0.0015, 0] : [0, 0, 0]
    ));
    expect(metrics.contourMax).toBeCloseTo(0.0015, 6);
  });

  test('corner rounding shows up as corner deviation', () => {
    const reference = [segment([0, 0, 0], [0.05, 0, 0]), segment([0.05, 0, 0], [0.05, 0.05, 0])];
    // Cut the corner: pull samples within 2 mm of it toward the inside.
    const metrics = print(createMonitor(reference), reference, (point) => {
      const distance = Math.hypot(point[0] - 0.05, point[1]);
      return distance < 0.002 ? [-(0.002 - distance) / 2, (0.002 - distance) / 2, 0] : [0, 0, 0];
    });
    expect(metrics.cornerCount).toBe(1);
    expect(metrics.cornerDeviationMax).toBeGreaterThan(0.001);
    expect(metrics.settleDistanceMax).toBeLessThan(0.002);
  });

  test('tints extrusions by their path deviation', () => {
    const monitor = createMonitor([segment([0, 0, 0], [0.1, 0, 0])]);
    const onPath = { pos: [0.01, 0, 0], length: 0.0001 };
    const offPath = { pos: [0.01, 0.003, 0], length: 0.0001 };
    monitor.recordExtrusion(onPath);
    monitor.recordExtrusion(offPath);
    expect(onPath.penalty).toBe(0);
    expect(offPath.penalty).toBe(1);
  });

  test('renders missed-step diagnostics in the 3D HUD card', () => {
    const hudElement = createHudElement();
    const monitor = new QualityMonitor({ hudElement });
    monitor.setReferenceSegments([segment([0, 0, 0], [0.1, 0, 0])]);
    monitor.setMotorDiagnosticsProvider(() => ({
      totalMissedSteps: 20,
      motors: [
        { axis: 'A', closedLoop: false, slips: 4, netSlips: 4, missedSteps: 16 },
        { axis: 'B', closedLoop: false, slips: 1, netSlips: -1, missedSteps: 4 },
      ],
    }));

    monitor.recordExtrusion({ pos: [0, 0, 0], length: 0.0005 });
    monitor.runFinalCheck();

    expect(hudElement.innerHTML).toContain('Missed Steps <strong>20</strong>');

    hudElement.clickSection('missed-steps');
    expect(monitor.missedStepsExpanded).toBe(true);
    expect(hudElement.innerHTML).toContain('<span>A</span><span>16 (4 slips, net +4)</span>');
    expect(hudElement.innerHTML).toContain('<span>B</span><span>4 (1 slips, net -1)</span>');
  });

  test('reports quality details expansion changes but not missed-step expansion', () => {
    const hudElement = createHudElement();
    const monitor = new QualityMonitor({ hudElement });
    monitor.setReferenceSegments([segment([0, 0, 0], [0.1, 0, 0])]);
    monitor.recordExtrusion({ pos: [0, 0, 0], length: 0.0005 });
    monitor.runFinalCheck();
    const onExpanded = jest.fn();
    monitor.setDetailsExpandedCallback(onExpanded);

    hudElement.clickSection('quality-details');
    hudElement.clickSection('quality-details');
    hudElement.clickSection('missed-steps');

    expect(onExpanded.mock.calls).toEqual([[true], [false]]);
  });
});
