import { mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { collectSweepData } from '../../behaviors/sweep_data_collection.mjs';

// Hold X and V. Y and Z trade roles on a taut arc. Drive the real collector,
// including encoder checks, slip recovery, origin return and publication.
async function collect({ slipAfter, saturate = false } = {}) {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'joint-reversal-'));
  const sweepConfigFile = path.join(directory, 'sweep.cfg');
  writeFileSync(sweepConfigFile, '0,4 1 2 fixed=-100,0\n');
  const mm = [0, 0, 0, 0, 0];
  const events = [];
  let commandedX = 0;
  let modes = [...mm];
  let now = 0;
  let points = 0;
  let recovering = false;
  const send = async line => {
    if (line === 'M666') return { reply: 'M666 R30:30:30:30:30 Q0 S20000' };
    if (line.startsWith('M569.3')) return { reply: mm.map(x => x * 6 / Math.PI).join(' ') };
    if (line.startsWith('M569.4')) {
      modes = line.split(' T')[1].split(':').map(Number);
      if (modes.every(x => x === 0)) events.push('hold');
      for (const drive of [1, 2]) {
        if (modes[drive] >= 1 && modes[3 - drive] === .01) {
          events.push(`pull ${drive}`);
          mm[drive] = -400;
          mm[3 - drive] = 400;
        }
      }
    }
    if (line.startsWith('G1 H2')) {
      events.push(line);
      for (const [, axis, amount] of line.matchAll(/([XYZUV])([-\d.]+)/g)) {
        const i = 'XYZUV'.indexOf(axis);
        mm[i] += Number(amount);
        if ((i === 1 || i === 2) && modes[3 - i] > 0) mm[3 - i] -= Number(amount);
        if (saturate && recovering && i === 0) {
          commandedX += Number(amount);
          mm[i] = Math.max(-99, commandedX);
        }
        // Slip under load, after the pre-move check, with one reverse point recorded.
        if (slipAfter === 5 && points === 5 && !recovering && i === 2) mm[0] += 2;
      }
    }
    return { reply: '' };
  };
  send.firmware = 'rrf';
  send.simulationClock = { now: () => now, sleep: async ms => { now += ms; } };
  try {
    const { sweeps } = await collectSweepData(send, {
      machineType: 'hangprinter_5', motorIds: ['40.0', '41.0', '42.0', '43.0', '44.0'],
      args: { outputFile: path.join(directory, 'data.json'), jointSweeps: true, sweepConfigFile,
        sweepPoints: 4, noExtraSensors: true, forceLow: .01, forceMid: .2, forceMax: 2, sensorForce: 1 },
      onPoint: () => {
        events.push('point');
        points++;
        if (slipAfter === 4 && points === 4) mm[0] += 2;
      },
      onRecovery: () => { commandedX = mm[0]; recovering = true; events.push('retry'); },
    });
    return { sweep: sweeps[0], events };
  } finally { rmSync(directory, { recursive: true, force: true }); }
}

test('reverses directly after the last forward point and records both directions in the same frame', async () => {
  const { sweep, events } = await collect();
  expect(events[events.indexOf('pull 2') - 1]).toBe('point');
  expect(sweep.fixed_lengths).toEqual([-100, 0]);
  expect(sweep.data_points).toHaveLength(8);
  expect(sweep.data_points.slice(4).every(p => p.source_drive_anchor === 2 && p.source_sensor_anchor === 1)).toBe(true);
  expect(sweep.metadata.slip_recoveries).toEqual([]);
});

test.each([4, 5])('detects slip after point %i and retries only the reverse direction', async slipAfter => {
  const { sweep, events } = await collect({ slipAfter });
  const retry = events.indexOf('retry');
  expect(events[retry - 1]).toBe('hold');
  expect(events.filter(e => e === 'pull 1')).toHaveLength(1);
  expect(events.filter(e => e === 'pull 2')).toHaveLength(slipAfter === 4 ? 1 : 2);
  const moves = events.slice(retry).filter(e => e.startsWith('G1'));
  expect(moves[0]).toMatch(/^G1 H2 X98\.000 /);
  const deltas = [...moves[0].matchAll(/[XYZUV]([-\d.]+)/g)].map(m => Math.abs(Number(m[1])));
  const feed = Number(moves[0].split(' F')[1]);
  expect(feed * Math.max(...deltas) / Math.hypot(...deltas)).toBeCloseTo(1400, 1);
  expect(moves[1]).toBe('G1 H2 X-100.000 F1400');
  expect(sweep.metadata.slip_recoveries).toMatchObject([{ direction: 1, anchor: 0, discarded_attempt: 0 }]);
  expect(sweep.data_points.map(p => p.collection_attempt)).toEqual([0, 0, 0, 0, 1, 1, 1, 1]);
  expect(sweep.metadata.direction_forces.map(f => f.pullout_force_n)).toEqual([2, 1]);
});

test('rejects the whole sweep if a reverse retry backs off to a different held length', async () => {
  await expect(collect({ slipAfter: 5, saturate: true })).rejects.toThrow('original fixed lengths');
});
