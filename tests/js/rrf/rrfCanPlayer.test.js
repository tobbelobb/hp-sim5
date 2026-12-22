import { gzipSync } from 'node:zlib';
import {
  EXTRUDER_MM_PER_STEP_RRF,
  STEP_ANGLE_RAD,
} from '../../../integrations/rrf/rrfFirmwareModel.js';
import { FileFormat } from '../../../integrations/shared/fileFormatUtils.js';
import { RrfCanPlayer, serveRrfCanPlayer } from '../../../integrations/rrf/rrfCanPlayer.js';

// Mirrors RRF/csv2can.py compact binary encoding for the CSV fixture rows.
function encodeCsvToCanBinary(csvText) {
  const rows = csvText.trim().split('\n').map((line) => line.split(','));
  const blocks = [];
  let prevCtx = null;
  let curCtx = null;
  let items = [];

  const flushBlock = () => {
    if (!items.length) return;
    const extended = items.some(([addr, drv]) => addr > 63 || drv !== 0);
    let mask = extended ? 0x40 : 0;
    const parts = [];
    const write = (size, fn) => {
      const buf = new ArrayBuffer(size);
      fn(new DataView(buf));
      parts.push(new Uint8Array(buf));
    };
    const ctxSpecs = [
      [8, (v, x) => v.setBigUint64(0, BigInt(x), true)],
      [4, (v, x) => v.setInt32(0, x, true)],
      [4, (v, x) => v.setInt32(0, x, true)],
      [4, (v, x) => v.setInt32(0, x, true)],
      [4, (v, x) => v.setFloat32(0, x, true)],
      [4, (v, x) => v.setFloat32(0, x, true)],
    ];
    ctxSpecs.forEach(([size, writer], bit) => {
      if (!prevCtx || curCtx[bit] !== prevCtx[bit]) {
        mask |= 1 << bit;
        write(size, (v) => writer(v, curCtx[bit]));
      }
    });
    const header = new Uint8Array([mask, items.length]);
    const itemParts = [];
    for (const [addr, drv, rawVal] of items) {
      let typeCode;
      let valBytes;
      if (rawVal.includes('.')) {
        typeCode = 3;
        valBytes = new ArrayBuffer(4);
        new DataView(valBytes).setFloat32(0, Number(rawVal), true);
      } else {
        const n = Number(rawVal);
        if (n >= -128 && n <= 127) {
          typeCode = 0;
          valBytes = new ArrayBuffer(1);
          new DataView(valBytes).setInt8(0, n);
        } else if (n >= -32768 && n <= 32767) {
          typeCode = 1;
          valBytes = new ArrayBuffer(2);
          new DataView(valBytes).setInt16(0, n, true);
        } else {
          typeCode = 2;
          valBytes = new ArrayBuffer(4);
          new DataView(valBytes).setInt32(0, n, true);
        }
      }
      if (extended) {
        const h = new ArrayBuffer(2);
        new DataView(h).setUint16(0, addr | (drv << 7) | (typeCode << 10), true);
        itemParts.push(new Uint8Array(h), new Uint8Array(valBytes));
      } else {
        itemParts.push(new Uint8Array([addr | (typeCode << 6)]), new Uint8Array(valBytes));
      }
    }
    blocks.push(header, ...parts, ...itemParts);
    prevCtx = curCtx;
    items = [];
  };

  for (const row of rows) {
    const addr = Number(row[1]);
    const values = row.slice(6, -2);
    const ctx = [Number(row[2]), Number(row[3]), Number(row[4]), Number(row[5]), Number(row.at(-2)), Number(row.at(-1))];
    values.forEach((rawVal, drv) => {
      if (items.length && (ctx.some((v, i) => v !== curCtx[i]) || items.length === 255)) {
        flushBlock();
      }
      curCtx = ctx;
      items.push([addr, drv, rawVal]);
    });
  }
  flushBlock();

  const total = blocks.reduce((sum, b) => sum + b.byteLength, 0);
  const out = new Uint8Array(total);
  let offset = 0;
  for (const block of blocks) {
    out.set(block, offset);
    offset += block.byteLength;
  }
  return out;
}

// Plays a fixture through the production worker protocol, collecting its messages.
async function runRrfFixture(data, format, { dt = 0.002 } = {}) {
  const messages = [];
  let onMessage;
  const finished = new Promise((resolve) => {
    serveRrfCanPlayer({
      addEventListener: (_, listener) => { onMessage = listener; },
      postMessage: (message) => {
        messages.push(structuredClone(message));
        if (message.type) resolve();
      },
    });
  });
  const send = (message) => onMessage({ data: message });
  await send({ type: 'set_dt', dt });
  await send({ type: 'set_asap_mode', enable: true });
  const name = format === FileFormat.RRF_CAN_BINARY ? 'fixture.can' : 'fixture.csv';
  await send({ type: 'filename_upload', filename: { name, stream: () => new Blob([data]).stream() } });
  await finished;
  return messages;
}

function countSteps(messages) {
  return messages.reduce((sum, msg) => {
    if (msg.action === 'gcode') return sum + 1;
    if (msg.action === 'idle') return sum + msg.steps;
    return sum;
  }, 0);
}

test('RRF CSV and compressed .can encode the same 13-step timestamp gap, angles and extrusions', async () => {
  // Capture indices 0..4; timestamps in column 3 (0, 0, 12000, 12000, 15000); E in firmware fixed-point.
  // Move 1 on buckets 0..1, intentional idle gap on buckets 2..7 (6 steps),
  // Move 2 on buckets 8..9, trailing zero-step hold on buckets 10..12 (3 steps).
  const csv = [
    '0,40,0,3000,0,0,10,0,0',
    '1,48,0,3000,0,0,1.000000,0,0',
    '2,40,12000,3000,0,0,10,0,0',
    '3,48,12000,3000,0,0,1.000000,0,0',
    '4,40,15000,4500,0,0,0,0,0',
  ].join('\n');

  const csvMessages = await runRrfFixture(csv, FileFormat.RRF_CAN);
  const binMessages = await runRrfFixture(encodeCsvToCanBinary(csv), FileFormat.RRF_CAN_BINARY);

  expect(await runRrfFixture(gzipSync(encodeCsvToCanBinary(csv)), FileFormat.RRF_CAN_BINARY)).toEqual(binMessages);
  expect(binMessages).toEqual(csvMessages);
  expect(countSteps(csvMessages)).toBe(13);
  expect(csvMessages.map((m) => (m.action === 'idle' ? ['idle', m.steps] : m.action === 'gcode' ? ['gcode', m.command.type] : [m.type]))).toEqual([
    ['gcode', 'Move'],
    ['gcode', 'Move'],
    ['idle', 6],
    ['gcode', 'Move'],
    ['gcode', 'Move'],
    ['idle', 3],
    ['done'],
  ]);

  const moves = csvMessages.filter((m) => m.action === 'gcode').map((m) => m.command);
  expect(moves[0].A).toBeCloseTo(5 * STEP_ANGLE_RAD, 10);
  expect(moves[1].A).toBeCloseTo(10 * STEP_ANGLE_RAD, 10);
  expect(moves[2].A).toBeCloseTo(15 * STEP_ANGLE_RAD, 10);
  expect(moves[3].A).toBeCloseTo(20 * STEP_ANGLE_RAD, 10);
  for (const move of moves) {
    expect(move.E).toBeCloseTo(0.5 * EXTRUDER_MM_PER_STEP_RRF, 10);
  }
});

test('timed torque waits for the second axis and lasts through a dwell even without later motion', async () => {
  const csv = [
    '0,40,0,3000,0,0,10,0,0',
    '1,41,3000,3000,0,0,10,0,0',
    'T,40.0,0.05,6000',
    'T,40.0,0,381000',
  ].join('\n');
  const messages = await runRrfFixture(csv, FileFormat.RRF_CAN);
  expect(messages[4]).toMatchObject({ command: { type: 'SetTorqueMode', axis: 'A' } });
  expect(countSteps(messages.slice(5, -2))).toBe(249);
  expect(messages.at(-2)).toMatchObject({ command: { type: 'SetPositionMode', axis: 'A' } });
});

test('untimestamped CSV torque/position rows attach to the frontier bucket without shifting moves', async () => {
  const csv = [
    'T,40.0,0.05',
    'T,41.0,0.08',
    '0,40,0,3000,0,0,10,0,0',
    'T,40.0,0.0',
    '1,40,12000,3000,0,0,10,0,0',
  ].join('\n');

  const messages = await runRrfFixture(csv, FileFormat.RRF_CAN);
  // Buckets 0..1 (move 1 with leading T controls on bucket 0), bucket 2 (SetPositionMode),
  // buckets 3..7 (5 idle steps), buckets 8..9 (move 2) => 10 steps total.
  expect(countSteps(messages)).toBe(10);
  expect(messages[0]).toMatchObject({
    action: 'gcode',
    command: {
      type: 'Frame',
      commands: [
        { type: 'SetTorqueMode', axis: 'A', torqueNm: 0.05 },
        { type: 'SetTorqueMode', axis: 'B', torqueNm: 0.08 },
        { type: 'Move' },
      ],
    },
  });
  expect(messages[1]).toMatchObject({ action: 'gcode', command: { type: 'Move' } });
  expect(messages[2]).toMatchObject({ action: 'gcode', command: { type: 'SetPositionMode', axis: 'A' } });
  expect(messages[3]).toEqual({ action: 'idle', steps: 5 });
  expect(messages[4]).toMatchObject({ action: 'gcode', command: { type: 'Move' } });
});

test('long CSV torque-only runs yield cooperatively so asynchronous pause halts processing', async () => {
  const csv = Array.from({ length: 1000 }, (_, i) => `T,40.0,${i % 2 ? '0.05' : '0.0'}`).join('\n');
  let playerRef = null;
  let handled = 0;

  const player = new RrfCanPlayer({ sink: { command() {}, idle() {} } });
  playerRef = player;
  player.pacer.setAsapMode(true);
  const origHandleTorque = player._handleTorque.bind(player);
  player._handleTorque = (row) => {
    handled += 1;
    if (handled === 1) {
      setTimeout(() => { playerRef.pacer.pause(); }, 0);
    }
    return origHandleTorque(row);
  };

  const runPromise = player.run(new Blob([csv]).stream(), FileFormat.RRF_CAN);
  await new Promise((resolve) => setTimeout(resolve, 25));
  expect(handled).toBeGreaterThan(0);
  expect(handled).toBeLessThan(1000);

  player.pacer.resume();
  await runPromise;
  expect(handled).toBe(1000);
});
