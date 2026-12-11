// Play one real Klipper job through both production Klipper transports of hp-sim5:
//  (1) live API path: motion_report/dump_stepper batches -> klipperTerminalBridge broadcast
//      -> klipperPacerWorker -> KlipperBucketedMotionCore.consumeStepperBatch({stepperName})
//  (2) upload path: Klipper batch-mode .serial -> KlipperMcuCommandPlayer (worker protocol)
// Prints JSON: final absolute angle per simulator axis (rad) and total extrusion (mm).
// usage: node _klipper_paths.mjs <out.serial> <batches.json> [klipper.cfg]
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
export const REPO = path.resolve(HERE, '../../../../..');
const { KlipperBucketedMotionCore } = await import(path.join(REPO, 'integrations/klipper/klipperMotionCore.js'));
const { serveKlipperMcuCommandPlayer } = await import(path.join(REPO, 'integrations/klipper/klipperMcuCommandPlayer.js'));
const { buildMotorCatalogFromConfig, resolveMotorToken } = await import(path.join(REPO, 'integrations/klipper/klipperMotorAddressConfig.js'));
export const { STEP_ANGLE_RAD, EXTRUDER_MM_PER_STEP_KLIPPER } = await import(path.join(REPO, 'integrations/klipper/klipperFirmwareModel.js'));

function finalPositions(commands) {
  const angles = {};
  let extrusion = 0;
  const visit = (c) => {
    if (!c) return;
    if (c.type === 'Frame') return c.commands.forEach(visit);
    if (c.type === 'Move') {
      for (const [k, v] of Object.entries(c)) {
        if (k === 'type' || k === 'at' || k === 'span') continue;
        if (k === 'E') extrusion += v; else angles[k] = v;
      }
    }
    if (c.type === 'Add to reference') {
      for (const [k, v] of Object.entries(c)) if (k !== 'type' && k !== 'at' && k !== 'span') angles[`ref:${k}`] = (angles[`ref:${k}`] || 0) + v;
    }
  };
  commands.forEach(visit);
  return { angles, extrusion };
}

// Exactly what klipperPacerWorker.flushBufferedApiMotion does with each released batch.
export function playApi(batchesByStepper) {
  const core = new KlipperBucketedMotionCore();
  const all = [];
  for (const [name, batches] of Object.entries(batchesByStepper)) {
    for (const b of batches) all.push({ name, ...b });
  }
  all.sort((a, b) => a.first_clock - b.first_clock);
  // The terminal bridge rebases start_mcu_position to the session's first batch.
  const origin = {};
  for (const b of all) {
    origin[b.name] ??= b.start_mcu_position;
    core.consumeStepperBatch({ stepperName: b.name, firstClock: b.first_clock,
      startMcuPosition: b.start_mcu_position - origin[b.name], data: b.data });
  }
  return finalPositions(core.flushCommands({ force: true }));
}

export async function playSerial(serialPath) {
  let onMessage;
  const commands = [];
  const done = new Promise((resolve, reject) => {
    serveKlipperMcuCommandPlayer({
      addEventListener: (_, l) => { onMessage = l; },
      postMessage: (m) => {
        if (m.action === 'gcode') commands.push(m.command);
        if (m.type === 'done') resolve();
        if (m.type === 'error') reject(new Error(m.message));
      },
    });
  });
  onMessage({ data: { type: 'set_asap_mode', enable: true } });
  const bytes = fs.readFileSync(serialPath);
  void onMessage({ data: { type: 'filename_upload', filename: { name: 'job.serial', stream: () => new Blob([bytes]).stream() } } });
  await done;
  return finalPositions(commands);
}

export function catalogAxes(cfgPath) {
  const catalog = buildMotorCatalogFromConfig(cfgPath);
  const out = {};
  for (const d of catalog.stepperDescriptors) {
    out[d.stepperName] = { axis: d.axis, address: d.addressKey,
      resolvesTo: d.addressKey ? resolveMotorToken(d.addressKey, catalog).resolved?.stepperName ?? null : null };
  }
  return out;
}

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  const [serialPath, batchesPath, cfgPath] = process.argv.slice(2);
  const batches = JSON.parse(fs.readFileSync(batchesPath, 'utf8'));
  const result = {
    stepAngleRad: STEP_ANGLE_RAD,
    extruderMmPerStep: EXTRUDER_MM_PER_STEP_KLIPPER,
    api: playApi(batches),
    serial: await playSerial(serialPath),
    catalog: cfgPath ? catalogAxes(cfgPath) : null,
  };
  process.stdout.write(JSON.stringify(result));
}
