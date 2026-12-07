import fs from 'node:fs';
import { Readable } from 'node:stream';
import { createHeadlessWorld } from '../../../../hp-sim-3d/app/headlessWorld.js';
import {
  PositionComponent,
  RigidBodyComponent,
  SceneEntityInfoComponent,
} from '../../../../src/js/cable_joints_3d/ecs.js';
import { CablePathComponent } from '../../../../src/js/cable_joints_3d/cable_joints_core.js';
import { parseRrfMotorAxisMapFromConfigText } from '../../../../integrations/rrf/rrfFirmwareModel.js';
import { FileFormat } from '../../../../integrations/shared/fileFormatUtils.js';
import { commandSteps, scheduledStepCount } from '../../../../integrations/shared/scheduledCommands.js';
import { scheduleFirmwareRecording } from '../../../../integrations/shared/scheduleFirmwareRecording.js';

const input = JSON.parse(fs.readFileSync(0, 'utf8'));
const { scenePath, configPath, krMPerN, strained, overrideInitialStorageTension, cases } = input;

let sceneText = fs.readFileSync(scenePath, 'utf8');
if (overrideInitialStorageTension !== undefined && overrideInitialStorageTension !== null) {
  sceneText = sceneText.replace(
    /(^\s*custom double cablePath:initialStorageTension\s*=\s*)[-+\d.eE]+\s*$/gm,
    `$1${Number(overrideInitialStorageTension)}`
  );
}
if (krMPerN > 0 || strained) {
  sceneText = sceneText.replace(
    /(^\s*custom double cablePath:stiffnessPerUnitLength\s*=\s*[-+\d.eE]+)\s*$/gm,
    `$1\n            custom double cablePath:spoolRadialFlattening = ${krMPerN}\n` +
    `            custom bool cablePath:strainedSpoolStorage = ${strained ? 'true' : 'false'}`
  );
}
const configText = fs.readFileSync(configPath, 'utf8');
const driverToAxis = parseRrfMotorAxisMapFromConfigText(configText);

function findEffectorEntity(world) {
  for (const id of world.query([RigidBodyComponent, SceneEntityInfoComponent, PositionComponent])) {
    const info = world.getComponent(id, SceneEntityInfoComponent);
    if (info?.name === 'Effector') return id;
  }
  return world.query([RigidBodyComponent, PositionComponent])[0];
}

function findSettleSteps(commands, targetCount) {
  const pauses = [];
  let cursor = 0;
  let motionStepsSincePause = 0;
  let idleStartCursor = null;
  let idleRunSteps = 0;

  for (const cmd of commands) {
    const n = commandSteps(cmd);
    if (cmd.type === 'Idle') {
      if (idleStartCursor === null) {
        idleStartCursor = cursor;
        idleRunSteps = 0;
      }
      idleRunSteps += n;
    } else {
      if (idleStartCursor !== null) {
        if (motionStepsSincePause >= 10 && idleRunSteps >= 90) {
          pauses.push(idleStartCursor + Math.min(idleRunSteps - 2, 100));
          motionStepsSincePause = 0;
        }
        idleStartCursor = null;
        idleRunSteps = 0;
      }
      motionStepsSincePause += n;
    }
    cursor += n;
  }

  const total = scheduledStepCount(commands);
  pauses.push(total + 120);
  if (pauses.length !== targetCount) {
    throw new Error(
      `Expected ${targetCount} settle steps, got ${pauses.length}: pauses=${JSON.stringify(pauses)} total=${total}`
    );
  }
  return { settleStepsList: pauses, totalCmdSteps: total };
}

const results = {};
for (const entry of cases) {
  const { name, csvPath, targetsM, settleSteps = 100 } = entry;
  const commands = await scheduleFirmwareRecording(
    Readable.toWeb(fs.createReadStream(csvPath)),
    FileFormat.RRF_CAN,
    { dt: 0.002, driverToAxis }
  );
  const { settleStepsList, totalCmdSteps } = findSettleSteps(commands, targetsM.length);
  const { world, remote, dt } = createHeadlessWorld(sceneText, {
    lineLayeringEnabled: false,
    closedLoopMotorsEnabled: true,
    physicsSubsteps: 1,
  });
  const backend = world.getResource('cableSolverBackend');
  try {
    const effector = findEffectorEntity(world);
    for (let i = 0; i < settleSteps; i++) world.update(dt);
    const p0 = { ...world.getComponent(effector, PositionComponent).pos };

    remote.commands = commands;
    const totalSteps = Math.max(totalCmdSteps, ...settleStepsList) + 60;
    const sampled = [];
    let nextIdx = 0;
    for (let step = 1; step <= totalSteps; step++) {
      world.update(dt);
      while (nextIdx < settleStepsList.length && step === settleStepsList[nextIdx]) {
        const p = world.getComponent(effector, PositionComponent).pos;
        const dxMm = (p.x - p0.x - targetsM[nextIdx][0]) * 1000.0;
        const dyMm = (p.y - p0.y - targetsM[nextIdx][1]) * 1000.0;
        const dzMm = (p.z - p0.z - targetsM[nextIdx][2]) * 1000.0;
        const errMm = Math.hypot(dxMm, dyMm, dzMm);
        sampled.push({
          idx: nextIdx,
          timeS: Number((step * dt).toFixed(4)),
          posMm: [(p.x - p0.x) * 1000, (p.y - p0.y) * 1000, (p.z - p0.z) * 1000],
          targetMm: targetsM[nextIdx].map(v => v * 1000),
          errMm,
          deltaMm: [dxMm, dyMm, dzMm],
        });
        nextIdx += 1;
      }
    }
    const errs = sampled.map(s => s.errMm);
    const rmsErrMm = Math.sqrt(errs.reduce((a, e) => a + e * e, 0) / Math.max(1, errs.length));
    const maxErrMm = errs.length ? Math.max(...errs) : 0;
    const paths = world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent));
    results[name] = {
      sampled,
      rmsErrMm,
      maxErrMm,
      finalStoredM: paths.map(p => p.stored[0]),
    };
  } finally {
    backend.dispose();
  }
}

console.log(JSON.stringify(results, null, 2));
