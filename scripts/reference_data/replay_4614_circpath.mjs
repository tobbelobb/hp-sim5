import fs from 'node:fs';
import { pathToFileURL } from 'node:url';
import { findMachine } from '../../machines/catalog.js';
import { OpenText } from '../../src/js/usd/stage.js';
import { serializeUsdaSceneAst } from '../../src/js/usd/cable_scene_baker.js';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { WasmPhysicsEngine } from '../../src/js/cable_joints_3d/wasm_physics_engine.js';
import { SceneEntityInfoComponent, PositionComponent, EncoderComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { contract, readCase, score, checkLimits } from './circpath_contract.mjs';

const root = new URL('../../', import.meta.url);
const { axes } = contract;
const XML_HOME_Z = 0.6;

export function applyCalibrationToStage(stage, calibration = null) {
  function attribute(name, key) {
    const prim = stage.GetPrimAtPath('/World/HangprinterScene/' + name);
    const attr = prim?.statements.find(item => item.reference === key);
    if (!attr) throw Error(`Missing COPacabana scene attribute ${name}.${key}`);
    return attr;
  }
  if (!calibration) return attribute;
  const scales = calibration.anchorScale ?? [1, 1, 1];
  const payloadZ = attribute('Payload', 'xformOp:translate').value[2];
  const xmlZOffset = XML_HOME_Z - payloadZ;
  for (const axis of axes) {
    const anchorPos = attribute('Anchor' + axis, 'xformOp:translate');
    const spoolPos = attribute('Spool' + axis, 'xformOp:translate');
    const oldAnchor = anchorPos.value.slice();
    const newAnchor = [
      scales[0] === 1 ? oldAnchor[0] : oldAnchor[0] * scales[0],
      scales[1] === 1 ? oldAnchor[1] : oldAnchor[1] * scales[1],
      scales[2] === 1 ? oldAnchor[2] : (oldAnchor[2] + xmlZOffset) * scales[2] - xmlZOffset,
    ];
    anchorPos.value = newAnchor;
    spoolPos.value = spoolPos.value.map((value, k) => value + (newAnchor[k] - oldAnchor[k]));
  }
  return attribute;
}

function initialScene(machine, drive, calibration = null) {
  const stage = OpenText(fs.readFileSync(new URL(machine.scene, root), 'utf8'));
  const attribute = applyCalibrationToStage(stage, calibration);
  const homeOffset = calibration?.homeOffsetM ?? [0, 0, 0];
  // Recording starts at the circle, away from home. Preserve reflector lever arm and
  // rigid geometry, then let the production scene baker derive the new rest lengths.
  for (const name of ['Payload', 'Reflector', ...axes.map(axis => 'Attach' + axis)]) {
    const position = attribute(name, 'xformOp:translate');
    position.value = position.value.map((x, i) => x + drive.initialPosition[i] + homeOffset[i]);
  }
  attribute('Payload', 'physics:mass').value = drive.massKg;
  const radii = axes.map(axis => attribute('Spool' + axis, 'radius').value);
  axes.forEach((axis, i) => {
    const force = drive.initialWinchForces[i] * Math.SQRT2;
    for (const field of ['initialTension', 'initialStorageTension']) {
      attribute('CablePath' + axis, 'cablePath:' + field).value = force;
    }
  });
  return { source: serializeUsdaSceneAst(stage.ast), radii };
}

export function simulate(drive, calibration = null) {
  const rows = drive.samples;
  const machine = findMachine(contract.machine);
  const encoderScale = calibration?.encoderScale ?? 1;
  const { source, radii } = initialScene(machine, drive, calibration);
  const backend = new WasmPhysicsEngine(new WebAssembly.Module(fs.readFileSync(new URL('public/wasm/cable_solver.wasm', root))));
  try {
    const { world, remote, dt } = createHeadlessWorld(source, { cableSolverBackend: backend,
      lineLayeringEnabled: machine.line_layering, kinematicMotors: true });
    const named = new Map(world.query([SceneEntityInfoComponent]).map(id =>
      [world.getComponent(id, SceneEntityInfoComponent).name, id]));
    const position = world.getComponent(named.get('Reflector'), PositionComponent).pos;
    const home = [position.x, position.y, position.z].map((x, i) => x - drive.initialPosition[i]);
    const encoders = axes.map(axis => world.getComponent(named.get('Spool' + axis), EncoderComponent));
    const steps = Math.round(.01 / dt);
    if (Math.abs(steps * dt - .01) > 1e-10) throw Error('Scope period must contain whole solver steps');
    // Settle the loaded assembly before starting the independent encoder clock.
    for (let i = 0; i < Math.round(1 / dt); i++) world.update(dt);
    return rows.map((row, i) => {
      if (i > 0) {
        const previous = rows[i - 1];
        for (let step = 1; step <= steps; step++) {
          const command = { type: 'Move' };
          axes.forEach((axis, k) => {
            const start = previous.payout[k] * encoderScale;
            const end = row.payout[k] * encoderScale;
            command[axis] = (start + (end - start) * step / steps) / radii[k];
          });
          remote.addCommand(command);
          world.update(dt);
          if (encoders.some((enc, k) => !(Math.abs(enc.angle - command[axes[k]]) <= 1e-9))) {
            throw Error(`Encoder drive mismatch at ${row.time} s`);
          }
        }
      }
      if (world.getResource('errorState')?.hasError) throw Error(`Solver failed at ${row.time} s`);
      return [row.time, position.x - home[0], position.y - home[1], position.z - home[2]];
    });
  } finally {
    backend.dispose();
  }
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const recording = readCase(process.argv[2] ?? '20_Std_Load13900');
  const result = score(recording, simulate(recording.drive));
  console.log(JSON.stringify(result, null, 2));
  checkLimits(result, 'hp-sim-3d');
}
