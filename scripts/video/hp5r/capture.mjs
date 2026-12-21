// Capture the production headless world's observations at native solver steps.
// The controller sends the same scheduled entries as the simulator's file player.
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { FileFormat } from '../../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledStepCount, commandSteps } from '../../../integrations/shared/scheduledCommands.js';
import {
  parseRrfMotorAxisMapFromConfigText, parseRrfDriverDirectionsFromConfigText,
} from '../../../integrations/rrf/rrfFirmwareModel.js';
import {
  PositionComponent, OrientationComponent, SceneEntityInfoComponent, RigidBodyMemberComponent,
  RadiusComponent, EncoderComponent,
} from '../../../src/js/cable_joints_3d/ecs.js';
import {
  CablePathComponent, CableJointComponent,
} from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { StepperMotorComponent } from '../../../hp-sim-3d/app/hangprinter_stepper_motor.js';

const [scene, config, can, directory] = process.argv.slice(2);
if (!directory) throw new Error('Expected machine.usda config.g print.can temporary_directory');
const cfg = fs.readFileSync(config, 'utf8');
const { world, remote, dt } = createHeadlessWorld(fs.readFileSync(scene, 'utf8'), {
  lineLayeringEnabled: false,
});
const entries = await scheduleFirmwareRecording(
  Readable.toWeb(fs.createReadStream(can)), FileFormat.RRF_CAN_BINARY, {
    dt, driverToAxis: parseRrfMotorAxisMapFromConfigText(cfg),
    driverDirections: parseRrfDriverDirectionsFromConfigText(cfg),
  },
);
const count = scheduledStepCount(entries);
const pre = 500, post = 200;
if (!count || world.getResource('physicsEngine') !== 'rust-native' || world.getResource('enableLayering')) {
  throw new Error('Need an active RRF job and the native, unlayered world');
}
world.systems.find(s => s.constructor.name === 'ExtruderSystem')?.update(world, 0);
const get = (id, type) => world.getComponent(id, type);
const name = id => get(id, SceneEntityInfoComponent).name;
const tip = get(world.query([ExtruderComponent])[0], ExtruderComponent);
const bodies = world.query([PositionComponent]);
const encoders = world.query([EncoderComponent]);
const motors = world.query([StepperMotorComponent]);
const paths = world.query([CablePathComponent]);
const layout = {
  dt, pre, post, count,
  engine: world.getResource('physicsEngine'),
  solver: world.getResource('physicsArtifact')?.sha256,
  bodies: bodies.map(id => {
    const member = get(id, RigidBodyMemberComponent);
    return {
      name: name(id), parent: member ? name(member.bodyEntity) : null,
      radius: get(id, RadiusComponent)?.radius,
    };
  }),
  encoders: encoders.map(name), motors: motors.map(name),
  paths: paths.map(id => {
    const path = get(id, CablePathComponent);
    const js = path.jointEntities.map(j => get(j, CableJointComponent));
    if (js.slice(1).some((j, i) => j.entityA !== js[i].entityB)) throw new Error(name(id));
    return {
      name: name(id), joints: path.jointEntities.map(name),
      links: [js[0].entityA, ...js.map(j => j.entityB)].map(name),
      kinds: path.linkTypes, clockwise: path.cw, rigidity: path.stiffnessPerUnitLength,
    };
  }),
};
const n = 4 + 7 * bodies.length + encoders.length + 2 * motors.length
  + layout.paths.reduce((sum, p) => sum + p.joints.length * 8 + p.links.length, 0);
const row = new Float64Array(n);
const sink = fs.openSync(directory + '/native.f64', 'wx');
fs.writeFileSync(directory + '/scene.json', JSON.stringify(layout, null, 2), {flag: 'wx'});
let cursor = 0, pending = 0;
for (let step = 0; step <= pre + count + post; step++) {
  let E = 0;
  if (step > pre && step <= pre + count) {
    if (!pending) {
      const entry = entries[cursor++];
      pending = commandSteps(entry);
      remote.addCommand(entry);
      E = (entry.commands ?? [entry]).reduce((total, cmd) => total + (cmd.E ?? 0), 0);
    }
    pending--;
  }
  if (step) world.update(dt);
  if (world.getResource('errorState')?.hasError || world.getResource('pauseState')?.paused) {
    throw new Error('Native physics halted at step ' + step);
  }
  let i = 0;
  const put = v => { row[i++] = v.x; row[i++] = v.y; row[i++] = v.z; };
  put(tip.tipPos);
  row[i++] = E;
  // Nozzle motion and commanded E are retained in full, including transit.
  tip.extrusions.length = 0;
  for (const id of bodies) {
    const m = get(id, RigidBodyMemberComponent);
    put(m?.localPosition ?? get(id, PositionComponent).pos);
    const q = m?.localOrientation ?? get(id, OrientationComponent)?.quaternion;
    row[i++] = q?.x ?? 0;
    row[i++] = q?.y ?? 0;
    row[i++] = q?.z ?? 0;
    row[i++] = q?.w ?? 1;
  }
  for (const id of encoders) row[i++] = get(id, EncoderComponent).angle;
  for (const id of motors) {
    const m = get(id, StepperMotorComponent);
    row[i++] = m.commandedAngle;
    row[i++] = m.missedSteps;
  }
  for (const id of paths) {
    const path = get(id, CablePathComponent);
    for (const j of path.jointEntities) {
      const joint = get(j, CableJointComponent);
      put(joint.attachmentPointA_world);
      put(joint.attachmentPointB_world);
      row[i++] = joint.restLength;
      row[i++] = Math.max(0, joint.constraintForceMagnitude, joint.transferredConstraintForceMagnitude ?? 0);
    }
    row.set(path.stored, i);
    i += path.stored.length;
  }
  if (i !== n || fs.writeSync(sink, row) !== n * 8) throw new Error('Partial native frame');
  if (step % 5000 === 0) console.log('native step', step, 'of', count + pre + post, row.slice(0, 4));
}
fs.closeSync(sink);
if (remote.getQueueLength() || cursor !== entries.length || pending) throw new Error('Incomplete replay');
