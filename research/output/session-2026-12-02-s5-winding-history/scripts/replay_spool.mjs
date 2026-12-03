// Replays an archived headless run and records true spool state at every encoder read.
import fs from 'node:fs';
import readline from 'node:readline';
const [root, run, out, mode = 'original'] = process.argv.slice(2);
const { createHeadlessWorld } = await import(root + '/hp-sim-3d/app/headlessWorld.js');
const { createExternalCommandController } = await import(root + '/hp-sim-3d/app/externalCommandSocket.js');
const { setSolverIterations } = await import(root + '/hp-sim-3d/app/solver-iterations.js');
const { setPhysicsSubsteps } = await import(root + '/hp-sim-3d/app/physics-substeps.js');
const { setClosedLoopMotorFeatureFlags } = await import(root + '/hp-sim-3d/app/closed-loop-flags.js');
const { setLineLayeringFeatureFlags } = await import(root + '/hp-sim-3d/app/line-layering-flags.js');
const { CableJointComponent, CablePathComponent } = await import(root + '/src/js/cable_joints_3d/cable_joints_core.js');
const { SceneEntityInfoComponent } = await import(root + '/src/js/cable_joints_3d/ecs.js');
let scene = fs.readFileSync(run + '/sweeps.headless/scene.usda', 'utf8');
const {world, remote, dt} = createHeadlessWorld(scene, {lineLayeringEnabled:false, physicsSubsteps: 1});
class Socket { static OPEN = 1; readyState = 1; addEventListener() {} send() {} }
const controller = createExternalCommandController({
  world, url: 'ws://observation', WebSocketCtor: Socket, logger: {info(){}, log(){}, warn(){}},
  featureFlags: {
    setSolverIterationsState: (count) => setSolverIterations(world, count),
    setPhysicsSubstepsState: (count) => setPhysicsSubsteps(world, count),
    get lineLayeringEnabled() { return world.getResource('enableLayering'); },
    setLineLayeringEnabledState: (enabled) => setLineLayeringFeatureFlags(world, enabled),
    setClosedLoopMotorsEnabledState: (enabled) => setClosedLoopMotorFeatureFlags(world, enabled),
  },
  commands: { getRemoteSystem: () => remote, pushExternalCommands(batch) { batch.forEach(c => remote.addCommand(c)); return true; }, applyTimeScaleChange() {} },
  runtime: {resume(){}},
});
controller.connect();
const paths = world.query([CablePathComponent]);
const name = eid => world.getComponent(eid, SceneEntityInfoComponent)?.name;
const fd = fs.openSync(out, 'w');
const write = item => fs.writeSync(fd, JSON.stringify(item) + '\n');
write({paths: paths.map(name), dt});
const snap = () => paths.map(id => {
  const p = world.getComponent(id, CablePathComponent);
  const j0 = world.getComponent(p.jointEntities[0], CableJointComponent);
  return [p.stored[0], j0.constraintForceMagnitude, j0.restLength ?? null];
});
let step = 0, reads = 0;
for await (const line of readline.createInterface({input: fs.createReadStream(run + '/sweeps.headless/events.jsonl')})) {
  const event = JSON.parse(line);
  while (step < event.step) {
    world.update(dt); step++;
    if (step % 5 === 0) write({s: step, p: snap()});
  }
  if (event.type === 'bridge_payload' && ['command','simulation_settings','position_trace_mode','reply'].includes(event.payload.type)) {
    await controller.handlePayload(event.payload);
  }
  if (event.type === 'encoder_response' && event.axes.length) {
    const response = (await controller.handlePayload({type:'encoder_request', requestId:event.request_id, axes:event.axes})).find(m => m.type === 'encoder_response');
    write({s: step, enc: response.anglesDeg, rec: event.angles_deg});
    reads++;
    if (reads % 1000 === 0) console.error({step, reads});
  }
}
fs.closeSync(fd);
