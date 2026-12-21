import fs from 'node:fs';
import path from 'node:path';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { bakeCableSceneUsdaSource } from '../../../src/js/usd/cable_scene_baker.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { AngularVelocityComponent, layeringEnabled, PositionComponent, EncoderComponent, SceneEntityInfoComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import { WasmPhysicsEngine } from '../../../src/js/cable_joints_3d/wasm_physics_engine.js';

test('HP5 SpoolC starts at rest when angular velocity is omitted', () => {
  const authored = fs.readFileSync('public/usd_scenes/hp5.usda', 'utf8');
  const source = authored
    .replace(/def Circle "SpoolC"[\s\S]*?\n {8}\}/, spool =>
      spool.replace(/^ *float3 physics:angularVelocity = .*\n/m, ''));
  expect(source).not.toBe(authored);
  const backend = new WasmPhysicsEngine(new WebAssembly.Module(fs.readFileSync('public/wasm/cable_solver.wasm')));
  try {
    const { world, dt } = createHeadlessWorld(source, { physicsSubsteps: 1, cableSolverBackend: backend });
    const spool = world.query([SceneEntityInfoComponent])
      .find(id => world.getComponent(id, SceneEntityInfoComponent).name === 'SpoolC');
    expect(world.getComponent(spool, AngularVelocityComponent)?.omega).toMatchObject({ x: 0, y: 0, z: 0 });
    const joints = world.query([CableJointComponent]).map(id => world.getComponent(id, CableJointComponent));
    expect(joints.filter(joint => joint.entityA === spool)).toHaveLength(2);
    expect(joints.every(joint => world.entities.has(joint.entityA) && world.entities.has(joint.entityB))).toBe(true);
    world.update(dt);
  } finally {
    backend.dispose();
  }
});

test.each(['hp3', 'hp4'])('%s headless construction uses the browser no-layering geometry', machine => {
  const source = fs.readFileSync(path.resolve(__dirname, `../../../public/usd_scenes/${machine}.usda`), 'utf8');
  const unlayered = createHeadlessWorld(source, { lineLayeringEnabled: false, closedLoopMotorsEnabled: true, physicsSubsteps: 4 });
  const layered = createHeadlessWorld(source, { lineLayeringEnabled: true });
  expect(unlayered.bakedScene).toBe(bakeCableSceneUsdaSource(source, { cablePathHalfWidthOverride: 0, deriveAll: true }).source);
  expect(unlayered.bakedScene).not.toBe(layered.bakedScene);
  for (const key of ['enableLayering', 'layeringFrictionEffectiveRadius', 'layeringRenderWraps']) {
    expect(unlayered.world.getResource(key)).toBe(false);
    expect(layered.world.getResource(key)).toBe(true);
  }
  expect(unlayered.world.getResource('physicsSubsteps')).toBe(4);
  expect(layered.world.getResource('physicsSubsteps')).toBe(1);
  expect(unlayered.world.getResource('closedLoopMotorsEnabled')).toBe(true);
  expect(layered.world.getResource('closedLoopMotorsEnabled')).toBe(false);
  expect(layeringEnabled(unlayered.world)).toBe(false);
  expect(layeringEnabled(layered.world)).toBe(true);
  const lengths = ({ world }) => world.query([CablePathComponent]).map(entity => world.getComponent(entity, CablePathComponent).totalRestLength);
  // The changed bake must reach the physical cable constraints, not just metadata.
  expect(lengths(unlayered)).not.toEqual(lengths(layered));
  expect(unlayered.dt).toBe(.002);
});

test.each(['hp3', 'hp4'])('%s profiling covers every production system without changing physics', machine => {
  const source = fs.readFileSync(path.resolve(__dirname, `../../../public/usd_scenes/${machine}.usda`), 'utf8');
  const plain = createHeadlessWorld(source);
  const profiled = createHeadlessWorld(source, { profiling: { enabled: true, logEverySteps: 0, slowStepMs: Infinity } });
  expect(plain.world.getResource('performanceMonitor').enabled).toBe(false);
  for (const instance of [plain, profiled]) {
    instance.remote.addCommand({ type: 'Move', A: .01 });
    for (let step = 0; step < 20; step++) instance.world.update(instance.dt);
  }
  const stats = profiled.world.getResource('performanceMonitor').snapshot();
  expect(stats.steps).toBe(20);
  expect(stats.systems.map(row => row.system).sort()).toEqual(profiled.world.systems.map(system => system.constructor.name).sort());
  for (const row of stats.systems) {
    const substeps = row.system === 'RustPhysicsSystem' ? profiled.world.getResource('physicsSubsteps') : 1;
    expect(row.calls).toBe(20 * substeps);
    expect(row.totalMs).toBeGreaterThanOrEqual(0);
  }
  for (const Type of [PositionComponent, EncoderComponent, CablePathComponent]) {
    const read = ({ world }) => world.query([Type]).map(id => world.getComponent(id, Type));
    expect(read(profiled)).toEqual(read(plain));
  }
});

test.each(['hp3', 'hp4', 'hp5'])('%s rigid tip contacts the bed through the native solver', machine => {
  const scene = fs.readFileSync(`public/usd_scenes/${machine}.usda`, 'utf8');
  const { world, dt } = createHeadlessWorld(scene, { printContact: true, physicsSubsteps: 2 });
  const contact = world.getResource('printContact');
  expect(contact.tools.size).toBe(1);
  const tool = [...contact.tools.values()][0];
  const tip = () => tool.orientation.transformVector(tool.local).add(tool.position);
  tool.position.z -= tip().z + .00025;
  world.update(dt);
  expect(tip().z).toBeGreaterThanOrEqual(-1e-8);
  expect(contact.stats.peakBedN).toBeGreaterThan(0);
  expect(contact.time).toBeCloseTo(dt, 10);
});

test('switching collisions clears loaded contacts and restores them on the same backend', () => {
  const { world, dt } = createHeadlessWorld(fs.readFileSync('public/usd_scenes/hp4.usda','utf8'),
    { printContact: true });
  const contact = world.getResource('printContact');
  const tool = [...contact.tools.values()][0];
  const tip = () => tool.orientation.transformVector(tool.local).add(tool.position);
  for (const enabled of [true, false, true]) {
    world.setResource('collisionsEnabled', enabled);
    tool.position.z -= tip().z + .0005;
    world.update(dt);
    if (enabled) {
      expect(tip().z).toBeGreaterThanOrEqual(-1e-8);
      expect(tool.bedN).toBeGreaterThan(0);
    } else {
      expect(tool.bedN + tool.materialN).toBe(0);
      expect(tip().z).toBeLessThan(0);
    }
  }
});
