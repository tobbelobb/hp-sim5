import test from 'node:test';
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import fs from 'node:fs';
import { setImmediate } from 'node:timers/promises';
import { runFixture } from '../parity3d/oracle.mjs';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { NativePhysicsEngine, loadNativePhysicsAddon } from '../../src/js/cable_joints_3d/native_physics_engine.js';
import { WasmPhysicsEngine } from '../../src/js/cable_joints_3d/wasm_physics_engine.js';
import { ENTITY_LEN } from '../../src/js/cable_joints_3d/rust_physics_engine.js';
import { CableJointComponent, CablePathComponent } from '../../src/js/cable_joints_3d/cable_joints_core.js';
import { PositionComponent, SceneEntityInfoComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { OpenText, getAttribute } from '../../src/js/usd/stage.js';
import { cableWasmSourceSection } from '../../scripts/cable_wasm_sources.mjs';
import { compareCheckpoints, runTrajectory } from '../../scripts/profile_headless.mjs';
import { preparePhysicsArtifacts } from './physics_artifacts.mjs';

preparePhysicsArtifacts('native', 'wasm');

// Two immobile 1 m legs. Isolate preload from gravity, motion and guide slip.
function structuralHomeScene(ea, firstRestLength, seriesCompliance = 0.001) {
  const anchors = ['Left', 'Middle', 'Right'].map((name, x) => `
    def Xform "${name}" {
      token[] ecs:tags = ["Anchor"]
      double3 xformOp:translate = (${x}, 0, 0)
      uniform token[] xformOpOrder = ["xformOp:translate"]
    }`).join('\n');
  return `#usda 1.0
(
  timeCodesPerSecond = 500
)
def Xform "World" {
  def PhysicsScene "PhysicsScene" {
    vector3d physics:gravityDirection = (0, 0, -1)
    double physics:gravityMagnitude = 0
  }
  def Xform "Scene" {
    ${anchors}
    def CableJoint "J0" {
      rel physics:body0 = </World/Scene/Left>
      rel physics:body1 = </World/Scene/Middle>
      ${firstRestLength === undefined ? '' : `double restLength = ${firstRestLength}`}
    }
    def CableJoint "J1" {
      rel physics:body0 = </World/Scene/Middle>
      rel physics:body1 = </World/Scene/Right>
    }
    def Xform "Path" (apiSchemas = ["CablePathAPI"]) {
      rel cablePath:joints = [</World/Scene/J0>, </World/Scene/J1>]
      token[] cablePath:linkTypes = ["attachment", "attachment", "attachment"]
      bool[] cablePath:clockwise = [0, 0, 0]
      double cablePath:stiffnessPerUnitLength = ${ea}
      double cablePath:seriesCompliance = ${seriesCompliance}
      double cablePath:initialTension = 20.0
    }
  }
}`;
}

const fixtures = new URL('../fixtures/engine_parity/', import.meta.url);
test('local defaults are native, isolated, editable and safe to clear', () => {
  const scene = fs.readFileSync(new URL('../../public/usd_scenes/hp3.usda', import.meta.url), 'utf8');
  const first = createHeadlessWorld(scene), second = createHeadlessWorld(scene);
  assert.equal(first.world.getResource('physicsEngine'), 'rust-native');
  assert(['release', 'profiling', 'dev'].includes(first.world.getResource('physicsArtifact').build.profile));
  first.world.update(first.dt);
  const backend = first.world.getResource('cableSolverBackend');
  const spoolParams = () => backend.transport.exportSpoolState(0).slice(1, 3);
  assert.deepEqual(Array.from(spoolParams()), [-1, -1]); // Inherit both constitutive parameters from Rust.
  first.world.setResource('strainedSpoolStorage', false);
  first.world.setResource('spoolRadialFlattening', 0);
  first.world.update(first.dt);
  assert.deepEqual(Array.from(spoolParams()), [0, 0]);
  const id = first.world.query([PositionComponent])[0];
  const pos = first.world.getComponent(id, PositionComponent).pos;
  const old = pos.x; pos.x += .1;
  assert.equal(backend.entityRegion.data[0], old + .1);
  assert.notEqual(pos.x, second.world.getComponent(id, PositionComponent).pos.x);
  const retained = backend.entityRegion.data;
  assert.throws(() => structuredClone(retained, { transfer: [retained.buffer] }), /transfer|clone/i);
  first.world.clear(); first.world.update(first.dt);
  assert.equal(pos.x, old + .1);
  assert.equal(retained.byteLength, 0);
  assert.equal(backend.ids.length, 0);
  backend.dispose(); second.world.getResource('cableSolverBackend').dispose();
});
test('native boundary rejects malformed records, indices and disposed handles', () => {
  const { addon } = loadNativePhysicsAddon();
  assert.throws(() => addon.create(new Float64Array(1), new Float64Array(), 0), /records/);
  assert.throws(() => addon.create(new Float64Array(), new Float64Array([1, 0]), 1), /path/);
  // Two entities, each the other's parent (entity slot 50).
  const cycle = new Float64Array(2 * ENTITY_LEN); cycle[50] = 1; cycle[ENTITY_LEN + 50] = 0;
  assert.throws(() => addon.create(cycle, new Float64Array(), 0), /parent/);
  const host = addon.create(new Float64Array(), new Float64Array(), 0);
  const options = host.options();
  assert.throws(() => host.path(-1), /index/);
  assert.throws(() => host.step(NaN), /timestep/);
  host.dispose(); assert.equal(options.byteLength, 0);
  assert.throws(() => host.step(.002), /disposed/);
});

for (const [name, createBackend] of [
  ['native', () => new NativePhysicsEngine()],
  ['Wasm', () => new WasmPhysicsEngine(new WebAssembly.Module(
    fs.readFileSync(new URL('../../public/wasm/cable_solver.wasm', import.meta.url))))],
]) {
  test(`${name} preserves structural preload when a derived rest length is supplied by hand`, () => {
    const solveFirstStep = source => {
      const backend = createBackend();
      try {
        const { world, dt, bakedScene } = createHeadlessWorld(source, {
          cableSolverBackend: backend, scenePrimPath: '/World/Scene',
        });
        const stage = OpenText(bakedScene);
        const prims = ['J0', 'J1'].map(joint => stage.GetPrimAtPath(`/World/Scene/${joint}`));
        const lengths = prims.map(prim => getAttribute(prim, 'restLength'));
        const provenance = prims.map(prim => getAttribute(prim, 'restLengthSource'));
        world.update(dt);
        const tensions = world.query([CableJointComponent])
          .map(id => world.getComponent(id, CableJointComponent).constraintForceMagnitude);
        return { lengths, tensions, provenance, bakedScene };
      } finally {
        backend.dispose();
      }
    };

    for (const ea of [0, 2000]) {
      const derived = solveFirstStep(structuralHomeScene(ea));
      const mixed = solveFirstStep(structuralHomeScene(ea, derived.lengths[0]));
      assert.deepEqual(derived.provenance, ['derived', 'derived']);
      assert.deepEqual(mixed.provenance, ['authored', 'derived']);
      assert.deepEqual(mixed.lengths, derived.lengths);
      assert.deepEqual(mixed.tensions, derived.tensions);
      const rebaked = solveFirstStep(mixed.bakedScene);
      assert.deepEqual(rebaked.lengths, mixed.lengths);
      assert.deepEqual(rebaked.provenance, mixed.provenance);
      assert.deepEqual(rebaked.tensions, mixed.tensions);

      // Each leg takes 10 mm of support deflection. At EA=2000 N the remaining
      // 990 mm is stretched by 1%. XPBD uses the geometric metre for rope
      // compliance, so its first-step force is 19.801980198 N in that case.
      const expectedRest = ea === 0 ? 0.99 : 0.99 / 1.01;
      const expectedTension = ea === 0 ? 20 : 19.8019801980198;
      assert.equal(mixed.tensions.length, 2);
      mixed.lengths.forEach(length => assert.ok(Math.abs(length - expectedRest) < 1e-12, `rest length: ${length}`));
      mixed.tensions.forEach(tension => assert.ok(Math.abs(tension - expectedTension) < 1e-9, `startup tension: ${tension}`));
    }

    const measured = solveFirstStep(structuralHomeScene(0, 0.985));
    assert.deepEqual(measured.lengths, [0.985, 0.99]);
    assert.ok(Math.abs(measured.tensions[0] - 30) < 1e-9);
    assert.ok(Math.abs(measured.tensions[1] - 20) < 1e-9);
  });

  test(`${name} keeps an HP3 routed path's preload when either span length is supplied by hand`, () => {
    const source = fs.readFileSync(new URL('../../public/usd_scenes/hp3.usda', import.meta.url), 'utf8')
      .replace('custom double cablePath:stiffnessPerUnitLength = 20000.0',
        `custom double cablePath:stiffnessPerUnitLength = 20000.0
         custom double cablePath:seriesCompliance = 0.0005
         custom double cablePath:initialTension = 12.0`);
    const jointNames = ['JointAL_0', 'JointAL_1'];
    const observe = input => {
      const backend = createBackend();
      try {
        const { world, dt, bakedScene } = createHeadlessWorld(input, { cableSolverBackend: backend });
        const stage = OpenText(bakedScene);
        const lengths = jointNames.map(joint =>
          getAttribute(stage.GetPrimAtPath(`/World/HangprinterScene/${joint}`), 'restLength'));
        const joints = new Map(world.query([CableJointComponent, SceneEntityInfoComponent]).map(id =>
          [world.getComponent(id, SceneEntityInfoComponent).name, world.getComponent(id, CableJointComponent)]));
        const routedJoints = jointNames.map(joint => joints.get(joint));
        const spans = routedJoints.map(joint =>
          joint.attachmentPointA_world.distanceTo(joint.attachmentPointB_world));
        const forceTrace = [];
        for (let step = 0; step < 100; step++) {
          world.update(dt);
          forceTrace.push(routedJoints.map(joint => joint.constraintForceMagnitude));
        }
        return { spans, lengths, forceTrace };
      } finally {
        backend.dispose();
      }
    };

    const derived = observe(source);
    const [feed, outgoing] = derived.spans;
    assert.ok(Math.abs(feed - outgoing) > 0.1, 'exercise unequal spans');
    assert.ok(derived.forceTrace[0].every(tension => tension > 5), 'exercise loaded spans');
    // Independent length closure. The total support extension is 6 mm.
    // Uniform rope and support fractions make both rest/geometry ratios equal.
    const pathRest = (feed + outgoing - 0.006) / 1.0006;
    assert.ok(Math.abs(derived.lengths[0] + derived.lengths[1] - pathRest) < 1e-12);
    assert.ok(Math.abs(derived.lengths[0] / feed - derived.lengths[1] / outgoing) < 1e-12);

    jointNames.forEach((joint, i) => {
      const header = `def CableJoint "${joint}"\n        {`;
      const mixed = source.replace(header, `${header}\n            double restLength = ${derived.lengths[i]}`);
      assert.notEqual(mixed, source);
      assert.deepEqual(observe(mixed), derived);
    });
  });

  test(`${name} reports failed cable steps and preserves the last completed state`, () => {
    const backend = createBackend();
    try {
      const { world, dt } = createHeadlessWorld(structuralHomeScene(1000, 0.5, 0), {
        cableSolverBackend: backend, scenePrimPath: '/World/Scene',
      });
      world.update(dt);
      const path = world.getComponent(world.query([CablePathComponent])[0], CablePathComponent);
      const valid = path.compliancePerUnitLength;
      for (const [compliance, message] of [
        [0, 'Cable constraints did not converge'], // Fixed anchors cannot shorten.
        [Number.MAX_VALUE, 'Non-finite physics step'], // Finite input overflows at 2 ms.
      ]) {
        path.compliancePerUnitLength = compliance;
        const before = backend.regions.map(region => region.data.slice());
        assert.throws(() => world.update(dt), { name: 'RangeError', message });
        backend.refreshMemory();
        assert.deepEqual(backend.regions.map(region => region.data.slice()), before);
      }
      path.compliancePerUnitLength = valid;
      world.update(dt);
    } finally { backend.dispose(); }
  });

  test(`${name} rejects non-finite positions without advancing physics`, () => {
    const scene = fs.readFileSync(new URL('../../public/usd_scenes/hp3.usda', import.meta.url), 'utf8');
    const backend = createBackend(), control = createBackend();
    const snapshot = engine => engine.regions.map(region => region.data.slice());
    try {
      const { world, dt } = createHeadlessWorld(scene, { cableSolverBackend: backend });
      const reference = createHeadlessWorld(scene, { cableSolverBackend: control }).world;
      const step = () => world.update(dt);
      for (let i = 0; i < 200; i++) {
        step();
        reference.update(dt);
      }
      const joints = world.query([CableJointComponent]).map(id => world.getComponent(id, CableJointComponent));
      const joint = joints.find(joint => joint.constraintForceMagnitude > 0);
      assert.ok(joint, 'the settled reference cable carries a load');
      const pos = world.getComponent(joint.entityA, PositionComponent).pos;
      const row = backend.index.get(joint.entityA);
      for (const [axis, invalid] of [['x', NaN], ['x', Infinity], ['y', -Infinity], ['z', NaN]]) {
        const original = pos[axis], topology = backend.topologyVersion;
        pos[axis] = invalid;
        const before = snapshot(backend);
        assert.throws(step, { name: 'RangeError', message: `Non-finite physics position at entity row ${row}` });
        assert.deepEqual(snapshot(backend), before);
        assert.equal(backend.topologyVersion, topology);
        pos[axis] = original;
        step();
        reference.update(dt);
        assert.deepEqual(snapshot(backend), snapshot(control));
      }
    } finally {
      backend.dispose();
      control.dispose();
    }
  });
}
test('native views retain their allocation after their host is collected', { skip: !global.gc }, async () => {
  let host = loadNativePhysicsAddon().addon.create(new Float64Array(), new Float64Array(), 0);
  const reference = new WeakRef(host), options = host.options();
  options[0] = 37; host = null;
  await setImmediate(); global.gc(); await setImmediate(); global.gc(); await setImmediate();
  assert.equal(reference.deref(), undefined);
  assert.equal(options[0], 37);
  options[0] = 38; assert.equal(options[0], 38);
});
test('native and Wasm compile the same unconditional Rust physics sources', () => {
  const { info: { build } } = loadNativePhysicsAddon();
  assert(!build.target.startsWith('wasm'), 'The addon must be compiled for a native target');
  const crate = new URL('../../src/wasm/cable_solver/', import.meta.url);
  const profile = build.profile === 'dev' ? 'debug' : build.profile;
  // Cargo's dep-info lists the files actually compiled, rather than a parallel
  // hand-maintained source list. A trained native build also records its PGO profile.
  const dependencies = file => fs.readFileSync(new URL(file, crate), 'utf8')
    .split('\n')[0].split(': ')[1].split(' ').filter(input => input !== build.pgo?.profile).join(' ');
  const native = dependencies(`target/${build.target}/${profile}/libhp_sim5_cable_solver.d`);
  const wasm = dependencies('target/wasm32-unknown-unknown/release/hp_sim5_cable_solver.d');
  assert(native.length > 0);
  assert.equal(native, wasm);
  assert.match(native, /src\/engine\.rs/);
  assert.match(native, /src\/engine\/spool\.rs/);
  const browserWasm = fs.readFileSync(new URL('../../public/wasm/cable_solver.wasm', import.meta.url));
  const section = cableWasmSourceSection();
  assert.ok(browserWasm.subarray(-section.length).equals(section), 'The browser must use the Wasm artifact built from these sources');
  // Identical files must not hide alternate physics behind target/feature cfgs.
  for (const file of fs.readdirSync(new URL('src/', crate), { recursive: true }).filter(file => file.endsWith('.rs'))) {
    const source = fs.readFileSync(new URL(`src/${file}`, crate), 'utf8');
    assert.equal(build.sources[`src/${file}`], createHash('sha256').update(source).digest('hex'),
      `Native rebuilds must track ${file}`);
    assert.doesNotMatch(source,
      /#\s*!?\[\s*(?:cfg|cfg_attr)\b|\bcfg!\s*\(/, `Conditional physics in ${file}`);
  }
});

test('native topology changes detach obsolete path views', () => {
  const fixture = JSON.parse(fs.readFileSync(new URL('topology_feature_flags.json', fixtures)));
  const backend = new NativePhysicsEngine();
  let detachments = 0;
  const advance = backend.stepPhysics.bind(backend);
  backend.stepPhysics = (world, dt) => {
    const old = backend.regions.slice(2), version = backend.topologyVersion;
    advance(world, dt);
    if (old.length && version !== backend.topologyVersion) {
      assert(old.every(region => region.data.byteLength === 0)); detachments++;
    }
  };
  try {
    runFixture({ ...fixture, systems: [], pipeline: true }, { cableSolverBackend: backend });
    assert(detachments > 0);
  } finally {
    backend.dispose();
  }
});

test('native idle batches match single steps across cable path topology changes', () => {
  const fixture = { ...JSON.parse(fs.readFileSync(new URL('topology_feature_flags.json', fixtures))), pipeline: true };
  const count = 8;
  const single = new NativePhysicsEngine(), batched = new NativePhysicsEngine();
  const stepMany = batched.transport.stepMany;
  let topologyStops = 0;
  batched.transport.stepMany = (dt, remaining) => {
    const result = stepMany(dt, remaining);
    if (result.topology !== batched.topologyVersion && result.steps < remaining) topologyStops++;
    return result;
  };
  batched.stepPhysics = (world, dt) => {
    assert.equal(batched.stepBatch(world, dt, count), count);
  };
  try {
    const { snapshots: expected } = runFixture({
      ...fixture, steps: fixture.steps.flatMap(step => [step, ...Array.from({ length: count - 1 }, () => ({ dt: step.dt }))]),
    }, { cableSolverBackend: single });
    const { snapshots: actual } = runFixture(fixture, { cableSolverBackend: batched });
    assert.ok(topologyStops >= 2, 'batches stop and resume after multiple topology changes');
    compareCheckpoints(actual, expected.filter((_, index) => index % count === 0)
      .map((snapshot, step) => ({ ...snapshot, step })), { atol: 1e-10, rtol: 1e-10 });
  } finally {
    single.dispose();
    batched.dispose();
  }
});

for (const machine of ['hp3', 'hp4']) {
  test(`native smoke: ${machine} consumes commands and advances encoders`, () => {
    const scene = fs.readFileSync(new URL(`../../public/usd_scenes/${machine}.usda`, import.meta.url), 'utf8');
    const instance = createHeadlessWorld(scene);
    const commands = Array.from({ length: 20 }, (_, i) => ({ type: 'Move', A: (i + 1) * .0001 }));
    try {
      const { checkpoints } = runTrajectory(instance, { boundaries: [{ step: 0, commands }] }, 20, 1);
      const first = checkpoints[0].snapshot, last = checkpoints.at(-1).snapshot;
      assert.equal(last.queueLength, 0);
      assert.equal(instance.remote.history.length, commands.length);
      assert(last.motors.some((motor, i) => Math.abs(motor.encoder - first.motors[i].encoder) > 1e-6));
      assert(last.cables.length > 0);
      assert(last.cables.some(cable => cable.segments.some(segment => segment.force_n > 0)));
      assert(checkpoints.every(checkpoint => checkpoint.snapshot.motors.every(motor => Number.isFinite(motor.encoder))));
    } finally {
      instance.world.getResource('cableSolverBackend').dispose();
    }
  });
}

test('USDA stepper stick-slip and cable elongation hysteresis attributes load into native physics', async () => {
  const { CablePathComponent } = await import('../../src/js/cable_joints_3d/cable_joints_core.js');
  const { StepperMotorComponent } = await import('../../hp-sim-3d/app/hangprinter_stepper_motor.js');
  let scene = fs.readFileSync(new URL('../../public/usd_scenes/hp3.usda', import.meta.url), 'utf8');
  scene = scene.replace(/(^\s*custom double stepper:holdingTorque\s*=\s*[-+\d.eE]+)\s*$/gm,
    '$1\n            custom double stepper:coulombFriction = 0.008\n            custom double stepper:stictionTorque = 0.012\n            custom double stepper:stictionSpeed = 0.25');
  scene = scene.replace(/(^\s*custom double cablePath:stiffnessPerUnitLength\s*=\s*[-+\d.eE]+)\s*$/gm,
    '$1\n            custom double cablePath:hysteresisFraction = 0.35\n            custom double cablePath:hysteresisRecoveryTime = 90');
  const instance = createHeadlessWorld(scene);
  try {
    const { world } = instance;
    const motors = world.query([StepperMotorComponent]).map(id => world.getComponent(id, StepperMotorComponent));
    const paths = world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent));
    assert(motors.length === 4 && motors.every(m => m.coulombFriction === 0.008 && m.stictionTorque === 0.012 && m.stictionSpeed === 0.25));
    assert(paths.length > 0 && paths.every(p => p.hysteresisFraction === 0.35 && p.hysteresisRecoveryTime === 90));
    const L0 = paths.map(p => p.totalRestLength);
    for (const m of motors) { m.torqueMode = true; m.targetTorque = 0.4; }
    for (let i = 0; i < 500; i++) world.update(0.002);
    const L_load = paths.map(p => p.totalRestLength);
    assert(L_load.some((l, i) => (l - L0[i]) * 1000 > 0.1));
  } finally {
    instance.world.getResource('cableSolverBackend').dispose();
  }
});

test('spool physics preserves history across ECS rebuilds, backend transfer, and matches Native vs Wasm', async () => {
  const { CablePathComponent } = await import('../../src/js/cable_joints_3d/cable_joints_core.js');
  const { StepperMotorComponent } = await import('../../hp-sim-3d/app/hangprinter_stepper_motor.js');
  const wasmModule = new WebAssembly.Module(
    fs.readFileSync(new URL('../../public/wasm/cable_solver.wasm', import.meta.url))
  );
  let scene = fs.readFileSync(new URL('../../public/usd_scenes/hp3.usda', import.meta.url), 'utf8');
  scene = scene.replace(/(^\s*custom double cablePath:stiffnessPerUnitLength\s*=\s*[-+\d.eE]+)\s*$/gm,
    '$1\n            custom double cablePath:spoolRadialFlattening = 0.000000422\n            custom bool cablePath:strainedSpoolStorage = true\n            custom double cablePath:initialStorageTension = 25');

  const runCase = (mode) => {
    const backend = mode === 'wasm' ? new WasmPhysicsEngine(wasmModule) : new NativePhysicsEngine();
    const instance = createHeadlessWorld(scene, { cableSolverBackend: backend });
    const { world, dt } = instance;
    let activeBackend = backend;
    try {
      const motors = world.query([StepperMotorComponent]).map(id => world.getComponent(id, StepperMotorComponent));
      const paths = world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent));
      assert(paths.length > 0 && paths.every(p =>
        Math.abs(p.spoolRadialFlattening - 0.422e-6) < 1e-12
        && p.strainedSpoolStorage === true
        && p.initialStorageTension === 25));

      // Phase 1: Wind at elevated torque to build non-trivial LIFO coils.
      for (const m of motors) { m.torqueMode = true; m.targetTorque = 0.25; }
      for (let i = 0; i < 80; i++) world.update(dt);

      if (mode === 'rebuild') {
        // Force a full Rust PhysicsWorld recreation via ECS structureVersion bump.
        world.structureVersion += 1;
      } else if (mode === 'transfer') {
        // Dispose Native backend (which snapshots spoolHistory into ECS) and continue on Wasm.
        activeBackend.dispose();
        const wasmBackend = new WasmPhysicsEngine(wasmModule);
        const sys = world.systems.find(s => s.backend === activeBackend);
        sys.backend = wasmBackend;
        world.setResource('cableSolverBackend', wasmBackend);
        activeBackend = wasmBackend;
      }

      // Phase 2: Reverse torque to unwind the stored coils at a different tension.
      for (const m of motors) { m.targetTorque = -0.10; }
      for (let i = 0; i < 80; i++) world.update(dt);

      activeBackend.syncSpoolHistory(world);
      return {
        stored: paths.map(p => [...p.stored]),
        totalRest: paths.map(p => p.totalRestLength),
        histories: paths.map(p => Array.from(p.spoolHistory ?? [])),
      };
    } finally {
      activeBackend.dispose();
    }
  };

  const nativeCont = runCase('native');
  const wasmCont = runCase('wasm');
  const rebuilt = runCase('rebuild');
  const transferred = runCase('transfer');

  assert(nativeCont.histories.every(h => h.length >= 14), 'spoolHistory must be exported');
  for (const [label, other] of [['wasm', wasmCont], ['rebuild', rebuilt], ['transfer', transferred]]) {
    for (let p = 0; p < nativeCont.stored.length; p++) {
      for (let k = 0; k < nativeCont.stored[p].length; k++) {
        assert(Math.abs(nativeCont.stored[p][k] - other.stored[p][k]) < 1e-12,
          `${label}: stored[${p}][${k}] mismatch (${nativeCont.stored[p][k]} vs ${other.stored[p][k]})`);
      }
      assert(Math.abs(nativeCont.totalRest[p] - other.totalRest[p]) < 1e-12,
        `${label}: totalRest[${p}] mismatch`);
    }
  }
});

test('JS cableStoredLengthAfterRotation and cableTargetLengthDelta match layered strained Rust solver', async () => {
  const {
    CablePathComponent,
    CableJointComponent,
    cableGeometricStoredLength,
    cableStoredLengthAfterRotation,
  } = await import('../../src/js/cable_joints_3d/cable_joints_core.js');
  const { cableTargetLengthDelta } = await import('../../hp-sim-3d/app/flightRecorderSnapshot.js');
  const { StepperMotorComponent } = await import('../../hp-sim-3d/app/hangprinter_stepper_motor.js');
  const { EncoderComponent } = await import('../../src/js/cable_joints_3d/ecs.js');

  let scene = fs.readFileSync(new URL('../../public/usd_scenes/hp3.usda', import.meta.url), 'utf8');
  // Use exaggerated flattening + strained storage on a layered HP3 spool so geom_stored clearly diverges from stored.
  scene = scene.replace(/(^\s*custom double cablePath:stiffnessPerUnitLength\s*=\s*[-+\d.eE]+)\s*$/gm,
    '$1\n            custom double cablePath:spoolRadialFlattening = 0.00001\n            custom bool cablePath:strainedSpoolStorage = true\n            custom double cablePath:initialStorageTension = 50');

  const instance = createHeadlessWorld(scene, { lineLayeringEnabled: true, closedLoopMotorsEnabled: true });
  const { world, dt } = instance;
  const backend = world.getResource('cableSolverBackend');
  try {
    const pathId = world.query([CablePathComponent])[0];
    const path = world.getComponent(pathId, CablePathComponent);
    const firstJoint = world.getComponent(path.jointEntities[0], CableJointComponent);
    const spoolId = firstJoint.entityA;
    const motor = world.getComponent(spoolId, StepperMotorComponent);
    const encoder = world.getComponent(spoolId, EncoderComponent);
    // Keep other motors gently slackened and give the tested motor enough torque to track
    // commanded angles cleanly while maintaining ~60-150 N tension on the layered spool.
    for (const mId of world.query([StepperMotorComponent])) {
      const m = world.getComponent(mId, StepperMotorComponent);
      if (mId === spoolId) {
        m.holdingTorque = 25.0;
      } else {
        m.torqueMode = true;
        m.targetTorque = -0.15;
      }
    }

    // Wind ~1.5 revolutions in the true winding direction (negative angle on cw=true spool)
    // against tension to build strained coils and clearly separate geom_stored from stored.
    for (let i = 0; i < 80; i++) {
      motor.commandedAngle -= 0.12;
      world.update(dt);
    }
    const geom0 = cableGeometricStoredLength(world, path, 0);
    const stored0 = path.stored[0];
    assert(geom0 > stored0 + 1e-4, `expected geom_stored (${geom0}) > stored (${stored0}) after strained winding`);

    // Now test both winding (-0.4 rad) and unwinding (+0.6 rad) predictions against actual solver execution.
    for (const deltaAngle of [-0.4, 0.6]) {
      for (let i = 0; i < 40; i++) world.update(dt);
      const startStored = path.stored[0];
      const startAngle = encoder.angle - (motor.missedStepEncoderOffset || 0);
      const predictedStored = cableStoredLengthAfterRotation(world, path, 0, spoolId, deltaAngle);
      const targetBefore = motor.commandedAngle;
      motor.commandedAngle = targetBefore + deltaAngle;
      const predictedTargetDelta = cableTargetLengthDelta(world, path);

      // Step until closed-loop motor settles at the new commanded angle.
      for (let i = 0; i < 200; i++) world.update(dt);
      const actualAngleDelta = (encoder.angle - (motor.missedStepEncoderOffset || 0)) - startAngle;
      const actualStoredDelta = path.stored[0] - startStored;
      const predictedStoredDelta = predictedStored - startStored;
      assert(Math.abs(actualAngleDelta - deltaAngle) < 0.02,
        `motor did not reach target angle delta ${deltaAngle} (got ${actualAngleDelta})`);
      // Predicted material transfer matches the solver's actual stored change tightly.
      assert(Math.abs(actualStoredDelta - predictedStoredDelta) < Math.max(2e-4, 0.02 * Math.abs(actualStoredDelta)),
        `deltaAngle=${deltaAngle}: predicted stored delta ${predictedStoredDelta} vs actual ${actualStoredDelta}`);
      // Flight recorder cableTargetLengthDelta sign & magnitude match -actualStoredDelta.
      assert(Math.abs(predictedTargetDelta + actualStoredDelta) < Math.max(3e-4, 0.03 * Math.abs(actualStoredDelta)),
        `deltaAngle=${deltaAngle}: cableTargetLengthDelta ${predictedTargetDelta} vs -actual ${-actualStoredDelta}`);
    }
  } finally {
    backend.dispose();
  }
});

test('exportCheckpoint/importCheckpoint round-trip across a fresh Node process matches uninterrupted run', async () => {
  const { execFileSync } = await import('node:child_process');
  const os = await import('node:os');
  const pathMod = await import('node:path');
  const { CablePathComponent, CableJointComponent } = await import('../../src/js/cable_joints_3d/cable_joints_core.js');
  const { StepperMotorComponent } = await import('../../hp-sim-3d/app/hangprinter_stepper_motor.js');
  const { EncoderComponent, RigidBodyComponent } = await import('../../src/js/cable_joints_3d/ecs.js');

  let scene = fs.readFileSync(new URL('../../public/usd_scenes/hp3.usda', import.meta.url), 'utf8');
  scene = scene.replace(/(^\s*custom double cablePath:stiffnessPerUnitLength\s*=\s*[-+\d.eE]+)\s*$/gm,
    '$1\n            custom double cablePath:spoolRadialFlattening = 0.000002\n            custom bool cablePath:strainedSpoolStorage = true\n            custom double cablePath:initialStorageTension = 20');

  const tmpDir = fs.mkdtempSync(pathMod.join(os.tmpdir(), 'hp-sim5-ckpt-'));
  const ckptPath = pathMod.join(tmpDir, 'checkpoint.json');
  const scenePath = pathMod.join(tmpDir, 'scene.usda');
  fs.writeFileSync(scenePath, scene, 'utf8');

  const instance = createHeadlessWorld(scene);
  const { world, dt } = instance;
  const backend = world.getResource('cableSolverBackend');
  try {
    const motors = world.query([StepperMotorComponent]).map(id => world.getComponent(id, StepperMotorComponent));
    // Phase 1: Wind under 3 distinct tensions to build multi-entry LIFO stacks.
    for (const torque of [0.15, 0.35, 0.22]) {
      for (const m of motors) { m.torqueMode = true; m.targetTorque = torque; }
      for (let i = 0; i < 40; i++) world.update(dt);
    }

    // Export full resumable checkpoint while running (no disposal).
    const ckpt = backend.exportCheckpoint();
    assert.equal(ckpt.formatVersion, 4);
    const legacy = { ...ckpt, formatVersion: 3, spoolStates: ckpt.spoolStates.map(state => [2, ...state.slice(1, -1)]) };
    backend.importCheckpoint(legacy);
    assert.deepEqual(backend.exportCheckpoint(), ckpt);
    assert.throws(() => backend.importCheckpoint({ ...ckpt, formatVersion: 5, regions: [] }),
      /Invalid physics checkpoint format/);
    assert.deepEqual(backend.exportCheckpoint(), ckpt);
    fs.writeFileSync(ckptPath, JSON.stringify(ckpt), 'utf8');

    // Verify corrupt spool state fails loudly rather than silently resetting.
    assert.throws(() => backend.importCheckpoint({ ...ckpt, spoolStates: ckpt.spoolStates.map(() => [999, 0]) }),
      /Failed to import spool state/);

    // Phase 2 (parent uninterrupted): unwind at a different tension.
    for (const m of motors) { m.targetTorque = -0.12; }
    for (let i = 0; i < 90; i++) world.update(dt);

    const readSummary = (w, eng) => {
      const mIds = w.query([StepperMotorComponent]);
      const pIds = w.query([CablePathComponent]);
      const jIds = w.query([CableJointComponent]);
      const bodyId = w.query([RigidBodyComponent])[0];
      const pos = w.getComponent(bodyId, PositionComponent).pos;
      return {
        motorAngles: mIds.map(id => w.getComponent(id, EncoderComponent).angle),
        geomStored: pIds.map(id => eng.spoolGeomStored(w.getComponent(id, CablePathComponent), 0)),
        spoolStates: pIds.map((_, idx) => Array.from(eng.transport.exportSpoolState(idx))),
        restLengths: jIds.map(id => w.getComponent(id, CableJointComponent).restLength),
        forces: jIds.map(id => w.getComponent(id, CableJointComponent).constraintForceMagnitude),
        effectorPos: [pos.x, pos.y, pos.z],
      };
    };
    const uninterrupted = readSummary(world, backend);

    // Restore in a completely fresh Node process and run identical Phase 2 unwinding.
    const childScript = `
      import fs from 'node:fs';
      import { createHeadlessWorld } from './hp-sim-3d/app/headlessWorld.js';
      import { CablePathComponent, CableJointComponent } from './src/js/cable_joints_3d/cable_joints_core.js';
      import { StepperMotorComponent } from './hp-sim-3d/app/hangprinter_stepper_motor.js';
      import { EncoderComponent, PositionComponent, RigidBodyComponent } from './src/js/cable_joints_3d/ecs.js';
      const scene = fs.readFileSync(${JSON.stringify(scenePath)}, 'utf8');
      const ckpt = JSON.parse(fs.readFileSync(${JSON.stringify(ckptPath)}, 'utf8'));
      const { world, dt } = createHeadlessWorld(scene);
      const eng = world.getResource('cableSolverBackend');
      world.update(0);
      eng.importCheckpoint(ckpt);
      for (const id of world.query([StepperMotorComponent])) {
        const m = world.getComponent(id, StepperMotorComponent);
        m.torqueMode = true;
        m.targetTorque = -0.12;
      }
      for (let i = 0; i < 90; i++) world.update(dt);
      const mIds = world.query([StepperMotorComponent]);
      const pIds = world.query([CablePathComponent]);
      const jIds = world.query([CableJointComponent]);
      const bodyId = world.query([RigidBodyComponent])[0];
      const pos = world.getComponent(bodyId, PositionComponent).pos;
      process.stdout.write(JSON.stringify({
        motorAngles: mIds.map(id => world.getComponent(id, EncoderComponent).angle),
        geomStored: pIds.map(id => eng.spoolGeomStored(world.getComponent(id, CablePathComponent), 0)),
        spoolStates: pIds.map((_, idx) => Array.from(eng.transport.exportSpoolState(idx))),
        restLengths: jIds.map(id => world.getComponent(id, CableJointComponent).restLength),
        forces: jIds.map(id => world.getComponent(id, CableJointComponent).constraintForceMagnitude),
        effectorPos: [pos.x, pos.y, pos.z],
      }));
      eng.dispose();
    `;
    const childOut = execFileSync(process.execPath, ['--input-type=module', '-e', childScript], {
      cwd: new URL('../../', import.meta.url),
      encoding: 'utf8',
    });
    const restored = JSON.parse(childOut);

    const assertCloseArr = (label, a, b, tol = 1e-11) => {
      assert.equal(a.length, b.length, `${label} length mismatch`);
      for (let i = 0; i < a.length; i++) {
        assert(Math.abs(a[i] - b[i]) <= tol, `${label}[${i}] mismatch: ${a[i]} vs ${b[i]}`);
      }
    };
    assertCloseArr('motorAngles', uninterrupted.motorAngles, restored.motorAngles);
    assertCloseArr('geomStored', uninterrupted.geomStored, restored.geomStored);
    assertCloseArr('restLengths', uninterrupted.restLengths, restored.restLengths);
    assertCloseArr('forces', uninterrupted.forces, restored.forces, 1e-9);
    assertCloseArr('effectorPos', uninterrupted.effectorPos, restored.effectorPos);
    assert.equal(uninterrupted.spoolStates.length, restored.spoolStates.length);
    for (let i = 0; i < uninterrupted.spoolStates.length; i++) {
      assertCloseArr(`spoolStates[${i}]`, uninterrupted.spoolStates[i], restored.spoolStates[i]);
    }
  } finally {
    backend.dispose();
    fs.rmSync(tmpDir, { recursive: true, force: true });
  }
});

test('preloaded hybrid drums retain their cable and tension on the first stationary step', async () => {
  const { CablePathComponent } = await import('../../src/js/cable_joints_3d/cable_joints_core.js');
  const scene = fs.readFileSync(new URL('../../public/usd_scenes/copacabana.usda', import.meta.url), 'utf8');
  const { world, dt } = createHeadlessWorld(scene, { lineLayeringEnabled: false, closedLoopMotorsEnabled: true });
  try {
    const paths = world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent));
    const stored = paths.map(path => path.stored[0]);
    const homeSpanLoads = [90.51, 84.99, 90.51, 84.15, 40.16, 34.93, 35.64, 30.83];
    assert.equal(paths.length, homeSpanLoads.length);
    world.update(dt);
    paths.forEach((path, i) => {
      assert.equal(path.spoolRadialFlattening, 0.299e-6 * 0.05018 / 0.049);
      assert.ok(path.initialStorageTension > 0);
      assert.ok(Math.abs(path.stored[0] - stored[i]) < 1e-6);
      const span = world.getComponent(path.jointEntities.at(-1), CableJointComponent);
      assert.ok(Math.abs(span.constraintForceMagnitude - homeSpanLoads[i]) < 1);
    });
  } finally {
    world.getResource('cableSolverBackend').dispose();
  }
});

test('COPacabana swivel pulleys start on the home exit tangents and follow the platform', async () => {
  const { CablePathComponent, SwivelPulleyComponent } = await import('../../src/js/cable_joints_3d/cable_joints_core.js');
  const { RadiusComponent, SceneEntityInfoComponent } = await import('../../src/js/cable_joints_3d/ecs.js');
  const scene = fs.readFileSync(new URL('../../public/usd_scenes/copacabana.usda', import.meta.url), 'utf8');
  const { world, dt } = createHeadlessWorld(scene, { lineLayeringEnabled: false, closedLoopMotorsEnabled: true });
  // COPacabana.xml pulley exit tangents with the platform at PlaneA P0.
  const home = {
    A: [-2.45564020, 1.92160407, 2.11040222], B: [2.43938998, 1.90616065, 2.12297120],
    C: [2.43680577, -1.93762581, 2.10208379], D: [-2.46148631, -1.92695656, 2.11108697],
    I: [-2.32170727, 1.57024540, -0.88446145], J: [2.33778332, 1.57410907, -0.80826155],
    L: [2.33144089, -1.57358523, -0.88433828], O: [-2.40803774, -1.57307330, -0.80667932],
  };
  // Exact swivel-pulley exit tangent (WireX/IPAnema) for a line leaving towards `b`.
  const exitTangent = ({ entry, axis }, r, b) => {
    const v = b.clone().subtract(entry), z = v.dot(axis);
    const radial = v.clone().subtract(axis, z), rho = radial.length();
    const theta = Math.atan2(z, rho - r) + Math.acos(r / Math.hypot(rho - r, z));
    return entry.clone().add(radial, r * (1 + Math.cos(theta)) / rho).add(axis, r * Math.sin(theta));
  };
  try {
    const paths = world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent));
    const material = path => path.stored.reduce((sum, s) => sum + s, 0)
      + path.jointEntities.reduce((sum, id) => sum + world.getComponent(id, CableJointComponent).restLength, 0);
    const before = paths.map(material);
    const check = tolerance => paths.forEach(path => {
      const span = world.getComponent(path.jointEntities[1], CableJointComponent);
      const swivel = world.getComponent(span.entityA, SwivelPulleyComponent);
      const r = world.getComponent(span.entityA, RadiusComponent).radius;
      const b = world.getComponent(span.entityB, PositionComponent).pos;
      assert.ok(span.attachmentPointA_world.distanceTo(exitTangent(swivel, r, b)) < tolerance);
      assert.ok(path.stored[1] > 0 && path.stored[1] < Math.PI * r);
    });
    paths.forEach(path => {
      const axis = world.getComponent(path.jointEntities[1], SceneEntityInfoComponent).name[5];
      const [x, y, z] = home[axis];
      // copacabana.usda is lifted 150 mm above the bed relative to PlaneA P0.
      assert.ok(world.getComponent(path.jointEntities[1], CableJointComponent).attachmentPointA_world
        .distanceTo({ x, y, z: z + .15 }) < 1e-7, axis);
    });
    check(1e-9);
    for (let step = 0; step < 300; step++) world.update(dt);
    check(1e-5);
    paths.forEach((path, i) => assert.ok(Math.abs(material(path) - before[i]) < 1e-9));
  } finally {
    world.getResource('cableSolverBackend').dispose();
  }
});
