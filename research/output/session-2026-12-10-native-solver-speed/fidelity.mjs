// Run from any checkout with Node 22.12+.
// capture /path/to/physics.node trace.json [--root DIR] [--case stress|capstan|hp5r|all] [--iterations N]
// compare baseline.json candidate.json [summary.json]
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import { parseArgs } from 'node:util';

const sha = bytes => createHash('sha256').update(bytes).digest('hex');
const read = file => JSON.parse(fs.readFileSync(file, 'utf8'));
const write = (file, value) => fs.writeFileSync(file, JSON.stringify(value, (key, v) => {
  if (typeof v === 'number' && !Number.isFinite(v)) throw new Error('Nonfinite output at ' + key);
  return v;
}) + '\n');

function sample(trace, step, label, channels) {
  trace.frames.push({ step, label, channels });
}

// Mirrors src/wasm/cable_solver/tests/common/mod.rs and cable_physics.rs.
// Construct the same 3-entity, 2-segment pinhole directly at the Node addon boundary.
const G = 9.81, E = 160, H = 9, L = 5, J = 16;
function massRecord(id, pos, mass, mu) {
  const e = new Float64Array(E);
  e.set(pos); e.set(pos, 7); e.set(pos, 90);
  for (const i of [6, 13, 20, 24, 82, 89, 96, 100, 103]) e[i] = 1;
  e[50] = -1; e[51] = 1; e[53] = 1;
  for (const i of [104, 106, 115, 116, 117, 118, 119, 120, 127]) e[i] = NaN;
  e[128] = id; e[75] = mass ? 1 | 4 | 128 | 256 : 256;
  e[124] = mass; e[105] = mu;
  return e;
}

function twoMass(addon, { name, masses, pos, rest, ea, mu, dt, steps, iterations, family }) {
  const entities = new Float64Array(3 * E);
  const coords = [[0, 0, 0], ...pos];
  coords.forEach((v, i) => entities.set(massRecord(i, v, i ? masses[i - 1] : 0, i ? 0 : mu), i * E));
  const links = [[0, 1, 0, NaN, 0], [2, 1, 0, NaN, 0], [0, 1, 0, NaN, 0]];
  const cable = new Float64Array(H + 3 * L + 2 * J);
  cable.set([2, 1000, ea, 1 / ea, 0, iterations, 0, rest[0] + rest[1], 0]);
  links.forEach((l, i) => cable.set(l, H + i * L));
  const segment = index => H + 3 * L + index * J;
  for (const [i, a, b] of [[0, 1, 0], [1, 0, 2]]) {
    cable.set([2000 + i, a, b, rest[i], ...coords[a], ...coords[b]], segment(i));
  }
  const host = addon.create(entities, Float64Array.of(cable.length, ...cable), 1);
  try {
    const options = host.options();
    options[1] = -G; options[4] = 1; options[5] = 1; options[9] = -1;
    options[12] = 1; options[13] = 1;
    const e = host.entities(), line = host.path(0);
    const trace = { name, setup: { masses, pos, rest, ea, mu, dt, steps, substeps: 1 }, iterations, frames: [], checks: {} };
    const vec = (id, offset) => Array.from(e.subarray(id * E + offset, id * E + offset + 3));
    const readEnergy = () => masses.reduce((sum, m, k) => {
      const o = (k + 1) * E;
      return sum + m * (G * e[o + 1] + 0.5 * (e[o + 69] ** 2 + e[o + 70] ** 2 + e[o + 71] ** 2));
    }, 0);
    const energy0 = readEnergy();
    let maxGain = 0, velocityAt200;
    for (let step = 0; step <= steps; step++) {
      if (step) host.step(dt);
      const energy = readEnergy();
      if (!Number.isFinite(energy)) throw new Error(name + ' nonfinite energy at ' + step);
      maxGain = Math.max(maxGain, energy - energy0);
      if (step === 200) velocityAt200 = e[E + 70];
      if (step > 6 && step % 10 !== 0 && step !== steps) continue;
      const channels = {
        massPosition_m: [...vec(1, 0), ...vec(2, 0)], massVelocity_m_s: [...vec(1, 69), ...vec(2, 69)],
        spanTension_N: [line[segment(0) + 11], line[segment(1) + 11]],
        spanRest_m: [line[segment(0) + 3], line[segment(1) + 3]],
        kineticPlusGravity_J: [energy],
      };
      sample(trace, step, 'two-mass', channels);
    }
    if (family === 'stress') {
      const gain = maxGain / ((masses[0] + masses[1]) * G * 1.0);
      trace.checks.maxPositiveEnergyGainInWeightMetres = { value: gain, limit: 1e-6, passed: gain < 1e-6 };
    } else {
      const ratio = Math.exp(mu * Math.PI);
      const expected = Math.max(0, G * (masses[0] - masses[1] * ratio) / (masses[0] + masses[1] * ratio));
      const accel = -(e[E + 70] - velocityAt200) / ((steps - 200) * dt);
      const error = Math.abs(accel - expected);
      trace.checks.acceleration_m_s2 = { value: accel, expected, limit: 0.01 * G, passed: error < 0.01 * G };
      const measuredRatio = line[segment(0) + 11] / line[segment(1) + 11];
      trace.checks.finalTensionRatio = { value: measuredRatio, limit: ratio * (1 + 1e-6), passed: measuredRatio <= ratio * (1 + 1e-6) };
    }
    return trace;
  } finally { host.dispose(); }
}

function synthetic(addon, which, override) {
  const tests = [];
  if (which === 'all' || which === 'stress') {
    for (const [m1, m2, ea, slack] of [[1e3, .001, 1e6, 0], [.001, 1e3, 1e9, 0], [1, 1, 1e9, .05], [5, .01, 2e4, .2], [.01, .01, 1e8, .3]]) {
      tests.push(twoMass(addon, {
        name: 'stress-' + [m1, m2, ea, slack].join('_'), masses: [m1, m2],
        pos: [[-.3, -.8, 0], [.4, -.6, 0]], rest: [Math.sqrt(.3 ** 2 + .8 ** 2) + slack, Math.sqrt(.4 ** 2 + .6 ** 2)],
        ea, mu: 0, dt: .001, steps: 4000, iterations: override ?? 2, family: 'stress',
      }));
    }
  }
  if (which === 'all' || which === 'capstan') {
    const mu = .3;
    for (const [regime, factor] of [['hold', 1 - 1e-6], ['slip', 1.05]]) {
      tests.push(twoMass(addon, { name: 'capstan-' + regime,
        masses: [Math.exp(mu * Math.PI) * factor, 1], pos: [[-1e-9, -1, 0], [1e-9, -1, 0]], rest: [1, 1],
        ea: 1e6, mu, dt: .0005, steps: 600, iterations: override ?? 4, family: 'capstan',
      }));
    }
  }
  return tests;
}

// Real reeving and torque schedule from tests/benchmark/hp5_sheave_friction.test.mjs.
// Use its rise=1300, four-substep variant. Outer clocks and commands are identical across captures.
async function hp5(root, artifact, iterations) {
  const load = rel => import(pathToFileURL(path.resolve(root, rel)));
  const { createHeadlessWorld } = await load('hp-sim-3d/app/headlessWorld.js');
  const { NativePhysicsEngine } = await load('src/js/cable_joints_3d/native_physics_engine.js');
  const ecs = await load('src/js/cable_joints_3d/ecs.js');
  const { CablePathComponent, CableJointComponent } = await load('src/js/cable_joints_3d/cable_joints_core.js');
  const { sampleForceObservation } = await load('hp-sim-3d/app/forceObservation.js');
  const source = fs.readFileSync(path.join(root, 'public/usd_scenes/hp5_pulley_reduced.usda'), 'utf8');
  const worn = source.replace(/^(\s*def \w+ "Wheel[^"]*"[\s\S]*?\n)(\s*)(double radius\s*=.*\n)/gm,
    (_, head, indent, radius) => head + indent + radius + indent + 'custom double bearing:frictionTorque = 0.002\n');
  assert.equal(worn.match(/bearing:frictionTorque/g)?.length, 32);
  const backend = new NativePhysicsEngine({ addonPath: artifact });
  try {
    const { world, remote, dt } = createHeadlessWorld(worn, { physicsSubsteps: 4, solverIterations: iterations, cableSolverBackend: backend });
    const trace = { name: 'hp5r-worn', setup: { sceneSha256: sha(worn), substeps: 4, dt, steps: 2650 },
      iterations: world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent).solverIterations),
      frames: [], checks: {} };
    const body = world.query([ecs.RigidBodyComponent])[0];
    const axes = ['A', 'B', 'C', 'D', 'I'];
    const phases = [['settle', 600, -.3, -.25], ['rise', 1300, -.3, -.45], ['hold', 500, -.3, -.3], ['descend', 250, -.9, -.05]];
    const p = () => world.getComponent(body, ecs.PositionComponent).pos;
    let step = 0;
    for (const [label, count, low, high] of phases) {
      remote.commands = axes.map(axis => ({ type: 'SetTorqueMode', axis, torqueNm: axis === 'I' ? high : low }));
      let windowStart;
      const speedWindow = label === 'descend' ? 50 : label === 'hold' ? 250 : 100;
      for (let i = 1; i <= count; i++) {
        world.update(dt); step++;
        if (i === count - speedWindow) windowStart = p().z;
        if (i > 8 && i % 10 !== 0 && i !== count) continue;
        const truth = sampleForceObservation(world, remote.axisToEntity, axes, { step, time: step * dt, source: 'simulation' });
        assert(truth && truth.motors.length >= axes.length, 'incomplete force observation');
        const q = world.getComponent(body, ecs.OrientationComponent).quaternion;
        const vel = world.getComponent(body, ecs.VelocityComponent).vel;
        const omega = world.getComponent(body, ecs.AngularVelocityComponent).omega;
        const channels = { effectorPosition_mm: [p().x * 1e3, p().y * 1e3, p().z * 1e3],
          effectorQuaternion_xyzw: [q.x, q.y, q.z, q.w], effectorVelocity_m_s: [vel.x, vel.y, vel.z],
          effectorAngularVelocity_rad_s: [omega.x, omega.y, omega.z],
          shaftEncoder_rad: [], torqueMode: [], commandedTorque_Nm: [], realizedDriveTorque_Nm: [], cableLoadTorque_Nm: [],
          strandTension_N: [], drumStoredRest_m: [], distalPullUnit_xyz: [], jointForceWorld_N: [],
          };
        const layout = [];
        for (const motor of truth.motors) {
          const encoder = world.getComponent(motor.entity, ecs.EncoderComponent);
          assert(encoder, 'missing encoder on axis ' + motor.axis);
          layout.push([motor.axis, motor.entity, motor.strands.map(s => [s.path, s.segment, s.proximal, s.distal])]);
          channels.shaftEncoder_rad.push(encoder.angle);
          const torqueMode = motor.commanded_torque_nm !== null;
          channels.torqueMode.push(Number(torqueMode));
          // The remote system consumes one axis command per tick. Position-mode motors have no
          // target torque, and the torque-mode cable-load map omits them. Keep these slots null.
          channels.commandedTorque_Nm.push(motor.commanded_torque_nm);
          channels.realizedDriveTorque_Nm.push(motor.realized_motor_torque_nm);
          // Rust load() emits a torque map entry only for a nonzero reaction on a torque-mode motor.
          channels.cableLoadTorque_Nm.push(torqueMode ? world.getResource('torqueModeCableLoadTorques').get(motor.entity) ?? 0 : null);
          for (const s of motor.strands) {
            channels.strandTension_N.push(s.tension_n);
            if (s.proximal) channels.drumStoredRest_m.push(s.drum_stored_rest_m);
            if (s.distal) channels.distalPullUnit_xyz.push(...s.pull_unit_xyz);
            const force = world.getComponent(s.segment, CableJointComponent).constraintForce;
            channels.jointForceWorld_N.push(force.x, force.y, force.z);
          }
        }
        if (!trace.layout) trace.layout = layout;
        else assert.deepEqual(layout, trace.layout, 'force observation station identity changed');
        sample(trace, step, label, channels);
      }
      // Compare at the exact end of the published motion window.
      if (label !== 'settle') {
        const delta = .002 / (.0065 + .001);
        let maxDropError = 0;
        for (const id of world.query([CablePathComponent])) {
          const ids = world.getComponent(id, CablePathComponent).jointEntities;
          const top = ids.length === 5;
          assert(top || ids.length === 6);
          const wheelsPassed = top ? [0, 1, 2, 3, 4] : [0, 0, 0, 1, 2, 2];
          const tension = ids.map(j => world.getComponent(j, CableJointComponent).constraintForceMagnitude);
          const sign = (label === 'rise' ? 1 : -1) * (top ? 1 : -1);
          for (let j = 1; j < ids.length; j++) {
            if (wheelsPassed[j] === wheelsPassed[j - 1]) continue;
            const drop = (tension[j - 1] - tension[j]) / delta;
            const error = label === 'hold' ? Math.max(0, Math.abs(drop) - 1) : Math.abs(drop - sign);
            maxDropError = Math.max(maxDropError, error);
          }
        }
        const limit = label === 'hold' ? .01 : .03;
        trace.checks[label + 'MaxWheelDropErrorInBands'] = { value: maxDropError, limit, passed: maxDropError <= limit };
      }
      const speed = (p().z - windowStart) / (speedWindow * dt);
      const bounds = { settle: [-.0001, .0001], rise: [.01, .06], hold: [-1e-5 / (speedWindow * dt), 1e-5 / (speedWindow * dt)], descend: [-.2, -.02] }[label];
      trace.checks[label + 'TerminalVerticalSpeed_m_s'] = { value: speed, bounds, passed: speed > bounds[0] && speed < bounds[1] };
    }
    return trace;
  } finally { backend.dispose(); }
}

function compare(base, candidate) {
  assert.equal(base.schema, 1); assert.equal(candidate.schema, 1);
  assert.equal(base.scriptSha256, candidate.scriptSha256, 'capture harness changed');
  assert.deepEqual(base.traces.map(t => t.name), candidate.traces.map(t => t.name));
  const result = { baseline: base.artifactSha256, candidate: candidate.artifactSha256, sampledValues: 0,
    changedValues: 0, allBaselinePhysicsChecksPassed: true, allCandidatePhysicsChecksPassed: true, cases: {} };
  for (const [k, a] of base.traces.entries()) {
    const b = candidate.traces[k];
    assert.deepEqual(a.setup, b.setup);
    assert.deepEqual(a.layout, b.layout);
    assert.equal(a.frames.length, b.frames.length);
    const channels = {};
    for (const [j, x] of a.frames.entries()) {
      const y = b.frames[j];
      assert.deepEqual([x.step, x.label, Object.keys(x.channels)], [y.step, y.label, Object.keys(y.channels)]);
      for (const [channel, original] of Object.entries(x.channels)) {
        const variant = y.channels[channel];
        assert.equal(original.length, variant.length);
        const s = channels[channel] ??= { count: 0, changed: 0, maxAbs: 0, sumSquared: 0 };
        original.forEach((v, index) => {
          if (v === null || variant[index] === null) {
            assert.equal(variant[index], v, 'torque observation availability changed at ' + channel + ' tick ' + x.step + ' index ' + index);
            s.unavailable = (s.unavailable ?? 0) + 1;
            return;
          }
          assert(Number.isFinite(v) && Number.isFinite(variant[index]), 'invalid ' + channel);
          const error = Math.abs(v - variant[index]);
          if (error > 0) {
            s.changed++;
            s.firstDifference ??= { step: x.step, phase: x.label, index };
            if (error > s.maxAbs) {
              s.maxAbs = error;
              s.worst = { step: x.step, phase: x.label, index, baseline: v, candidate: variant[index] };
            }
          }
          s.count++;
          s.sumSquared += error * error;
        });
      }
    }
    for (const s of Object.values(channels)) {
      s.rms = Math.sqrt(s.sumSquared / s.count); delete s.sumSquared;
      result.sampledValues += s.count; result.changedValues += s.changed;
    }
    result.allBaselinePhysicsChecksPassed &&= Object.values(a.checks).every(c => c.passed);
    result.allCandidatePhysicsChecksPassed &&= Object.values(b.checks).every(c => c.passed);
    result.cases[a.name] = { frames: a.frames.length, baselineIterations: a.iterations, candidateIterations: b.iterations,
      baselineChecks: a.checks, candidateChecks: b.checks, channels };
  }
  return result;
}

const [mode, first, second, ...extra] = process.argv.slice(2);
if (mode === 'compare' && first && second && extra.length <= 1) {
  const result = compare(read(first), read(second));
  if (extra[0]) write(extra[0], result);
  else console.log(JSON.stringify(result, null, 2));
} else if (mode === 'capture' && first && second) {
  const { values } = parseArgs({ args: extra, options: { root: { type: 'string', default: process.cwd() },
    case: { type: 'string', default: 'all' }, iterations: { type: 'string' } } });
  assert(['stress', 'capstan', 'hp5r', 'all'].includes(values.case), 'unknown case');
  const override = values.iterations === undefined ? undefined : Number(values.iterations);
  assert(override === undefined || (Number.isInteger(override) && override >= 1 && override <= 64), 'iterations must be 1..64');
  const artifact = fs.realpathSync(first);
  const addon = createRequire(import.meta.url)(artifact);
  const traces = synthetic(addon, values.case, override);
  if (['all', 'hp5r'].includes(values.case)) traces.push(await hp5(values.root, artifact, override));
  write(second, { schema: 1, node: process.version, scriptSha256: sha(fs.readFileSync(new URL(import.meta.url))),
    artifactSha256: sha(fs.readFileSync(artifact)), traces });
} else {
  throw new Error('Expected capture ARTIFACT TRACE [--case stress|capstan|hp5r|all] [--iterations N] [--root DIR] or compare BASE CANDIDATE [SUMMARY]');
}
