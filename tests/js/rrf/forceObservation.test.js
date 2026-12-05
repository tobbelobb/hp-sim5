import fs from 'node:fs';
import Vector3 from '../../../src/js/cable_joints_3d/vector3.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { sampleForceObservation } from '../../../hp-sim-3d/app/forceObservation.js';
import * as ecs from '../../../src/js/cable_joints_3d/ecs.js';
import { WasmPhysicsEngine } from '../../../src/js/cable_joints_3d/wasm_physics_engine.js';
import { SpoolStateComponent } from '../../../hp-sim-3d/app/hangprinter_spools.js';
import { StepperMotorComponent } from '../../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { createExternalCommandController } from '../../../hp-sim-3d/app/externalCommandSocket.js';
import { totalDirectionForceN } from '../../../integrations/shared/forceObservation.js';
import { RrfHttpBridge } from '../../../integrations/rrf/rrfHttpBridge.js';
import { sampleEncoderNoise } from '../../../autocal/control/primitives/encoder_noise.mjs';
import cases from '../../fixtures/kinematics/force_observation.json';

const wasm = new WebAssembly.Module(fs.readFileSync('public/wasm/cable_solver.wasm'));

test.each(cases.motor_cases)('shaft readback at $speed_rad_s rad/s reaches collection', async row => {
  const world = new ecs.World();
  const id = world.createEntity();
  const motor = new StepperMotorComponent(0, 0, cases.holding_nm, 50, 0, cases.max_speed_rad_s);
  const encoder = new ecs.EncoderComponent();
  for (const component of [motor, encoder, new SpoolStateComponent('A'), new ecs.PositionComponent(),
    new ecs.OrientationComponent(), new ecs.AngularVelocityComponent(0, 0, row.speed_rad_s),
    new ecs.MomentOfInertiaComponent(.001)]) world.addComponent(id, component);
  const engine = new WasmPhysicsEngine(wasm);
  const dt = .002;
  const remote = { axisToEntity: { A: [id] } };
  const controller = createExternalCommandController({ world,
    commands: { getRemoteSystem: () => remote } });
  const bridge = new RrfHttpBridge({
    fetchImpl: async (_, { body }) => ({ ok: true, text: async () => body.startsWith('M569.4')
      ? 'ok\n---MOTION---\nT,40.0,-0.2\n' : 'ok' }),
    remoteSpoolSystem: { addCommand: command => {
      expect(command.type).toBe('SetTorqueMode');
      motor.torqueMode = true;
      motor.targetTorque = command.torqueNm;
    } },
    encoderResolver: async ({ axes }) => (await controller.handlePayload({
      type: 'encoder_request', requestId: 1, axes,
    }))[0],
  });
  try {
    await bridge.sendGCode('M569.4 P40.0 T10');
    engine.stepPhysics(world, dt);
    world.setResource('researchClock', { generation: 1, step: 1, time: dt, source: 'fixture' });
    const sample = await sampleEncoderNoise(line => bridge.sendGCode(line), ['40.0'],
      { sampleCount: 1, sleepFn: async () => {} });
    expect(sample.forceObservation).toMatchObject({ time_ms: 2, generation: 1, source: 'simulator',
      encoder_channels: [{ axis: 'A', driver: '40.0' }] });
    const [reading] = sample.forceObservation.motors;
    expect(reading.commanded_torque_nm).toBe(cases.command_nm);
    expect(reading.realized_motor_torque_nm).toBeCloseTo(row.realized_nm, 12);
  } finally { engine.dispose(); }
});

test('direction force includes each distal carrying leg exactly once', () => {
  const { distal_legs, direction, total_direction_force_n } = cases.reeved;
  expect(totalDirectionForceN(distal_legs, direction)).toBeCloseTo(total_direction_force_n, 12);
  expect(totalDirectionForceN([], direction)).toBeNull();
});

test('identify the drum and both carrying legs of a moving pulley on a reversed path', () => {
  const world = new ecs.World();
  const drum = world.createEntity();
  const guide = world.createEntity();
  const mover = world.createEntity();
  const anchor = world.createEntity();
  world.addComponent(drum, new StepperMotorComponent());
  const extruder = new ExtruderComponent();
  extruder.centerSources.fixture = [mover];
  world.addComponent(world.createEntity(), extruder);
  const positions = new Map([[mover, new Vector3()], [anchor, new Vector3(.6, .8, 0)],
    [guide, new Vector3(-.6, .8, 0)], [drum, new Vector3(-1, .8, 0)]]);
  const { distal_legs, proximal_n, direction, total_direction_force_n } = cases.reeved;
  const segments = [[anchor, mover, distal_legs[0].tension_n], [mover, guide, distal_legs[1].tension_n],
    [guide, drum, proximal_n]].map(([a, b, force]) => {
    const id = world.createEntity();
    const joint = new CableJointComponent(a, b, 1, positions.get(a), positions.get(b));
    joint.constraintForceMagnitude = force;
    world.addComponent(id, joint);
    return id;
  });
  const path = new CablePathComponent(world);
  path.jointEntities = segments;
  world.addComponent(world.createEntity(), path);
  const clock = { generation: 1, step: 1, time: .002 };
  const read = () => sampleForceObservation(world, { A: [drum] }, ['A'], clock);
  const [motor] = read().motors;
  expect(motor.commanded_torque_nm).toBeNull();
  expect(motor.strands.filter(s => s.proximal)).toMatchObject([{ segment: segments[2], tension_n: proximal_n }]);
  expect(totalDirectionForceN(motor.strands.filter(s => s.distal), direction)).toBeCloseTo(total_direction_force_n, 12);
  world.setResource('kinematicMotors', true);
  expect(read()).toBeUndefined();
});
