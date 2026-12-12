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

test.each(cases.motor_cases)('shaft readback at $speed_rad_s rad/s reaches research transport only', async row => {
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
      ? 'ok\n---MOTION---\nD,40.0,1,0\nT,40.0,-0.2\n' : 'ok\n---MOTION---\nD,40.0,1,0\n' }),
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
    let response;
    const sample = await sampleEncoderNoise(async line => {
      response = await bridge.sendGCode(line);
      return response;
    }, ['40.0'], { sampleCount: 1, sleepFn: async () => {} });
    expect(sample.sampleCount).toBe(1);
    expect(sample).not.toHaveProperty('forceObservation');
    expect(response.forceObservation).toMatchObject({ time_ms: 2, generation: 1, source: 'simulator',
      encoder_channels: [{ axis: 'A', driver: '40.0' }],
      // The raw diagnostic snapshot carries its own clock sample.
      clock_sample: { source: 'fixture', time_ms: 2 } });
    const [reading] = response.forceObservation.motors;
    expect(reading.commanded_torque_nm).toBe(cases.command_nm);
    expect(reading.realized_motor_torque_nm).toBeCloseTo(row.realized_nm, 12);
  } finally { engine.dispose(); }
});

test('projection uses the path and segment together as the carrying-leg identity', () => {
  const { distal_legs, direction, total_direction_force_n } = cases.reeved;
  expect(totalDirectionForceN(distal_legs, direction)).toBeCloseTo(total_direction_force_n, 12);
  const first = distal_legs[0];
  expect(totalDirectionForceN([first, { ...first, path: 1 }], direction)).toBeCloseTo(16, 12);
  expect(totalDirectionForceN([first, { ...first, tension_n: 11 }], direction)).toBeNull();
  expect(totalDirectionForceN([first, { ...first, pull_unit_xyz: [0, 1, 0] }], direction)).toBeNull();
  expect(totalDirectionForceN([{ ...first, segment: undefined }], direction)).toBeNull();
  expect(totalDirectionForceN([], direction)).toBeNull();
});

test('a two-drum path preserves stationary sheave spans and contributes each mover leg once', () => {
  const world = new ecs.World();
  const drum = world.createEntity();
  const guide = world.createEntity();
  const secondGuide = world.createEntity();
  const mover = world.createEntity();
  const otherDrum = world.createEntity();
  world.addComponent(otherDrum, new StepperMotorComponent());
  world.addComponent(drum, new StepperMotorComponent());
  const extruder = new ExtruderComponent();
  extruder.centerSources.fixture = [mover];
  world.addComponent(world.createEntity(), extruder);
  const positions = new Map([[mover, new Vector3()], [otherDrum, new Vector3(.6, .8, 0)],
    [guide, new Vector3(-.6, .8, 0)], [secondGuide, new Vector3(-.9, .8, 0)], [drum, new Vector3(-1, .8, 0)]]);
  const { distal_legs, proximal_n, direction, total_direction_force_n } = cases.reeved;
  const segments = [[otherDrum, mover, distal_legs[0].tension_n], [mover, guide, distal_legs[1].tension_n],
    [guide, secondGuide, 11], [secondGuide, drum, proximal_n]].map(([a, b, force]) => {
    const id = world.createEntity();
    const joint = new CableJointComponent(a, b, 1, positions.get(a), positions.get(b));
    joint.constraintForceMagnitude = force;
    world.addComponent(id, joint);
    return id;
  });
  const path = new CablePathComponent(world);
  path.jointEntities = segments;
  path.stored = [0.25, 0, 0, 0, 1.5];  // otherDrum at the start, drum at the end
  world.addComponent(world.createEntity(), path);
  const clock = { generation: 1, step: 1, time: .002 };
  const read = () => sampleForceObservation(world, { A: [drum], B: [otherDrum] }, ['A', 'B'], clock);
  const { motors } = read();
  const [motor, otherMotor] = motors;
  expect(motor.commanded_torque_nm).toBeNull();
  expect(motor.strands.filter(s => s.proximal)).toMatchObject([{ segment: segments[3], tension_n: proximal_n }]);
  expect(otherMotor.strands.filter(s => s.proximal)).toMatchObject([{ segment: segments[0], distal: true }]);
  // Simulator truth for the S5/S6 replay: the stored material at each drum's own end.
  expect(motor.strands.find(s => s.proximal).drum_stored_rest_m).toBe(1.5);
  expect(otherMotor.strands.find(s => s.proximal).drum_stored_rest_m).toBe(0.25);
  expect(motors.flatMap(row => row.strands.filter(s => !s.proximal)).some(s => 'drum_stored_rest_m' in s)).toBe(false);
  for (const row of motors) {
    expect(row.strands.map(s => s.segment)).toEqual(segments);
    expect(row.strands[2]).toMatchObject({ proximal: false, distal: false, tension_n: 11 });
  }
  const carryingLegs = motors.flatMap(row => row.strands.filter(s => s.distal));
  expect(carryingLegs).toHaveLength(4);
  expect(totalDirectionForceN(carryingLegs, direction)).toBeCloseTo(total_direction_force_n, 12);
  world.setResource('kinematicMotors', true);
  expect(read()).toBeUndefined();
});
