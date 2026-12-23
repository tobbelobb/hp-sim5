import { InputSystem } from '../../../hp-sim-3d/app/hangprinter_input.js';
import { BoxGeometry, Group } from 'three';
import { World, PositionComponent, OrientationComponent, SceneEntityInfoComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import Vector3 from '../../../src/js/cable_joints_3d/vector3.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { readBeadDimensions } from '../../../hp-sim-3d/app/inspectionToolsController.js';
import { bindPrintReview, timestamp } from '../../../hp-sim-3d/app/printReview.js';
import { PrintTrack } from '../../../hp-sim-3d/app/printTrack.js';
import { Deposits } from '../../../src/js/cable_joints_3d/strand_batch.js';
import { WorkshopMounts } from '../../../src/js/cable_joints_3d/workshop_mounts.js';

test('Follow nozzle survives the print rebuild and tracks the replacement tool until Reset', () => {
  const world = new World();
  const addTool = x => {
    const tool = new ExtruderComponent();
    tool.tipPos = new Vector3(x, 0, 0);
    world.addComponent(world.createEntity(), tool);
  };
  addTool(1);
  const elements = new Map();
  const document = {
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { addEventListener(name, fn) { this[name] = fn; } });
      return elements.get(id);
    },
  };
  const renderer = { stage: { floor: { scale: { x: 1 } } }, camera: { aspect: 1 }, _baseCameraDistance: 2 };
  world.setResource('renderSystem', renderer);
  const shifts = [];
  let camera;
  const view = { shiftView(...delta) { shifts.push(delta); }, moveCamera(goal) { camera = goal; } };
  bindPrintReview({ document, world, view });
  const focus = document.getElementById('focusView');
  focus.value = 'nozzle';
  focus.selectedIndex = 3;
  focus.change();
  const review = world.getResource('printReview');
  review.reset({ keepFollow: true });
  world.clear();
  world.createEntity(); // A rebuild can assign a different tool ID.
  addTool(2);
  review.start();
  renderer.followPart(world);
  expect(shifts).toEqual([[1, 0, 0]]);
  expect(focus.selectedIndex).toBe(3);
  review.reset();
  expect(renderer.followPart).toBeNull();
  expect(focus.selectedIndex).toBe(0);

  // The CAN job has no G-code bounds. Frame the actual tall print.
  const tool = world.getComponent(world.query([ExtruderComponent])[0], ExtruderComponent);
  tool.extrusions.push({pos:[0,0,0]}, {pos:[.1,.2,.6], landedPos:[.1,.2,.5]});
  focus.value = 'print';
  focus.change();
  expect(camera).toMatchObject({offsetX:.05, offsetY:.1, offsetZ:.25});
  expect(camera.scale).toBeLessThan(2 / .65);
});

test('sparse extrusion pulses still draw the perimeter without joining travel moves', () => {
  const batch = new Deposits(new Group());
  for (const [step,x] of [[1,0],[3,.0006],[5,.0012],[20,.003]]) {
    batch.append({x,y:0,z:.0003},{machineId:'a',step,beadWidth:.0021},'#ff0000');
  }
  // One straight bead, extended by the third pulse. The travel starts no bead.
  expect(batch.ends).toEqual([0,1,1,1]);
  expect(Array.from(batch.chunks[0].buffer.array.slice(4,5))[0]).toBeCloseTo(.0012);
  batch.dispose();
});

test('scrubbing restores display poses, material, forces and prefix without advancing or writing to the live world', () => {
  const w = new World();
  const id = w.createEntity();
  const position = new PositionComponent(1,2,3);
  const rotation = new OrientationComponent();
  const joint = new CableJointComponent(1,2,1,new Vector3(),new Vector3(1,0,0));
  const path = Object.assign(Object.create(CablePathComponent.prototype), {
    jointEntities: [id], stored: [1,0], linkTypes: ['hybrid','attachment'],
  });
  const ext = new ExtruderComponent();
  ext.machineTips = { a: new Vector3(1,0,0) };
  for (const component of [position,rotation,joint,path,ext]) w.addComponent(id,component);
  let wrap = 1.1;
  w.setResource('cableSolverBackend',{ spoolGeomStored: () => wrap });
  const track = new PrintTrack(w);
  wrap = 2.2;
  joint.constraintForceMagnitude = 9;
  joint.attachmentPointB_world.x = 2;
  path.stored[0] = 2;
  rotation.quaternion.z = 1;
  position.pos.x = 4;
  ext.machineTips = { a: new Vector3(5,0,0) };
  ext.extrusions.push({pos:[5,0,0]});
  track.capture(.002);
  expect(track.frames).toHaveLength(1);
  track.capture(.04);
  expect(track.seek(1).getResource('researchClock').time).toBe(.04);
  const d = track.seek(0);
  expect(d.getResource('researchClock').time).toBe(0);
  expect(d.getComponent(id,PositionComponent).pos.x).toBe(1);
  expect(d.getComponent(id,OrientationComponent).quaternion.z).toBe(0);
  expect(d.getComponent(id,CableJointComponent).attachmentPointB_world.x).toBe(1);
  expect(d.getComponent(id,CableJointComponent).constraintForceMagnitude).toBe(0);
  const copy = d.getComponent(id,CablePathComponent);
  expect(copy.stored[0]).toBe(1);
  expect(d.getResource('cableSolverBackend').spoolGeomStored(copy,0)).toBeCloseTo(1.1);
  expect(d.getComponent(id,ExtruderComponent).machineTips.a.x).toBe(1);
  expect(d.visibleExtrusions).toBe(0);
  expect(path.stored[0]).toBe(2);
  expect(position.pos.x).toBe(4);
  expect(ext.extrusions).toHaveLength(1);
  expect(track.seek(1).visibleExtrusions).toBe(1);
  expect(d.getComponent(id,ExtruderComponent).machineTips.a.x).toBe(5);
  expect(d.getComponent(id,CableJointComponent).constraintForceMagnitude).toBe(9);
});

test('the replay budget trades time resolution for duration and keeps both ends', () => {
  const track = new PrintTrack(new World(), 512);
  for (let i=1; i<=100; ++i) track.capture(i*.04);
  track.capture(4.002,true);
  expect(track.frames.length).toBeLessThanOrEqual(4);
  expect(track.frames[0].time).toBe(0);
  expect(track.frames.at(-1).time).toBe(4.002);
  expect(track.interval).toBeGreaterThan(.04);
});

test('raised beads respect travel, machine identity, dimensions and reversible draw ranges', () => {
  const scene = new Group();
  const batch = new Deposits(scene);
  const dims = readBeadDimensions('; perimeters extrusion width = 2.25mm\n; layer_height = 1.2\n; first_layer_height = 120%');
  expect(dims.firstHeight).toBeNull();
  const append = (x, machineId, step) => batch.append({x,y:0,z:.0012},{machineId,step},'#ff0000',dims);
  append(0,'a',1);
  append(.001,'b',1);
  append(.001,'a',2);
  append(.002,'b',2);
  append(.002,'a',8);
  expect(batch.ends).toEqual([0,0,1,2,2]);
  batch.flush(1);
  expect(scene.children[0].geometry.instanceCount).toBe(1);
  expect(batch.chunks[0].buffer.array[11]).toBeCloseTo(.001125,7);
  batch.flush(0);
  expect(scene.children[0].visible).toBe(false);
  batch.flush(2);
  expect(scene.children[0].geometry.instanceCount).toBe(2);
  batch.dispose();
  expect(scene.children).toHaveLength(0);
});

test('raised beads are closed all round and reach the course below, so prints are solid from underneath', () => {
  const batch = new Deposits(new Group());
  const { position } = batch.base.attributes;
  const index = [...batch.base.index.array];
  // Each quad joins two corners of the cross section. Together they go once round it.
  const uses = [0, 0, 0, 0];
  for (let i = 0; i < index.length; i += 6) for (const corner of index.slice(i, i + 2)) uses[corner] += 1;
  expect(uses).toEqual([2, 2, 2, 2]);
  const heights = [0, 1, 2, 3].map(corner => position.getZ(corner));
  expect(Math.max(...heights) - Math.min(...heights)).toBeCloseTo(2, 6);
  // Every face turns outwards, or it is culled.
  const at = i => new Vector3(position.getX(i), position.getY(i), position.getZ(i));
  const middle = new Vector3(0, 0, (Math.max(...heights) + Math.min(...heights)) / 2);
  for (let i = 0; i < index.length; i += 3) {
    const [a, b, c] = index.slice(i, i + 3).map(at);
    const normal = b.clone().subtract(a).cross(c.clone().subtract(a));
    expect(normal.dot(a.clone().subtract(middle))).toBeGreaterThan(0);
  }
  batch.dispose();
});

test('straight runs share a bead, corners do not, and seeking cuts each machine\'s open bead', () => {
  const batch = new Deposits(new Group());
  const emit = (x, y, step, machineId) =>
    batch.append({ x, y, z: 0 }, { machineId, step, beadWidth: .001 }, '#ff0000');
  const endX = bead => batch.chunks[0].buffer.array[bead * 12 + 4];
  // Two machines take turns. Each draws its own line of ten steps.
  for (let i = 0; i <= 10; ++i) { emit(i * .001, 0, i, 'a'); emit(i * .001, 1, i, 'b'); }
  expect(batch.count).toBe(2);
  emit(.01, .001, 11, 'a');
  emit(.01, .002, 12, 'a');
  expect(batch.count).toBe(3);

  batch.showEvents(12); // Six samples from each machine: x reached .005.
  expect(batch.chunks[0].mesh.geometry.instanceCount).toBe(2);
  expect(endX(0)).toBeCloseTo(.005, 3);
  expect(endX(1)).toBeCloseTo(.005, 3);
  batch.showEvents(24);
  expect(endX(0)).toBeCloseTo(.01, 6);
  expect(endX(1)).toBeCloseTo(.01, 6);
  batch.clear();
  expect(batch.ends).toEqual([]);
  expect(batch.heads.size).toBe(0);
  batch.dispose();
});

test('timestamp includes hours above one hour and printReview respects keepReplay even with open Rerun socket', () => {
  expect(timestamp(65.25)).toBe('1:05.25');
  expect(timestamp(3661.5)).toBe('1:01:01.50');

  const world = new World();
  world.setResource('flightRecorder', { socket: { readyState: 1 } });
  const elements = new Map();
  const document = {
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { checked: false, addEventListener(name, fn) { this[name] = fn; } });
      return elements.get(id);
    },
  };
  bindPrintReview({ document, world, runtime: { getGameControls: () => ({ pause() {} }) }, view: {} });
  const review = world.getResource('printReview');
  review.start();
  expect(world.getResource('activePrintTrack')).toBeNull();
  document.getElementById('keepReplay').checked = true;
  review.start();
  const track = world.getResource('activePrintTrack');
  expect(track).toBeInstanceOf(PrintTrack);
  world.createEntity();
  track.capture(.04);
  expect(document.getElementById('replayWarning').hidden).toBe(false);
  expect(world.getResource('activePrintTrack')).toBeNull();
  review.reset();
  expect(document.getElementById('replayWarning').hidden).toBe(true);

  // The final sample can be the one that finds the changed machine.
  world.setResource('researchClock', { time: .08 });
  review.start();
  world.createEntity();
  document.getElementById('replayBar').hidden = true;
  expect(() => review.finish()).not.toThrow();
  expect(document.getElementById('replayWarning').hidden).toBe(false);
  expect(document.getElementById('replayBar').hidden).toBe(true);
});

test('replay captures pulls on different parts, release and a grab still held at completion', () => {
  const world = new World();
  const input = {};
  world.systems.push(input);
  const parts = [world.createEntity(), world.createEntity()];
  for (const id of parts) world.addComponent(id, new PositionComponent(0,0,0));
  const tool = new ExtruderComponent();
  world.addComponent(parts[0], tool);
  const track = new PrintTrack(world);
  const grab = ballE => {
    const ptrE = world.createEntity(), jointE = world.createEntity(), pathE = world.createEntity();
    world.addComponent(ptrE, new PositionComponent(1,0,0));
    input.grabSpring = { ptrE, jointE, pathE, ballE };
    world.getComponent(ballE, PositionComponent).pos.x = .1;
  };
  grab(parts[0]);
  track.capture(.04);
  const { ptrE, jointE, pathE } = input.grabSpring;
  for (const id of [ptrE, jointE, pathE]) world.destroyEntity(id);
  input.grabSpring = null;
  world.getComponent(parts[0], PositionComponent).pos.x = 0;
  track.capture(.08);
  grab(parts[1]);
  tool.extrusions.push({ pos: [0,0,0] });
  track.capture(.09, true);
  expect(track.frames).toHaveLength(4);
  expect(track.seek(1).getComponent(parts[0], PositionComponent).pos.x).toBeCloseTo(.1);
  expect(track.seek(2).getComponent(parts[0], PositionComponent).pos.x).toBe(0);
  const end = track.seek(3);
  expect(end.query([PositionComponent])).toEqual(parts);
  expect(end.getComponent(parts[1], PositionComponent).pos.x).toBeCloseTo(.1);
  expect(end.visibleExtrusions).toBe(1);
});

test('PrintTrack uses clock start time, stops capturing on topology changes and keeps even spacing after halving', () => {
  const world = new World();
  world.setResource('researchClock', { time: 1.25 });
  const track = new PrintTrack(world, 640);
  expect(track.frames[0].time).toBe(1.25);
  for (let i = 1; i <= 12; i++) track.capture(1.25 + i * .04);
  for (let i = 1; i < track.frames.length; i++) {
    expect(track.frames[i].time - track.frames[i - 1].time).toBeCloseTo(track.interval, 8);
  }
  const before = track.frames.length;
  world.createEntity();
  track.capture(10, true);
  expect(track.stopped).toBe(true);
  expect(track.frames.length).toBe(before);
});

test('WorkshopMounts rebuilds on structureVersion change and skips missing positions without throwing', () => {
  const world = new World();
  world.setResource('sceneGeneration', 1);
  const anchor = world.createEntity();
  world.addComponent(anchor, new SceneEntityInfoComponent('AnchorA', ['Anchor']));
  world.addComponent(anchor, new PositionComponent(0, 0, .2));
  const mounts = new WorkshopMounts(new Group(), new BoxGeometry(1, 1, 1));
  mounts.update(world, 0);
  expect(mounts.stations).toHaveLength(1);
  // Remove PositionComponent without changing sceneGeneration or bodyCount.
  world.removeComponent(anchor, PositionComponent);
  expect(() => mounts.update(world, 0)).not.toThrow();
  expect(mounts.stations).toHaveLength(0);
  mounts.dispose();
});

test('a replay drag orbits without hit-testing the live machine', () => {
  const world = new World();
  const renderer = { replayWorld: {}, rotateOrbitByPixels: jest.fn() };
  world.setResource('renderSystem', renderer);
  world.setResource('pauseState', { paused: true });
  const query = jest.spyOn(world, 'query');
  const input = Object.assign(Object.create(InputSystem.prototype), {
    world, canvas: { height: 600 }, projectClientToSim: () => ({ x: 0, y: 0 }),
    interactionMode: 'select', scaleMultiplier: 1,
  });
  const event = { target: input.canvas, pointerType: 'mouse', button: 0, pointerId: 1,
    clientX: 10, clientY: 10, preventDefault() {} };
  input.handlePointerDown(event);
  input.handlePointerMove({ ...event, clientX: 30 });
  expect(renderer.rotateOrbitByPixels).toHaveBeenCalledWith(20, 0);
  expect(query).not.toHaveBeenCalled();
  expect(world.getResource('pauseState').paused).toBe(true);
});

test.each([true, false])('replay locks live controls and restores paused=%s on exit', paused => {
  const world = new World();
  const pauseState = { paused };
  world.setResource('pauseState', pauseState);
  world.setResource('researchClock', { time: 1 });
  world.setResource('renderSystem', { requestRender() {} });
  const elements = new Map();
  const getElementById = id => {
    if (!elements.has(id)) elements.set(id, {
      disabled: false, setAttribute() {}, addEventListener(name, fn) { this[name] = fn; },
    });
    return elements.get(id);
  };
  getElementById('keepReplay').checked = true;
  getElementById('speedSlowerBtn').disabled = true;
  const runtime = {
    getGameControls: () => ({ pause() { pauseState.paused = true; } }),
    resume() { pauseState.paused = false; },
  };
  bindPrintReview({ document: { getElementById }, world, runtime });
  const review = world.getResource('printReview');
  review.start();
  world.getResource('researchClock').time = 2;
  review.finish();
  getElementById('replayTime').input();
  const controls = ['pauseBtn', 'resetBtn', 'motorStrength', 'speedFasterBtn', 'speedSlowerBtn'].map(getElementById);
  expect(controls.every(button => button.disabled)).toBe(true);
  expect(pauseState.paused).toBe(true);
  getElementById('replayLive').click();
  expect(controls.map(button => button.disabled)).toEqual([false, false, false, false, true]);
  expect(pauseState.paused).toBe(paused);
});

test('replay goes on in a hidden tab, and stops its clock at the end', () => {
  const { requestAnimationFrame, cancelAnimationFrame } = global;
  global.requestAnimationFrame = jest.fn(() => 1);
  global.cancelAnimationFrame = jest.fn();
  jest.spyOn(performance, 'now').mockReturnValue(0);
  const world = new World();
  const sound = { cut() {}, sample: jest.fn() };
  world.setResource('pauseState', { paused: false });
  world.setResource('researchClock', { time: 0 });
  world.setResource('renderSystem', { requestRender() {} });
  world.setResource('motorSound', sound);
  const elements = new Map();
  const document = {
    hidden: false,
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { setAttribute() {}, addEventListener(name, fn) { this[name] = fn; } });
      return elements.get(id);
    },
  };
  let clockTick;
  const stopClock = jest.fn();
  bindPrintReview({
    document, world, runtime: { getGameControls: () => ({ pause() {} }) }, view: {},
    startClock: onTick => { clockTick = onTick; return stopClock; },
  });
  document.getElementById('keepReplay').checked = true;
  document.getElementById('replaySpeed').value = '1';
  const review = world.getResource('printReview');
  review.start();
  world.getResource('researchClock').time = 1;
  review.finish();
  try {
    document.getElementById('replayTime').value = 0;
    document.getElementById('replayPlay').click();
    const { calls } = sound.sample.mock;
    const primed = calls.length;
    clockTick(2000); // Frames drive a visible tab.
    expect(calls).toHaveLength(primed);
    document.hidden = true;
    clockTick(2000);
    expect(calls).toHaveLength(primed + 1);
    expect(global.requestAnimationFrame).toHaveBeenCalledTimes(1);
    expect(stopClock).toHaveBeenCalledTimes(1);
  } finally {
    Object.assign(global, { requestAnimationFrame, cancelAnimationFrame });
    jest.restoreAllMocks();
  }
});
