import { Group } from 'three';
import { World, PositionComponent, OrientationComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import Vector3 from '../../../src/js/cable_joints_3d/vector3.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { readBeadDimensions } from '../../../hp-sim-3d/app/inspectionToolsController.js';
import { bindPrintReview } from '../../../hp-sim-3d/app/printReview.js';
import { PrintTrack } from '../../../hp-sim-3d/app/printTrack.js';
import { Deposits } from '../../../src/js/cable_joints_3d/strand_batch.js';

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
  const view = { shiftView(...delta) { shifts.push(delta); }, applyViewStateFromController(state) { camera = state; } };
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
  expect(batch.ends).toEqual([0,1,2,2]);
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
  const d = track.seek(0);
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

test('the overview samples each machine independently and maps every event to a visible prefix', () => {
  const batch = new Deposits(new Group());
  const cloud = { totalPoints: 0, appendPoint() { this.totalPoints++; } };
  const emit = (x, machineId, color = '#ff0000') =>
    batch.overview(cloud, { x, y: 0, z: 0 }, { machineId }, color, { width: .001 });
  emit(0,'a');
  emit(0,'b');
  emit(.0001,'a');
  emit(.0001,'b','#ffffff');
  emit(.0009,'a');
  expect(batch.pointEnds).toEqual([1,2,2,3,4]);
  batch.clear();
  expect(batch.pointEnds).toEqual([]);
  expect(batch.coarseHeads.size).toBe(0);
  batch.dispose();
});
