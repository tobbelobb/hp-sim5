import { jest } from '@jest/globals';
import { PerspectiveCamera, Vector3 } from 'three';
import { fitCamera, interpolateCamera } from '../../../hp-sim-3d/app/cameraShots.js';
import { distanceToSegment, formatTension } from '../../../hp-sim-3d/app/partLabel.js';
import { createViewController } from '../../../hp-sim-3d/app/viewController.js';
import { World, PositionComponent, RadiusComponent, SceneEntityInfoComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import { ResolutionGovernor } from '../../../src/js/cable_joints_3d/resolution_governor.js';

const points = [
  { x: 0, y: -2.5, z: 0 }, { x: 2.2, y: 1.3, z: 0 }, { x: -2.2, y: 1.3, z: 0 }, { x: 0, y: 0, z: 2.6 },
];

test.each([16 / 9, 1, .5])('a fitted shot keeps every point inside its margins and touches two of them (aspect %s)', aspect => {
  const azimuth = -.9, polar = 1.2, margins = { left: .1, right: .3, top: .1, bottom: .1 };
  const { target, distance } = fitCamera(points, { azimuth, polar, fov: 45, aspect, margins });
  const camera = new PerspectiveCamera(45, aspect, .01, 100);
  camera.up.set(0, 0, 1);
  camera.position.set(
    target.x + distance * Math.cos(azimuth) * Math.sin(polar),
    target.y + distance * Math.sin(azimuth) * Math.sin(polar),
    target.z + distance * Math.cos(polar),
  );
  camera.lookAt(target.x, target.y, target.z);
  camera.updateMatrixWorld();
  const seen = points.map(p => new Vector3(p.x, p.y, p.z).project(camera));
  const left = Math.min(...seen.map(p => p.x)), right = Math.max(...seen.map(p => p.x));
  const low = Math.min(...seen.map(p => p.y)), high = Math.max(...seen.map(p => p.y));
  expect(left).toBeGreaterThanOrEqual(-.9 - 1e-9);
  expect(right).toBeLessThanOrEqual(.7 + 1e-9);
  expect(low).toBeGreaterThanOrEqual(-.9 - 1e-9);
  expect(high).toBeLessThanOrEqual(.9 + 1e-9);
  const width = left + .9 + .7 - right, height = low + .9 + .9 - high;
  expect(left + .9).toBeCloseTo(.7 - right, 6);
  expect(low + .9).toBeCloseTo(.9 - high, 6);
  expect(Math.min(width, height)).toBeLessThan(1e-6);
});

test('a camera move starts and ends exactly on its framings and turns the short way', () => {
  const from = { scale: 1, offsetX: 0, offsetY: 0, offsetZ: 0, azimuth: 3, polar: 1 };
  const to = { scale: 8, offsetX: 1, offsetY: 2, offsetZ: 3, azimuth: -3, polar: 1.2 };
  expect(interpolateCamera(from, to, 0)).toEqual(from);
  const end = interpolateCamera(from, to, 1);
  for (const key of ['scale', 'offsetX', 'offsetY', 'offsetZ', 'polar']) expect(end[key]).toBeCloseTo(to[key]);
  expect(Math.cos(end.azimuth)).toBeCloseTo(Math.cos(to.azimuth));
  const middle = interpolateCamera(from, to, .5);
  expect(middle.azimuth).toBeCloseTo(Math.PI);
  expect(middle.scale).toBeCloseTo(Math.sqrt(8));
});

function setup({ reduced = true } = {}) {
  const world = new World();
  for (const [x, y, z] of [[-2, 0, 0], [2, 0, 0], [0, 0, 2]]) {
    const id = world.createEntity();
    world.addComponent(id, new SceneEntityInfoComponent('part', []));
    world.addComponent(id, new PositionComponent(x, y, z));
    world.addComponent(id, new RadiusComponent(.03));
  }
  const camera = new PerspectiveCamera(45, 1.6, .01, 100);
  const renderer = {
    camera, _baseCameraDistance: 2, orbitAzimuth: 0, orbitPolar: 1, setCanvasSize: (w, h) => { camera.aspect = w / h; },
    setViewTransform: jest.fn(), requestRender: jest.fn(),
  };
  world.setResource('renderSystem', renderer);
  const canvas = { clientWidth: 1600, clientHeight: 1000, width: 1600, height: 1000, addEventListener() {} };
  const state = { view: { scale: 1, offsetX: 0, offsetY: 0, offsetZ: 0 } };
  const view = createViewController({
    document: { addEventListener() {} },
    window: { addEventListener() {}, matchMedia: () => ({ matches: reduced, addEventListener() {} }) },
    world, state, dom: { canvas },
    machines: { getMachines: () => [{}] }, runtime: { isStageReady: () => true },
  });
  return { view, state, renderer, canvas };
}

test('the app frames the machine and the work until the user takes the camera', () => {
  const { view, state, renderer, canvas } = setup();
  view.resetViewStateDefaults();
  view.reapplyViewState();
  const opening = state.view.scale;
  canvas.clientWidth = 400;
  view.syncCanvasDimensions();
  expect(state.view.scale).toBeLessThan(opening);
  view.frameWork({ minX: -.1, maxX: .1, minY: -.1, maxY: .1, minZ: 0, maxZ: .1 });
  const work = state.view.scale;
  expect(work).toBeGreaterThan(opening);

  renderer.onUserOrbit();
  const own = { ...state.view };
  view.frameWork({ minX: -1, maxX: 1, minY: -1, maxY: 1, minZ: 0, maxZ: 1 });
  view.restoreFraming();
  canvas.clientWidth = 1600;
  view.syncCanvasDimensions();
  expect(state.view).toEqual(own);
  view.frameInstallation();
  expect(state.view.scale).toBeCloseTo(opening);
});

test('camera moves take time, but not for people who asked for less motion', () => {
  const still = setup();
  still.view.moveCamera({ scale: 4 });
  expect(still.state.view.scale).toBe(4);
  expect(still.renderer.cameraMove ?? null).toBeNull();
  const moving = setup({ reduced: false });
  moving.view.moveCamera({ scale: 4 });
  expect(moving.state.view.scale).toBe(1);
  expect(moving.renderer.cameraMove).toEqual(expect.any(Function));
  moving.view.takeCamera();
  expect(moving.renderer.cameraMove).toBeNull();
});

test('line labels say slack instead of zero and measure from the drawn segment', () => {
  expect([0, 2.34, 38.6].map(formatTension)).toEqual(['slack', '2.3 N', '39 N']);
  const a = { x: 0, y: 0 }, b = { x: 10, y: 0 };
  expect(distanceToSegment(5, 3, a, b)).toBeCloseTo(3);
  expect(distanceToSegment(14, 3, a, b)).toBeCloseTo(5);
  expect(distanceToSegment(3, 4, a, a)).toBeCloseTo(5);
});

describe('resolution governor', () => {
  const run = (governor, frames, frameTime) => {
    let now = 0;
    for (let i = 0; i < frames; ++i) governor.frame(now += frameTime(governor.ratio));
    return governor.ratio;
  };
  test('keeps full resolution while motion is smooth', () => {
    expect(run(new ResolutionGovernor(2), 400, () => 16.7)).toBe(2);
  });
  test('lowers resolution until motion is smooth when pixels are the cost', () => {
    const ratio = run(new ResolutionGovernor(2), 400, r => 10 * r * r);
    expect(ratio).toBeLessThan(1.5);
    expect(ratio).toBeGreaterThanOrEqual(1);
  });
  test('puts the pixels back when they were not the problem', () => {
    const governor = new ResolutionGovernor(2);
    expect(run(governor, 400, () => 33)).toBe(2);
    expect(governor.settled).toBe(true);
  });
});
