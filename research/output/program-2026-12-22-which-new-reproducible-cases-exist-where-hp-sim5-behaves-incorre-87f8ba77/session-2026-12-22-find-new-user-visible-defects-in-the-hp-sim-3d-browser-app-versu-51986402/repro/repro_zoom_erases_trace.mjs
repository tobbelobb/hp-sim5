// Turn on Trace, record a path, then use the camera. Only Clear, Reset or a new job should erase recorded points.
import { app, element, report } from './harness.mjs';
const { createViewController } = await app('hp-sim-3d/app/viewController.js');
const { RenderSystem3D } = await app('src/js/cable_joints_3d/render_system_3d.js');
const { World, PositionComponent } = await app('src/js/cable_joints_3d/ecs.js');
function trace(action) {
  const world = new World(), tool = world.createEntity();
  world.addComponent(tool, new PositionComponent(0, 0, 0));
  // The production renderer's trace methods, without a WebGL canvas.
  const renderer = Object.assign(Object.create(RenderSystem3D.prototype), { positionTraceEnabled: true, positionTraceEntity: tool,
    positionTracePoints: [], extrusionPointCloud: { clear() {} }, setViewTransform() {}, setNavigationCursorVisible() {},
    setCanvasSize() {}, getViewPlaneMetrics: () => null, _updatePointObject() {}, requestRender() {}, rotateOrbitByPixels() {} });
  world.setResource('renderSystem', renderer);
  world.setResource('simHeight', 2);
  const dom = { canvas: Object.assign(element('canvas'), { clientWidth: 800, clientHeight: 600 }), zoomInBtn: element() };
  const window = { innerWidth: 800, localStorage: { getItem: () => '1' }, addEventListener() {} };
  const state = { view: { scale: 1, offsetX: 0, offsetY: 0, offsetZ: 0 } };
  const view = createViewController({ document, window, world, state, dom, machines: { getMachines: () => [{}] },
    runtime: { isStageReady: () => true } });
  view.bindUi();
  for (let i = 0; i < 100; i++) {
    world.getComponent(tool, PositionComponent).pos.x = i / 1000;
    renderer.samplePositionTrace(world);
  }
  action({ view, dom, renderer });
  return renderer.positionTracePoints.length;
}
report([
  ['control, orbit: trace points kept', trace(({ renderer }) => renderer.rotateOrbitByPixels(50, 0)), 100, 0],
  ['control, Follow nozzle camera shift: trace points kept', trace(({ view }) => view.shiftView(0.1, 0, 0)), 100, 0],
  ['Zoom in button: trace points kept', trace(({ dom }) => dom.zoomInBtn.click()), 100, 0],
  ['mouse wheel: trace points kept', trace(({ dom }) => dom.canvas.fire('wheel', { deltaY: -240, deltaMode: 0, clientX: 400, clientY: 300 })), 100, 0],
  ['window resize: trace points kept', trace(({ dom, view }) => { dom.canvas.clientWidth = 900; view.syncCanvasDimensions(); }), 100, 0],
]);
