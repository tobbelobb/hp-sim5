import { RustPhysicsEngine } from '../../../src/js/cable_joints_3d/rust_physics_engine.js';

test('bound values follow solver memory without checking it on every read, also after it grows', () => {
  let memory = new ArrayBuffer(8 * 4), refreshes = 0;
  const engine = new RustPhysicsEngine({
    refresh(regions) {
      refreshes += 1;
      for (const region of regions) region.data = region.read();
    },
  });
  const region = engine.region(new Float64Array(memory), () => new Float64Array(memory));
  const point = { x: 0 };
  engine.bind(point, 'x', 2, null, x => x, x => x, region);

  new Float64Array(memory)[2] = 1.5;
  expect(point.x).toBe(1.5);
  expect(point.x).toBe(1.5);
  expect(refreshes).toBe(0);

  // Growing Wasm memory detaches the old buffer, as transfer does.
  memory = memory.transfer(8 * 8);
  new Float64Array(memory)[2] = 2.5;
  expect(point.x).toBe(2.5);
  expect(refreshes).toBe(1);

  point.x = 3;
  expect(new Float64Array(memory)[2]).toBe(3);
});
