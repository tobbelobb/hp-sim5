import { World } from '../../../src/js/cable_joints_3d/ecs.js';
import { createFeatureFlagsController } from '../../../hp-sim-3d/app/featureFlagsController.js';

jest.mock('../../../src/js/cable_joints_3d/workshop_3d.js', () => ({ Workshop3D: class {} }));

const key = 'hp-sim-3d.visualStyle';

function start({ stored = null, frameStyle } = {}) {
  const storage = new Map(stored ? [[key, stored]] : []);
  globalThis.localStorage = {
    getItem: (k) => storage.get(k) ?? null,
    setItem: (k, v) => storage.set(k, v),
  };
  globalThis.window = { frameElement: frameStyle ? { dataset: { visualStyle: frameStyle } } : null };
  const world = new World();
  const setWorkshop = jest.fn();
  world.setResource('renderSystem', { setWorkshop });
  const listeners = {};
  const select = { value: 'simple', addEventListener: (type, fn) => { listeners[type] = fn; } };
  createFeatureFlagsController({ world, state: {}, toggles: { visualStyle: select } }).bindUi();
  return { select, setWorkshop, storage, listeners };
}

afterEach(() => {
  delete globalThis.localStorage;
  delete globalThis.window;
});

const settle = () => new Promise((resolve) => setTimeout(resolve, 0));

test('the standalone simulator starts in Simple', async () => {
  const { select, setWorkshop } = start();
  await settle();
  expect(select.value).toBe('simple');
  expect(setWorkshop).not.toHaveBeenCalled();
});

test('an embedding page can start the simulator in Realistic without storing a choice', async () => {
  const { select, setWorkshop, storage } = start({ frameStyle: 'realistic' });
  await settle();
  expect(select.value).toBe('realistic');
  expect(setWorkshop).toHaveBeenLastCalledWith(expect.any(Function));
  expect(storage.has(key)).toBe(false);
});

test('a stored choice overrides the embedding page default', async () => {
  const { select, setWorkshop } = start({ stored: 'simple', frameStyle: 'realistic' });
  await settle();
  expect(select.value).toBe('simple');
  expect(setWorkshop).not.toHaveBeenCalled();
});

test('changing the style stores the choice', async () => {
  const { select, setWorkshop, storage, listeners } = start({ frameStyle: 'realistic' });
  await settle();
  select.value = 'simple';
  await listeners.change();
  expect(setWorkshop).toHaveBeenLastCalledWith(null);
  expect(storage.get(key)).toBe('simple');
});
