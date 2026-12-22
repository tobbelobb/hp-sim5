// Browser shortcuts share letters with the app's own. The app should act on plain keys only.
import { app, element, report } from './harness.mjs';
const { createViewController } = await app('hp-sim-3d/app/viewController.js');
let clicks = 0, prevented = 0;
const counting = () => { const button = element(); button.addEventListener('click', () => clicks++); return button; };
const dom = { resetBtn: counting(), pauseBtn: counting(), referenceToggle: counting(), qualityToggle: counting() };
createViewController({ document, window: { innerWidth: 800, localStorage: { getItem: () => '1' }, addEventListener() {} }, world: {},
  state: { view: { scale: 1 } }, dom, machines: { getMachines: () => [{}] }, runtime: { isStageReady: () => true } }).bindUi();
function press(key, modifiers = {}) {
  clicks = prevented = 0;
  document.fire('keydown', { key, target: element('canvas'), ...modifiers, preventDefault: () => prevented++ });
  return { clicks, prevented };
}
const plain = press('r'), other = press('x', { ctrlKey: true });
const reload = press('r', { ctrlKey: true }), macReload = press('r', { metaKey: true }), save = press('s', { ctrlKey: true });
report([
  ['control, plain R: Reset pressed', plain.clicks, 1, 0],
  ['control, Ctrl+X: nothing pressed', other.clicks, 0, 0],
  ['Ctrl+R: Reset pressed, discarding the print', reload.clicks, 0, 0],
  ['Ctrl+R: browser reload suppressed', reload.prevented, 0, 0],
  ['Cmd+R: Reset pressed, discarding the print', macReload.clicks, 0, 0],
  ['Ctrl+S: reference path toggled', save.clicks, 0, 0],
]);
