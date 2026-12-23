// Run with node --test tests/hp-sim-3d-browser-smoke.mjs.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';
import { executablePath } from 'puppeteer';
import { createServer } from 'vite';

const root = fileURLToPath(new URL('../', import.meta.url));

test('switch machines, upload USDA, zoom and drag, then print with quality reporting', { timeout: 120_000 }, async (t) => {
  const server = await createServer({ root, logLevel: 'error', server: { host: '127.0.0.1', port: 0 } });
  t.after(() => server.close());
  await server.listen();
  const browser = await chromium.launch({
    executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE || await executablePath(),
    args: ['--enable-unsafe-swiftshader'],
  });
  t.after(() => browser.close());
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 }, hasTouch: true });
  page.setDefaultTimeout(15_000);
  const pageErrors = [];
  page.on('pageerror', (error) => pageErrors.push(error.message));
  await page.goto(`http://127.0.0.1:${server.httpServer.address().port}/hp-sim5/hp-sim-3d/`);

  const machineSummary = (name) => page.locator('#machinesCurrent').filter({ hasText: name });
  const hp4 = 'Hangprinter version 4';
  const preset = (name) => page.locator(`#presetMachinesList input[data-source-key="${name}.usda"]`);
  const menu = page.locator('#machinesToggle');
  await machineSummary(hp4).waitFor();
  await menu.click();
  const hp3 = await page.locator('label[data-source-key="hp3.usda"] .sim-machines-option-text').textContent();
  await preset('hp3').check();
  await machineSummary('2 loaded').waitFor();
  await menu.click();
  const choosePrint = page.getByRole('button', { name: 'Choose a print' });
  await choosePrint.click();
  assert.deepEqual(await page.locator('#printMenu button').allTextContents(), ['Squares', 'Logo', 'Benchy']);
  await page.keyboard.press('Escape');
  assert.equal(await choosePrint.getAttribute('aria-expanded'), 'false');
  const squares = page.waitForRequest(/draw_squares_bigger_hp4_w_line_layers\.can$/);
  await page.getByRole('button', { name: 'Print', exact: true }).click();
  await squares;
  const finish = page.getByRole('button', { name: 'Finish ASAP', exact: true });
  const cancel = page.getByRole('button', { name: 'Cancel ASAP' });
  await finish.click();
  await page.getByRole('progressbar', { name: 'Print progress' }).waitFor();
  await page.waitForFunction(() => document.getElementById('asapProgress').value > 0, null, { timeout: 30_000 });
  await page.locator('#secondaryToggleBtn').click();
  await cancel.click();
  await cancel.waitFor({ state: 'hidden' });
  await page.locator('#secondaryToggleBtn').click();
  await finish.click();
  await cancel.waitFor();
  await page.getByRole('button', { name: 'Reset', exact: true }).click();
  await cancel.waitFor({ state: 'hidden' });
  assert.equal(await finish.isDisabled(), true);
  assert.equal(await page.locator('#pauseBtn').textContent(), 'Start');
  await machineSummary('2 loaded').waitFor();
  await menu.click();
  await preset('hp4').uncheck();
  await machineSummary(hp3).waitFor();
  await preset('hp4').check();
  await machineSummary('2 loaded').waitFor();
  await preset('hp3').uncheck();
  await machineSummary(hp4).waitFor();
  await menu.click();

  const upload = page.waitForEvent('filechooser');
  await page.getByRole('button', { name: 'Upload File' }).click();
  await (await upload).setFiles(fileURLToPath(new URL('../public/usd_scenes/hp3.usda', import.meta.url)));
  await machineSummary('2 loaded').waitFor();
  await menu.click();
  const uploaded = page.locator('#customMachinesList li').filter({ hasText: 'hp3.usda' });
  await uploaded.getByRole('button', { name: 'Remove' }).click();
  await machineSummary(hp4).waitFor();
  await menu.click();

  // Observe the live input system so the test can assert what the gestures did.
  await page.evaluate(async () => {
    const { InputSystem } = await import('/hp-sim5/hp-sim-3d/app/hangprinter_input.js');
    const handlePointerDown = InputSystem.prototype.handlePointerDown;
    InputSystem.prototype.handlePointerDown = function (event) {
      window.smokeInput = this;
      return handlePointerDown.call(this, event);
    };
  });
  const canvas = await page.locator('#myCanvas').boundingBox();
  const x = Math.round(canvas.x + canvas.width / 2);
  const y = Math.round(canvas.y + canvas.height / 2);
  await page.mouse.click(x - 100, y - 100);
  const scale = () => page.evaluate(() => window.smokeInput.scaleMultiplier);
  const before = await scale();
  const cdp = await page.context().newCDPSession(page);
  const touch = (type, radius) => cdp.send('Input.dispatchTouchEvent', {
    type,
    touchPoints: radius ? [{ x: x - radius, y, id: 1 }, { x: x + radius, y, id: 2 }] : [],
  });
  await touch('touchStart', 60);
  await touch('touchMove', 105);
  await touch('touchEnd');
  await page.waitForFunction((initialScale) => window.smokeInput.scaleMultiplier > initialScale, before);

  const effector = await page.evaluate(async () => {
    const { PositionComponent } = await import('/hp-sim5/src/js/cable_joints_3d/ecs.js');
    const { SpoolTagComponent } = await import('/hp-sim5/hp-sim-3d/app/hangprinter_spools.js');
    const { world, canvas } = window.smokeInput;
    const { camera } = window.smokeInput.getRenderSystem();
    const rect = canvas.getBoundingClientRect();
    // Choose the visible effector spool closest to the centre of the canvas.
    return world.query([SpoolTagComponent, PositionComponent]).map((id) => {
      const { x, y, z } = world.getComponent(id, PositionComponent).pos;
      const point = camera.position.clone().set(x, y, z).project(camera);
      return { x: rect.left + rect.width * (1 + point.x) / 2,
        y: rect.top + rect.height * (1 - point.y) / 2, distance: Math.hypot(point.x, point.y) };
    }).sort((a, b) => a.distance - b.distance)[0];
  });
  await page.mouse.move(effector.x, effector.y);
  await page.mouse.down();
  await page.waitForFunction(() => window.smokeInput.grabSpring !== null);
  const grabTarget = () => page.evaluate(async () => {
    const { PositionComponent } = await import('/hp-sim5/src/js/cable_joints_3d/ecs.js');
    const { world, grabSpring } = window.smokeInput;
    const { x, y, z } = world.getComponent(grabSpring.ptrE, PositionComponent).pos;
    return [x, y, z];
  });
  const initialTarget = await grabTarget();
  await page.mouse.move(effector.x + 80, effector.y + 35, { steps: 8 });
  assert.notDeepEqual(await grabTarget(), initialTarget, 'drag moves the effector grab target');
  await page.mouse.up();
  await page.waitForFunction(() => window.smokeInput.grabSpring === null);

  await page.getByRole('button', { name: 'Settings' }).click();
  await page.locator('#qualityToggle').check();
  await page.getByRole('button', { name: 'Settings' }).click();
  await choosePrint.click();
  const benchy = page.waitForRequest(/3DBenchy_364x188x291_mm_hp4_w_line_layers\.can$/);
  await page.getByRole('button', { name: 'Benchy' }).click();
  await benchy;
  assert.equal(await choosePrint.getAttribute('aria-expanded'), 'false');
  await page.locator('#settingsToggle').click();
  await page.locator('#referenceToggle').check();
  assert.match(await page.locator('#referenceToggleWrapper').getAttribute('title'), /3DBenchy/);
  await page.locator('#settingsToggle').click();
  await page.waitForFunction(() => !document.getElementById('finishAsapBtn').disabled);
  await page.locator('#qualityHud .quality-hud__summary--primary strong').filter({ hasText: /^\d+$/ })
    .waitFor({ timeout: 45_000 });
  await page.locator('#qualityHud').getByText('Shape error RMS / 95%').waitFor({ state: 'attached' });
  assert.deepEqual(pageErrors, []);
});
