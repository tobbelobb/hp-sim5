// Run with node --test tests/homepage-simulator-browser.mjs.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';
import { executablePath } from 'puppeteer';
import { preview } from 'vite';
import { PRESET_COLORS } from '../hp-sim-3d/app/machineColors.js';

test('homepage scrolling, simulator activation, logo printing and site themes', { timeout: 120_000 }, async t => {
  const root = fileURLToPath(new URL('../../hangprinter-org/', import.meta.url));
  const server = await preview({ configFile: false, build: { outDir: root }, appType: 'mpa', logLevel: 'error', preview: { host: '127.0.0.1', port: 0 } });
  t.after(() => server.close());
  const browser = await chromium.launch({
    executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE || await executablePath(),
    args: ['--enable-unsafe-swiftshader'],
  });
  t.after(() => browser.close());
  const page = await browser.newPage({
    viewport: { width: 1360, height: 900 }, hasTouch: true, colorScheme: 'light', reducedMotion: 'reduce',
  });
  page.setDefaultTimeout(15_000);
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  // Read the real physics state through the simulator's observation tool.
  await page.addInitScript(() => {
    if (window === window.top) return;
    Object.defineProperty(document, 'modelContext', { value: {
      registerTool({ name, execute }) {
        if (name !== 'hp_sim5_observe') return;
        window.samplePrint = async () => {
          const observation = await execute({});
          const head = observation.frames.find(f => f.kind === 'effector');
          return { time: observation.sim_time_s, xyz: head.position, paused: observation.paused };
        };
      },
    } });
  });
  await page.route('**/*', route => {
    const req = route.request();
    if (new URL(req.url()).hostname !== '127.0.0.1' || req.resourceType() === 'image' || req.url().endsWith('.mp4')) {
      return route.abort();
    }
    return route.continue();
  });
  const url = `http://127.0.0.1:${server.httpServer.address().port}/`;
  await page.goto(url + 'about/');
  await page.evaluate(() => localStorage.setItem('hp-sim-3d.colorTheme', 'nord'));
  await page.goto(url + '#simulator', { waitUntil: 'domcontentloaded' });
  const host = page.locator('#simulator');
  const activate = host.locator('.activate-simulator');
  const center = () => host.evaluate(el => el.scrollIntoView({ block: 'center' }));
  const scroll = () => page.evaluate(() => scrollY);
  await center();
  const sim = page.frameLocator('#simulator iframe');
  await sim.locator('#machinesCurrent').filter({ hasText: 'Hangprinter version 4' }).waitFor({ state: 'attached' });
  const frame = page.frames().find(f => f.url().includes('hp-sim-3d/'));
  await frame.waitForFunction(() => typeof window.samplePrint === 'function');
  const sample = () => frame.evaluate(() => window.samplePrint());
  const expectMotion = async before => {
    const deadline = Date.now() + 15_000;
    // Await each observation explicitly. waitForFunction treats a pending
    // promise as truthy even when it later resolves to false.
    while (true) {
      const now = await sample();
      // Two millimetres rules out the tiny settling motion of an idle machine.
      const distance = Math.hypot(...now.xyz.map((x, i) => x - before.xyz[i]));
      if (!now.paused && now.time > before.time && distance > 0.002) return;
      if (Date.now() >= deadline) assert.fail(`Print head did not move: ${JSON.stringify({ before, now })}`);
      await page.waitForTimeout(100);
    }
  };
  const checkTheme = async id => {
    await frame.waitForFunction(value => document.documentElement.dataset.theme === value, id);
    assert.equal(await sim.locator('#colorTheme').inputValue(), id);
    const swatches = await frame.evaluate(() => {
      const labels = document.querySelectorAll('#presetMachinesList label');
      return Object.fromEntries([...labels].map(label => {
        const color = getComputedStyle(label.querySelector('.sim-machines-option-color')).backgroundColor;
        return [label.dataset.sourceKey, color];
      }));
    });
    for (const [file, shades] of Object.entries(PRESET_COLORS)) {
      const hex = id === 'hangprinter' ? shades.light : shades.dark;
      const rgb = hex.slice(1).match(/../g).map(value => parseInt(value, 16));
      assert.equal(swatches[file], `rgb(${rgb.join(', ')})`, file);
    }
    assert.equal(await page.evaluate(() => localStorage.getItem('hp-sim-3d.colorTheme')), 'nord');
  };
  await checkTheme('hangprinter');
  assert.equal(await sim.locator('#colorTheme option:checked').textContent(), 'hangprinter.org');
  assert.equal((await host.boundingBox()).width, (await page.locator('.project-gallery').boundingBox()).width);

  const initialY = await scroll();
  await page.mouse.move(600, 400);
  await page.mouse.wheel(0, 120);
  await page.waitForFunction(y => scrollY > y, initialY);
  await center();
  // Pointing at the idle simulator shows the hint, and the first click both
  // activates it and reaches the control underneath.
  const hint = host.locator('.activate-hint');
  const toggle = await sim.locator('#printToggle').boundingBox();
  await page.mouse.move(toggle.x + toggle.width / 2, toggle.y + toggle.height / 2);
  await hint.evaluate(el => new Promise(resolve => {
    const check = () => getComputedStyle(el).opacity === '1' ? resolve() : requestAnimationFrame(check);
    check();
  }));
  await page.mouse.click(toggle.x + toggle.width / 2, toggle.y + toggle.height / 2);
  await sim.locator('#printToggle[aria-expanded="true"]').waitFor({ state: 'attached' });
  assert.equal(await activate.isVisible(), false);
  await sim.locator('#printToggle').click();
  await sim.locator('#printToggle[aria-expanded="false"]').waitFor({ state: 'attached' });
  await host.hover();
  await frame.evaluate(() => document.addEventListener('wheel', e => { window.zoomed = e.defaultPrevented; }, { once: true }));
  const activeY = await scroll();
  await page.mouse.wheel(0, -100);
  await frame.waitForFunction(() => window.zoomed);
  assert.equal(await scroll(), activeY);
  const pause = sim.locator('#pauseBtn');
  const printLogo = async () => {
    await sim.locator('#printToggle').click();
    await sim.locator('#printLogoBtn').click();
  };
  const theme = page.locator('.theme-toggle');
  const expectPauseLabel = label => pause.filter({ hasText: label }).waitFor({ state: 'attached' });
  await expectPauseLabel('Start');
  const initial = await sample();
  assert.equal(initial.xyz[2], 0.25, 'homepage HP4 carriage should clear the bed');
  await pause.click();
  await expectPauseLabel('Pause');
  await page.emulateMedia({ colorScheme: 'dark' });
  await checkTheme('graphite');
  await theme.click();
  await checkTheme('hangprinter');
  assert.equal(await activate.isVisible(), false);
  await printLogo();
  await expectMotion(initial);
  await theme.click();
  await checkTheme('graphite');
  assert.equal(await activate.isVisible(), false);
  await expectMotion(await sample());
  await pause.click();
  await expectPauseLabel('Resume');
  const stopped = await sample();
  assert.equal(stopped.paused, true);
  await page.waitForTimeout(300);
  assert.deepEqual(await sample(), stopped);
  await pause.click();
  await expectMotion(stopped);
  await page.evaluate(() => window.scrollTo(0, document.body.scrollHeight));
  await activate.waitFor();
  await expectPauseLabel('Resume');
  const offscreen = await sample();
  await center();
  assert.deepEqual(await sample(), offscreen);
  await activate.click();
  await expectPauseLabel('Pause');
  await expectMotion(offscreen);
  await sim.locator('#resetBtn').click();
  await expectPauseLabel('Start');
  assert.deepEqual(await sample(), initial);
  await printLogo();
  await expectMotion(initial);
  await pause.click();
  await expectPauseLabel('Resume');
  await page.keyboard.press('Escape');
  await activate.waitFor();

  await checkTheme('graphite');
  await activate.focus();
  await page.keyboard.press('Enter');
  await expectPauseLabel('Resume');
  const fullscreen = sim.locator('#fullscreenBtn');
  await fullscreen.click();
  await page.waitForFunction(() => document.fullscreenElement);
  await fullscreen.click();
  await page.waitForFunction(() => !document.fullscreenElement);
  await host.locator('.leave-simulator').click();

  await theme.click();
  await checkTheme('hangprinter');
  await page.setViewportSize({ width: 390, height: 820 });
  await center();
  assert.ok(await fullscreen.isVisible());
  const cdp = await page.context().newCDPSession(page);
  const swipe = async () => {
    const dispatch = (type, y) => cdp.send('Input.dispatchTouchEvent', {
      type, touchPoints: y ? [{ x: 105, y, id: 1 }] : [],
    });
    await dispatch('touchStart', 440);
    await dispatch('touchMove', 390);
    await dispatch('touchMove', 340);
    await dispatch('touchEnd');
  };
  const before = await scroll();
  await swipe();
  await page.waitForFunction(y => scrollY > y, before);
  await activate.tap();
  await host.locator('.leave-simulator').waitFor();
  await center();
  const after = await scroll();
  await frame.evaluate(() => document.addEventListener('pointerdown', e => {
    window.touchHandled = e.target.id === 'myCanvas' && e.defaultPrevented;
  }, { once: true }));
  await swipe();
  await frame.waitForFunction(() => window.touchHandled);
  assert.equal(await scroll(), after);
  await page.touchscreen.tap(6, 390);
  await activate.waitFor();

  await page.goto(url + 'FAQ/');
  await page.locator('html[data-theme="light"]').waitFor();
  assert.deepEqual(errors, []);
});
