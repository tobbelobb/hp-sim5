// Run with node --test tests/homepage-simulator-browser.mjs.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';
import { executablePath } from 'puppeteer';
import { createServer } from 'vite';

test('homepage scrolling, simulator activation and site themes', { timeout: 90_000 }, async t => {
  const root = fileURLToPath(new URL('../', import.meta.url));
  const server = await createServer({ root, logLevel: 'error', server: { host: '127.0.0.1', port: 0 } });
  t.after(() => server.close());
  await server.listen();
  const browser = await chromium.launch({
    executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE || executablePath(),
    args: ['--enable-unsafe-swiftshader'],
  });
  t.after(() => browser.close());
  const page = await browser.newPage({
    viewport: { width: 1360, height: 900 }, hasTouch: true, colorScheme: 'light', reducedMotion: 'reduce',
  });
  page.setDefaultTimeout(15_000);
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.route('**/*', route => {
    const req = route.request();
    if (new URL(req.url()).hostname !== '127.0.0.1' || req.resourceType() === 'image' || req.url().endsWith('.mp4')) {
      return route.abort();
    }
    return route.continue();
  });
  const url = `http://127.0.0.1:${server.httpServer.address().port}/hp-sim5/hangprinter-org/`;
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
  const checkTheme = async id => {
    await frame.waitForFunction(value => document.documentElement.dataset.theme === value, id);
    assert.equal(await sim.locator('#colorTheme').inputValue(), id);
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
  await activate.click();
  await frame.evaluate(() => document.addEventListener('wheel', e => { window.zoomed = e.defaultPrevented; }, { once: true }));
  const activeY = await scroll();
  await page.mouse.wheel(0, -100);
  await frame.waitForFunction(() => window.zoomed);
  assert.equal(await scroll(), activeY);
  const pause = sim.locator('#pauseBtn');
  const expectPauseLabel = label => pause.filter({ hasText: label }).waitFor({ state: 'attached' });
  await expectPauseLabel('Start');
  await pause.click();
  await expectPauseLabel('Pause');
  await page.evaluate(() => window.scrollTo(0, document.body.scrollHeight));
  await activate.waitFor();
  await expectPauseLabel('Resume');
  await center();
  await activate.click();
  await expectPauseLabel('Pause');
  await pause.click();
  await expectPauseLabel('Resume');
  await page.keyboard.press('Escape');
  await activate.waitFor();

  await page.emulateMedia({ colorScheme: 'dark' });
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

  await page.locator('.theme-toggle').click();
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
