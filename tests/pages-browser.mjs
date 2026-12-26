// Test the actual production files, either in dist or on the published site.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { chromium } from 'playwright';
import { executablePath } from 'puppeteer';
import { preview } from 'vite';

test('Pages serves a playable compressed print, both demos and the dashboard', { timeout: 120_000 }, async t => {
  let base = process.env.PAGES_URL;
  if (!base) {
    const server = await preview({
      configFile: false, base: '/hp-sim5/', appType: 'mpa', logLevel: 'error',
      preview: { host: '127.0.0.1', port: 0 },
    });
    t.after(() => server.httpServer.close());
    base = `http://127.0.0.1:${server.httpServer.address().port}/hp-sim5/`;
  }
  const browser = await chromium.launch({
    executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE || await executablePath(),
    args: ['--enable-unsafe-swiftshader'],
  });
  t.after(() => browser.close());
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  page.setDefaultTimeout(30_000);
  const errors = [];
  page.on('pageerror', e => errors.push(e.message));
  page.on('response', r => {
    if (r.url().startsWith(base) && r.status() >= 400) errors.push(`${r.status()} ${r.url()}`);
  });
  t.after(() => assert.deepEqual(errors, []));
  const visit = async path => {
    const response = await page.goto(new URL(path, base).href);
    assert.ok(response.ok(), `${path}: ${response.status()}`);
  };

  await visit('hp-sim-3d/');
  await page.locator('#machinesCurrent').filter({ hasText: 'Hangprinter version 4' }).waitFor();
  const can = page.waitForResponse(/draw_squares_bigger_hp4_w_line_layers\.can\.gz$/);
  await page.locator('#printBtn').click();
  assert.ok((await can).ok());
  await page.locator('#finishAsapBtn').click();
  await page.waitForFunction(() => document.getElementById('asapProgress').value > 0);
  await visit('example_apps/js/flipper/');
  await page.locator('#stepBtn').click();
  await page.locator('#pauseBtn').click();
  await page.waitForFunction(() => document.getElementById('pauseBtn').textContent !== 'Start');
  await visit('hp4-autocal-bias/');
  await page.locator('#rigCanvas').waitFor();
  await visit('physics/dashboard.html');
  await page.waitForURL(new URL('physics/', base).href);
  await page.getByText('Phenomenon inventory', { exact: false }).first().waitFor({ state: 'attached' });
});
