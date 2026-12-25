// Run with node --test tests/homepage-video-browser.mjs using Chrome with H.264 playback.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { createReadStream, existsSync, statSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';
import { executablePath } from 'puppeteer';
import { preview } from 'vite';

const root = fileURLToPath(new URL('../../hangprinter-org/', import.meta.url));
const images = root + 'images/';
const file = images + '2_everyday-use.mp4';
// The sibling website repository owns the films, see human_docs/film.md.
const missing = ['hp5r.mp4', 'where-the-lines-meet.mp4', 'makers.mp4'].filter(name => !existsSync(images + name));
const skip = missing.length > 0 && `put ${missing.join(', ')} in ../hangprinter-org/images first, see human_docs/film.md`;

test('homepage films take turns playing and the intro resumes after a dropped stream', { skip, timeout: 60_000 }, async t => {
  let stream;
  let downloads = 0;
  let failDownload = false;
  let failStartup = false;
  const clips = [];
  const server = await preview({
    configFile: false, build: { outDir: root }, appType: 'mpa', logLevel: 'error', preview: { host: '127.0.0.1', port: 0 },
    plugins: [{
      name: 'interrupt-video',
      configurePreviewServer(server) {
        server.middlewares.use((request, response, next) => {
          if (!request.url.endsWith('.mp4')) return next();
          if (!request.url.includes('2_everyday-use')) {
            clips.push(request.url);
            return next();
          }
          // Mirror the production host's 200 response even when the browser asks for a range.
          const media = request.headers['sec-fetch-dest'] === 'video';
          if (!media) downloads++;
          if (media ? failStartup : failDownload) {
            response.writeHead(503).end();
            return;
          }
          response.writeHead(200, {
            'Content-Type': 'video/mp4', 'Content-Length': statSync(file).size, 'Cache-Control': 'no-store',
          });
          if (media) {
            stream = response;
            createReadStream(file, { end: 2_000_000 }).pipe(response, { end: false });
          } else {
            createReadStream(file).pipe(response);
          }
        });
      },
    }],
  });
  t.after(() => server.close());
  const browser = await chromium.launch({ executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE || await executablePath() });
  t.after(() => browser.close());
  const page = await browser.newPage({ viewport: { width: 900, height: 720 } });
  page.setDefaultTimeout(22_000);
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.route('**/*', route => {
    const req = route.request();
    if (new URL(req.url()).hostname !== '127.0.0.1' || req.resourceType() === 'image' || req.url().endsWith('/hp-sim-3d/')) return route.abort();
    return route.continue();
  });
  const url = `http://127.0.0.1:${server.httpServer.address().port}/`;
  const hero = page.locator('#FrontPageMain video');
  const playIntro = page.getByRole('button', { name: 'Play Intro' });
  const playing = () => page.waitForFunction(() => document.querySelector('#FrontPageMain video').currentTime > 0.6);
  const recovered = () => page.waitForFunction(() => {
    const video = document.querySelector('#FrontPageMain video');
    return video.src.startsWith('blob:') && !video.paused && !video.seeking && video.currentTime > 0.6;
  });
  await page.goto(url, { waitUntil: 'domcontentloaded' });
  await playIntro.waitFor();
  assert.equal(stream, undefined);
  assert.equal(await hero.evaluate(video => video.paused && !video.controls && video.currentTime === 0), true);
  await playIntro.click();
  await playing();
  assert.equal(await playIntro.isVisible(), false);
  assert.equal(await hero.evaluate(video => video.controls && !video.muted && video.currentTime < 5), true);
  assert.deepEqual(clips, []);
  stream.destroy();
  await page.waitForFunction(() => {
    const video = document.querySelector('#FrontPageMain video');
    return video.currentTime > 0 && video.readyState < video.HAVE_FUTURE_DATA;
  });
  const position = await hero.evaluate(video => video.currentTime);
  await recovered();
  assert.ok(await hero.evaluate(video => video.currentTime) >= position);
  assert.equal(downloads, 1);
  assert.equal(await page.locator('#videoRecovery').isVisible(), false);
  await page.locator('video[loop]').first().scrollIntoViewIfNeeded();
  await page.waitForFunction(() => document.querySelector('video[loop]').currentTime > 0);
  assert.ok(clips.length > 0 && clips.length < 8);

  const films = page.locator('.simulation-film video');
  assert.deepEqual(await films.evaluateAll(items => items.map(v => v.id)), ['hp5r', 'where-the-lines-meet', 'makers']);
  assert.ok(await films.evaluateAll(items => items.every(v => v.preload === 'none' && v.paused)));
  assert.ok(!clips.some(url => /hp5r|where-the-lines-meet|makers/.test(url)));
  const playFilm = async id => {
    const start = await page.locator(`#${id}`).evaluate(video => video.currentTime);
    await page.locator(`.film-play[aria-controls="${id}"]`).click();
    await page.waitForFunction(({ id, start }) => {
      const current = document.getElementById(id);
      return !current.paused && !current.muted && current.currentTime > start + 0.1;
    }, { id, start });
    assert.equal(await page.locator('video:not([loop])').evaluateAll(items =>
      items.filter(v => !v.paused).length), 1);
  };
  await playFilm('hp5r');
  await page.setViewportSize({ width: 390, height: 844 });
  await playFilm('where-the-lines-meet');
  const makers = page.locator('#what-if + .simulation-film + .simulation-film #makers');
  assert.equal(await makers.count(), 1);
  assert.ok(!clips.some(url => url.includes('makers.mp4')));
  await playFilm('makers');
  assert.deepEqual(await makers.evaluate(v => [v.videoWidth, v.videoHeight, v.duration]), [1280, 720, 130]);
  const captions = makers.locator('track[kind="captions"][srclang="en"]');
  await captions.evaluate(el => { el.track.mode = 'showing'; });
  await page.waitForFunction(() => document.querySelector('#makers track').readyState === 2);
  assert.ok(await captions.evaluate(el => el.track.cues.length > 0 && el.track.cues[0].startTime === 0));
  const box = await makers.boundingBox();
  assert.ok(box.width <= 390 && Math.abs(box.width / box.height - 16 / 9) < 0.01);
  await playFilm('hp5r');
  await page.setViewportSize({ width: 900, height: 720 });
  await hero.evaluate(video => video.play());
  assert.ok(await films.evaluateAll(items => items.every(v => v.paused)));

  failDownload = true;
  failStartup = true;
  await page.emulateMedia({ reducedMotion: 'reduce' });
  await page.goto(url, { waitUntil: 'load' });
  assert.equal(await hero.evaluate(video => video.paused), true);
  await playIntro.click();
  const retry = page.getByRole('button', { name: 'Retry' });
  await retry.waitFor();
  assert.equal(downloads, 2);
  failDownload = false;
  await retry.click();
  await recovered();
  assert.equal(downloads, 3);

  // A deliberate pause must survive even if the buffer runs out.
  failStartup = false;
  await page.clock.install();
  await page.goto(url, { waitUntil: 'load' });
  await playIntro.click();
  await playing();
  await hero.evaluate(video => video.pause());
  stream.destroy();
  await page.clock.fastForward(12_000);
  assert.equal(await hero.evaluate(video => video.paused), true);
  assert.equal(downloads, 3);
  assert.deepEqual(errors, []);
});
