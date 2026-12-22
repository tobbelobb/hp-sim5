// Confirms the findings once in headless Chrome against the unmodified app (Vite on a free port).
import { chromium } from 'playwright';
import { createServer } from 'vite';
import { fileURLToPath } from 'node:url';
const root = fileURLToPath(new URL('../../../../../', import.meta.url));
const server = await createServer({ root, logLevel: 'error', cacheDir: '/tmp/hpui/vite', server: { host: '127.0.0.1', port: 0, watch: null } });
await server.listen();
const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', args: ['--enable-unsafe-swiftshader', '--no-sandbox'] });
const out = (label, value) => console.log(label, JSON.stringify(value));
try {
  const page = await browser.newPage({ viewport: { width: 1000, height: 700 } });
  page.setDefaultTimeout(60_000);
  page.on('pageerror', (e) => console.log('pageerror', e.message));
  page.on('console', (m) => { if (['warning', 'error'].includes(m.type()) && /hp-sim-3d/.test(m.text())) console.log('console', m.text().slice(0, 200)); });
  await page.goto(`http://127.0.0.1:${server.httpServer.address().port}/hp-sim5/hp-sim-3d/`);
  await page.locator('#machinesCurrent').filter({ hasText: 'version 4' }).waitFor();
  await page.evaluate(async () => {
    const { InputSystem } = await import('/hp-sim5/hp-sim-3d/app/hangprinter_input.js');
    const { ExtruderComponent } = await import('/hp-sim5/hp-sim-3d/app/hangprinter_extruder.js');
    const { PositionComponent, RigidBodyMemberComponent } = await import('/hp-sim5/src/js/cable_joints_3d/ecs.js');
    const { SpoolTagComponent } = await import('/hp-sim5/hp-sim-3d/app/hangprinter_spools.js');
    const update = InputSystem.prototype.update;
    InputSystem.prototype.update = function (world, dt) { window.hp = { world, input: this }; return update.call(this, world, dt); };
    window.probe = () => {
      const { world, input } = window.hp, r = world.getResource('renderSystem');
      const ext = world.getComponent(world.query([ExtruderComponent])[0], ExtruderComponent);
      return { t: world.getResource('researchClock').time, tip: { ...ext.tipPos }, events: ext.extrusions.length, paused: world.getResource('pauseState').paused,
        scale: world.getResource('timeScale'), queue: world.systems.find((s) => s.getQueueLength).getQueueLength(), replay: Boolean(r.replayWorld),
        replayEvents: r.replayWorld?.visibleExtrusions ?? null, trace: r.positionTracePoints.length, grabbing: Boolean(input.grabSpring),
        clock: document.getElementById('replayClock').textContent, pauseBtn: document.getElementById('pauseBtn').textContent,
        asap: !document.getElementById('asapStatus').classList.contains('sim-hidden'), printing: document.getElementById('printBtn').disabled };
    };
    // Screen position of the grabbable spool nearest the canvas centre.
    window.spool = () => {
      const { world, input } = window.hp, { camera } = world.getResource('renderSystem'), b = input.canvas.getBoundingClientRect();
      return world.query([SpoolTagComponent, PositionComponent]).map((id) => {
        const { x, y, z } = world.getComponent(id, PositionComponent).pos, p = camera.position.clone().set(x, y, z).project(camera);
        return { x: b.left + b.width * (1 + p.x) / 2, y: b.top + b.height * (1 - p.y) / 2, d: Math.hypot(p.x, p.y) };
      }).sort((a, c) => a.d - c.d)[0];
    };
  });
  const probe = () => page.evaluate(() => window.probe());
  const print = async () => { await page.locator('#printBtn').click(); await page.waitForFunction(() => window.hp && window.probe().printing && window.probe().t > 0.5); };
  const finish = async () => { await page.locator('#finishAsapBtn').click(); await page.waitForFunction(() => !window.probe().printing, null, { timeout: 200_000 }); };
  const setKeep = (on) => page.evaluate((v) => { document.getElementById('keepReplay').checked = v; }, on);

  await setKeep(true);
  if (!process.argv.includes('--skip-replay')) {
    await print();
    const s = await page.evaluate(() => window.spool());
    await page.mouse.move(s.x, s.y); await page.mouse.down();
    out('A pressed on the machine', { grabbing: (await probe()).grabbing, t: (await probe()).t });
    await page.mouse.up();
    await finish();
    out('A job finished', await probe());
    await page.locator('#replayTime').focus(); await page.keyboard.press('End'); await page.keyboard.press('ArrowLeft'); await page.keyboard.press('End');
    out('A replay at its end', await probe());
    await page.locator('#replayLive').click();
    await page.locator('#pauseBtn').click();

    await page.locator('#replayTime').focus(); await page.keyboard.press('ArrowLeft');
    out('B replay open, live machine paused', await probe());
    const q = await page.evaluate(() => window.spool());
    await page.mouse.move(q.x, q.y); await page.mouse.down(); await page.mouse.move(q.x + 60, q.y - 40, { steps: 4 });
    await page.waitForTimeout(2000);
    out('B dragging in the replay for 2 s', await probe());
    await page.mouse.up();
    await page.locator('#replayLive').click();
    out('B after Exit replay', await probe());
    await page.locator('#resetBtn').click();
  }
  await setKeep(false);
  await print();
  await page.locator('#positionTraceBtn').click();
  await page.waitForTimeout(3000);
  out('C trace before zoom', await probe());
  await page.locator('#pauseBtn').click();
  await page.mouse.move(500, 350); await page.mouse.wheel(0, -120); await page.waitForTimeout(300);
  out('C trace after one wheel notch (paused)', await probe());
  await page.locator('#pauseBtn').click();

  await page.evaluate(() => window.addEventListener('keydown', (e) => { window.lastKey = { key: e.key, ctrl: e.ctrlKey, prevented: e.defaultPrevented }; }));
  await page.locator('#myCanvas').focus();
  const before = await probe();
  await page.keyboard.press('Control+r');
  out('D Ctrl+R', { key: await page.evaluate(() => window.lastKey), before: { t: before.t, printing: before.printing }, after: { t: (await probe()).t, printing: (await probe()).printing } });

  await print();
  await page.locator('#finishAsapBtn').click();
  await page.waitForTimeout(1500);
  out('E Finish ASAP running', await probe());
  await page.evaluate(() => { const now = performance.now.bind(performance); performance.now = () => now() + 601_000; });
  await page.waitForTimeout(500);
  const e1 = await probe();
  out('E ten minutes of wall time later', e1);
  await page.waitForTimeout(3000);
  out('E simulated seconds per wall second afterwards', ((await probe()).t - e1.t) / 3);
} finally { await browser.close(); await server.close(); }
