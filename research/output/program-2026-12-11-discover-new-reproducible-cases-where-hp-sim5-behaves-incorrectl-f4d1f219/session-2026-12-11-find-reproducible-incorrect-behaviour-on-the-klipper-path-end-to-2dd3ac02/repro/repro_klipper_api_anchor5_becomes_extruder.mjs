// Finding: on the live Klipper path, stepper_e..stepper_h (anchors 5-8) are mapped to
// simulator axes E,F,G,H. E is the extruder; F,G,H do not exist. The 5th anchor's steps
// become filament extrusion, its M569.3 reply is nan and its M569.4 torque is dropped.
// The .serial upload path of the SAME Klipper job maps the same stepper to spool I.
//
// usage: node repro_klipper_api_anchor5_becomes_extruder.mjs   (about 15 s)
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { REPO, playApi, playSerial, catalogAxes, STEP_ANGLE_RAD } from './_klipper_paths.mjs';

const HERE = path.dirname(new URL(import.meta.url).pathname);
const EVID = path.resolve(HERE, '../evidence');
const PY = path.join(REPO, '.venv/bin/python');
fs.mkdirSync(EVID, { recursive: true });

let fail = false;
const report = {};
const check = (ok, msg) => { console.log(`${ok ? 'PASS' : 'FAIL'}: ${msg}`); if (!ok) fail = true; };

const sceneSpools = (scene) => [...fs.readFileSync(path.join(REPO, scene), 'utf8').matchAll(/def Circle "Spool([A-Z])"/g)].map((m) => m[1]);

for (const [name, cfg, scene] of [
  ['hp5', 'public/klipper/hp5/printer-hp5-linux-mcu.cfg', 'public/usd_scenes/hp5.usda'],
  ['copacabana', 'public/klipper/copacabana/printer-copacabana-linux-mcu.cfg', 'public/usd_scenes/copacabana.usda'],
]) {
  const out = fs.mkdtempSync(path.join(os.tmpdir(), 'fh-k5-'));
  try {
    // Real Klippy (batch mode) plans G1 Z30; every anchor line changes length.
    execFileSync(PY, [path.join(HERE, '_klippy.py'), cfg, 'G1 Z30 F3000\\nM400', out], { stdio: ['ignore', 'ignore', 'inherit'] });
    const batches = JSON.parse(fs.readFileSync(path.join(out, 'batches.json'), 'utf8'));
    const klipperSteps = Object.fromEntries(Object.entries(batches).map(([s, bs]) => [s, bs.reduce((n, b) => n + b.data.reduce((m, d) => m + d[1], 0), 0)]));
    const api = playApi(batches);
    const serial = await playSerial(path.join(out, 'out.serial'));
    const catalog = catalogAxes(path.join(REPO, cfg));
    const spools = sceneSpools(scene);
    report[name] = { klipperSteps, spools, catalog, api, serial };
    console.log(`\n== ${name}: scene spools ${spools.join('')}; Klipper steps ${JSON.stringify(klipperSteps)}`);
    const anchorSteppers = Object.keys(catalog).filter((s) => s.startsWith('stepper_'));
    anchorSteppers.forEach((stepper, i) => {
      const spool = spools[i];
      const expected = klipperSteps[stepper] * STEP_ANGLE_RAD;
      const a = api.angles[spool] ?? 0;
      const s = serial.angles[spool] ?? 0;
      check(Math.abs(s - expected) < 1e-9, `${name} ${stepper} -> spool ${spool} via .serial upload: ${s.toFixed(4)} rad (expected ${expected.toFixed(4)})`);
      check(Math.abs(a - expected) < 1e-9, `${name} ${stepper} -> spool ${spool} via live API: ${a.toFixed(4)} rad (expected ${expected.toFixed(4)}); bridge maps ${stepper} to axis '${catalog[stepper].axis}'`);
    });
    check(Math.abs(api.extrusion) < 1e-9, `${name} live API extrusion for a move with no E: ${api.extrusion.toFixed(3)} mm (expected 0)`);
  } finally {
    fs.rmSync(out, { recursive: true, force: true });
  }
}

// What the simulator does with axis 'E' for encoder (M569.3 P44.0) and torque (M569.4 P44.0).
{
  const { createHeadlessWorld } = await import(path.join(REPO, 'hp-sim-3d/app/headlessWorld.js'));
  const { createExternalCommandController } = await import(path.join(REPO, 'hp-sim-3d/app/externalCommandSocket.js'));
  const { StepperMotorComponent } = await import(path.join(REPO, 'hp-sim-3d/app/hangprinter_stepper_motor.js'));
  const { world, remote } = createHeadlessWorld(fs.readFileSync(path.join(REPO, 'public/usd_scenes/hp5.usda'), 'utf8'), { lineLayeringEnabled: false });
  class Sock { static OPEN = 1; readyState = 1; addEventListener() {} send() {} }
  const controller = createExternalCommandController({ world, url: 'ws://x', WebSocketCtor: Sock,
    commands: { getRemoteSystem: () => remote, pushExternalCommands(b) { b.forEach((c) => remote.addCommand(c)); return true; }, handleUserReset() { return false; }, applyTimeScaleChange() {} },
    runtime: { resume() {} }, logger: { info() {}, log() {}, warn() {} } });
  controller.connect();
  const axis = report.hp5.catalog.stepper_e.axis; // what the bridge sends for P44.0
  const replies = await controller.handlePayload({ type: 'encoder_request', requestId: 1, axes: [axis, 'I'] });
  const enc = replies.find((m) => m.type === 'encoder_response').anglesDeg;
  check(Number.isFinite(enc[0]), `M569.3 P44.0 -> simulator axis '${axis}' encoder: ${enc[0]} (spool I reads ${enc[1]})`);
  // Torque command exactly as klipperTerminalBridge broadcasts it for "M569.4 P44.0 T10".
  await controller.handlePayload({ type: 'command', command: { type: 'SetTorqueMode', axis, driver: '44.0', torqueNm: -0.3, timestamp: 0 } });
  world.update(0.002);
  const iMotor = world.getComponent([remote.axisToEntity.I].flat()[0], StepperMotorComponent);
  check(iMotor.torqueMode === true, `M569.4 P44.0 -> SetTorqueMode axis '${axis}': spool I torqueMode=${iMotor.torqueMode}`);
  report.hp5.sim = { encoderReplyForBridgeAxis: enc[0], spoolIEncoderDeg: enc[1], spoolITorqueMode: iMotor.torqueMode };
}

// Autocal's per-anchor raw moves (G1 H2 <axis>) as the Klipper bridge rewrites them.
// Axis lists from autocal/control/behaviors/sweep_data_collection.mjs (anchor i <-> axes[i]).
{
  const { createKlipperTerminalBridge } = await import(path.join(REPO, 'integrations/klipper/klipperTerminalBridge.js'));
  const AXES = ['X', 'Y', 'Z', 'U', 'V', 'W', 'A', 'B'];
  report.rewrite = {};
  for (const [name, cfg, n] of [['hp5', 'public/klipper/hp5/printer-hp5-linux-mcu.cfg', 5],
    ['cubecorners', 'public/klipper/cubecorners/printer-cubecorners-linux-mcu.cfg', 8]]) {
    const bridge = createKlipperTerminalBridge({ client: {}, wsPort: 0, quiet: true, configPath: path.join(REPO, cfg) });
    const anchors = Object.keys(catalogAxes(path.join(REPO, cfg))).filter((s) => s.startsWith('stepper_'));
    for (let i = 0; i < n; i++) {
      const line = `G1 H2 ${AXES[i]}5 F600`;
      const out = bridge.rewriteGcodeLine(line);
      const got = /STEPPER=(\S+)/.exec(out)?.[1] ?? `(unrewritten: ${out})`;
      report.rewrite[`${name} ${line}`] = got;
      check(got === anchors[i], `${name} Autocal anchor ${i + 1} '${line}' -> ${got} (expected ${anchors[i]})`);
    }
    bridge.close();
  }
}

fs.writeFileSync(path.join(EVID, 'klipper_api_anchor5_becomes_extruder.json'), JSON.stringify(report, null, 1));
console.log(fail ? '\nFAIL' : '\nPASS');
process.exit(fail ? 1 : 0);
