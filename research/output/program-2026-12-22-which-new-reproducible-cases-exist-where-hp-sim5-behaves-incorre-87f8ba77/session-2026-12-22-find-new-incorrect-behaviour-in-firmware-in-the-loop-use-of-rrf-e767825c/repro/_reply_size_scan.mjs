// Evidence helper: declared versus delivered reply bytes for one extruding line of growing length (raw socket, no bridge).
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import net from 'node:net';
import { createGcodeBridge } from '../../../../../integrations/rrf/rrfSimulatorBridge.mjs';
const vsd = fs.mkdtempSync('/tmp/fwhunt-vsd-'); fs.cpSync('RRF/run/vsd/sys', `${vsd}/sys`, { recursive: true });
fs.appendFileSync(`${vsd}/sys/config_hp4.g`, '\nM109 S200\n');
const port = 18950;
const server = spawn('RRF/build/rrf_simulator', ['--vsd', vsd, '-c', 'sys/config_hp4.g', '--server', '-p', `${port}`], { stdio: 'ignore' });
const post = (body) => new Promise((resolve, reject) => {
  const s = net.connect(port, '127.0.0.1', () => s.write(`POST /machine/code HTTP/1.1\r\nHost: x\r\nContent-Type: text/plain\r\nContent-Length: ${body.length}\r\n\r\n${body}`));
  let text = ''; s.on('data', (d) => { text += d; }); s.on('error', reject); s.on('close', () => resolve(text));
});
try {
  await new Promise((r) => setTimeout(r, 1500));
  for (const l of ['M83', 'G92 X0 Y0 Z0', 'G1 Z50 F6000', 'G1 X-400']) await post(l);
  for (const x of [0, 100, 200, 250, 300, 350, 400]) {
    const text = await post(`G1 X${x} F3000 E10`);
    const [head, ...rest] = text.split('\r\n\r\n');
    const body = rest.join('\r\n\r\n');
    console.log(`${x + 400} mm line: declared ${/Content-Length: (\d+)/.exec(head)?.[1]} bytes, delivered ${body.length}, ${body.split('\n').length} rows`);
    await post('G1 X-400 F18000');
  }
  const terminal = createGcodeBridge({ server: `http://127.0.0.1:${port}`, wsPort: 0, quiet: true });
  await terminal.sendGcodeLine('G1 X400 F3000 E30').then(() => console.log('terminal bridge: accepted'), (e) => console.log(`terminal bridge: threw "${e.message}"`));
  const next = await terminal.sendGcodeLine('M114');
  console.log(`session fault afterwards: ${terminal.motionGuard?.fault?.message ?? 'none'}; next command answered: ${next.reply}`);
  terminal.close();
} finally { server.kill('SIGKILL'); fs.rmSync(vsd, { recursive: true, force: true }); }
process.exit(0);
