import { spawn } from 'node:child_process';
import { resolve } from 'node:path';
import { pipeline } from 'node:stream/promises';

// Development only. Never accept a file path or relay requests from another
// site. Stream the selected file to a single local SDK reader at a time.
export function rrdPreviewPlugin(root) {
  let busy = false;
  return {
    name: 'local-rrd-preview',
    configureServer(server) {
      server.middlewares.use('/hp-sim5/preview-print-rrd', async (req, res) => {
        const { host, origin } = req.headers;
        const fail = (status, message) => {
          res.writeHead(status, { 'Content-Type': 'text/plain' });
          res.end(message);
        };
        if (req.method !== 'POST' || !['127.0.0.1', '::1', '::ffff:127.0.0.1'].includes(req.socket.remoteAddress)
            || !/^(localhost|127\.0\.0\.1|\[::1\])(:\d+)?$/.test(host)
            || origin !== 'http://' + host || req.headers['content-type'] !== 'application/x-rerun') {
          return fail(403, 'Use the local simulator to open a recording.');
        }
        const size = Number(req.headers['content-length']);
        if (!(size > 0 && size <= 4 * 1024 ** 3)) return fail(413, 'Select an RRD up to 4 GiB.');
        if (busy) return fail(409, 'Another recording is being read.');
        busy = true;
        const child = spawn(resolve(root, '.venv/bin/python'), ['scripts/preview_print_rrd.py', '-'],
          { cwd: root, timeout: 120000, stdio: ['pipe', 'pipe', 'inherit'] });
        const stop = () => child.kill();
        res.on('close', stop);
        const output = [];
        child.stdout.on('data', chunk => output.push(chunk));
        try {
          const done = new Promise((ok, reject) => {
            child.on('error', reject);
            child.on('close', code => code === 0 ? ok() : reject(new Error('Read failed')));
          });
          await Promise.all([done, pipeline(req, child.stdin)]);
          res.writeHead(200, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' });
          res.end(Buffer.concat(output));
        } catch {
          stop();
          if (!res.destroyed) fail(422, 'Cannot preview this recording. Check for hp-sim-3d tool or effector data and a working local Rerun SDK.');
        } finally {
          res.off('close', stop);
          busy = false;
        }
      });
    },
  };
}
