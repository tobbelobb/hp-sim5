import { EventEmitter } from 'node:events';
import { rrdPreviewPlugin } from '../../scripts/rrd_preview_middleware.mjs';

function makeHandler() {
  let middleware;
  const plugin = rrdPreviewPlugin(process.cwd());
  plugin.configureServer({
    middlewares: {
      use(route, fn) {
        expect(route).toBe('/hp-sim5/preview-print-rrd');
        middleware = fn;
      },
    },
  });
  return middleware;
}

function invoke(middleware, { method = 'POST', remoteAddress = '127.0.0.1', headers = {} } = {}) {
  const req = new EventEmitter();
  req.method = method;
  req.socket = { remoteAddress };
  req.headers = {
    host: 'localhost:5173',
    origin: 'http://localhost:5173',
    'content-type': 'application/x-rerun',
    'content-length': '16',
    ...headers,
  };
  const res = new EventEmitter();
  res.destroyed = false;
  let status = null;
  let body = '';
  res.writeHead = (code) => { status = code; };
  res.end = (chunk = '') => { body += chunk.toString(); };
  return middleware(req, res).then(() => ({ status, body }));
}

describe('rrdPreviewPlugin middleware guards', () => {
  test('rejects non-POST, foreign origin, non-loopback client and wrong content-type with 403', async () => {
    const middleware = makeHandler();
    expect((await invoke(middleware, { method: 'GET' })).status).toBe(403);
    expect((await invoke(middleware, { remoteAddress: '10.0.0.5' })).status).toBe(403);
    expect((await invoke(middleware, { headers: { origin: 'http://evil.example' } })).status).toBe(403);
    expect((await invoke(middleware, { headers: { 'content-type': 'application/json' } })).status).toBe(403);
  });

  test('rejects empty or oversized payloads with 413', async () => {
    const middleware = makeHandler();
    expect((await invoke(middleware, { headers: { 'content-length': '0' } })).status).toBe(413);
    expect((await invoke(middleware, { headers: { 'content-length': String(5 * 1024 ** 3) } })).status).toBe(413);
  });
});
