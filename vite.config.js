// vite.config.js
import { defineConfig } from 'vite';
import { resolve, join } from 'path';
import { promises as fs } from 'fs';
import { rrdPreviewPlugin } from './scripts/rrd_preview_middleware.mjs';
import fg from 'fast-glob';


const rootRedirectPlugin = () => {
  const redirectPaths = new Set(['/', '/hp-sim5', '/hp-sim5/']);

  const redirect = (server) => {
    server.middlewares.use((req, res, next) => {
      if (!redirectPaths.has(new URL(req.url || '/', 'http://localhost').pathname)) {
        return next();
      }

      res.writeHead(302, {
        Location: '/hp-sim5/hp-sim-3d/',
      });
      res.end();
    });
  };

  return {
    name: 'root-redirect',
    configureServer: redirect,
    configurePreviewServer: redirect,
  };
};

export default defineConfig(async () => {
  const pages = await fg('**/*.html', {
    ignore: [
      'node_modules/**',
      'output/**',
      'ai_docs/externally_captured_reference_data/**',
      'attic/**',
      'dist/**',
      'dist-hangprinter-org/**',
      'RRF/**',
      '**/.venv/**',
      '**/RRF/**',
      '**/build/**',
      '**/dist/**',
      '**/*.o',
      '**/__pycache__/**',
    ],
  });
  const inputs = pages.reduce((o, p) => { o[p] = resolve(__dirname, p); return o; }, {});

  // Switch between 'require-corp' and 'credentialless' if you want to test both behaviors
  const COEP = process.env.VITE_COEP || 'require-corp';
  const commonHeaders = {
    'Cross-Origin-Opener-Policy': 'same-origin',
    'Cross-Origin-Embedder-Policy': COEP,
  };
  const skipIsolation = [/^\/hp-sim5\/hangprinter-org\//];
  const applyHeaders = (req, res) => {
    const path = req.url || '';
    if (skipIsolation.some((re) => re.test(path))) return;
    for (const [k, v] of Object.entries(commonHeaders)) res.setHeader(k, v);
  };

  const coiHeadersPlugin = () => ({
    name: 'coi-headers',
    configureServer(server) {
      server.middlewares.use((req, res, next) => {
        applyHeaders(req, res);
        next();
      });
    },
    configurePreviewServer(server) {
      server.middlewares.use((req, res, next) => {
        applyHeaders(req, res);
        next();
      });
    },
  });

  const copyHangprinterExtrasPlugin = () => ({
    name: 'copy-hangprinter-extras',
    closeBundle: async () => {
      const srcRoot = resolve(__dirname, 'hangprinter-org');
      const distRoot = resolve(__dirname, 'dist/hangprinter-org');
      const mediaDirs = await fg('**/media', {
        cwd: srcRoot,
        onlyDirectories: true,
      });
      await Promise.all(mediaDirs.map(async (dir) => {
        const from = join(srcRoot, dir);
        const to = join(distRoot, dir);
        await fs.mkdir(to, { recursive: true });
        await fs.cp(from, to, { recursive: true });
      }));

      // hp-sim-3d fetches these config files at runtime to map RRF drivers to axes.
      const rrfConfigSrc = resolve(__dirname, 'RRF/run/vsd/sys');
      const rrfConfigDist = resolve(__dirname, 'dist/RRF/run/vsd/sys');
      const rrfConfigFiles = await fg('config_*.g', { cwd: rrfConfigSrc, onlyFiles: true });
      await fs.mkdir(rrfConfigDist, { recursive: true });
      await Promise.all(rrfConfigFiles.map((file) => (
        fs.copyFile(join(rrfConfigSrc, file), join(rrfConfigDist, file))
      )));
    },
  });

  return {
    base: '/hp-sim5/',
    // Discover the optional workshop upfront so the first style change
    // cannot trigger a dependency reload halfway through a print.
    optimizeDeps: { include: ['three/addons/geometries/RoundedBoxGeometry.js', 'three/addons/controls/OrbitControls.js'] },
    build: { rollupOptions: { input: inputs } },
    server: {
      watch: {
        ignored: ['**/ai_docs/externally_captured_reference_data/**', '**/output/**', '**/.venv/**', '**/autocal/data/**', '**/RRF/**', '**/klipper/**',
                  '**/attic/**', '**/build/**', '**/__pycache__/**', '**/dist*/**'],
      },
    },
    preview: {},
    plugins: [rrdPreviewPlugin(__dirname), rootRedirectPlugin(), coiHeadersPlugin(), copyHangprinterExtrasPlugin()],
    assetsInclude: [
      '**/*.usda',
      '**/*.usda.txt',
      '**/*.usdc',
      '**/*.gcode',
      '**/*.serial',
      '**/*.txt',
    ],
  };
});
