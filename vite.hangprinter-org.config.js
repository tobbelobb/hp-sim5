// vite.hangprinter-org.config.js
import { defineConfig, normalizePath } from 'vite';
import { dirname, resolve, join } from 'path';
import { promises as fs } from 'fs';
import { createReadStream, createWriteStream } from 'node:fs';
import { pipeline } from 'node:stream/promises';
import { createGzip } from 'node:zlib';
import fg from 'fast-glob';

export default defineConfig(async ({ command }) => {
  // Vite only emits pages inside its root, so build from the repo root and
  // lift the hangprinter-org pages to the site root afterwards.
  const root = resolve(__dirname, 'hangprinter-org');
  const pages = await fg('**/*.html', {
    cwd: root,
    ignore: ['**/dist/**', '**/.vite/**'],
  });
  const inputs = pages.reduce((o, p) => {
    o[p] = resolve(root, p);
    return o;
  }, { 'hp-sim-3d/index.html': resolve(__dirname, 'hp-sim-3d/index.html') });

  // Copies nested ".../media" folders + slideprinter assets (parity with your main config)
  const copyExtrasPlugin = () => ({
    name: 'copy-hangprinter-org-extras',
    apply: 'build',
    closeBundle: async () => {
      const distRoot = resolve(__dirname, 'dist-hangprinter-org');
      const builtPages = join(distRoot, 'hangprinter-org');
      await fs.cp(builtPages, distRoot, { recursive: true });
      await fs.rm(builtPages, { recursive: true });

      // Copy any "<section>/media/**" dirs that aren’t auto-imported by Vite
      const mediaDirs = await fg('**/media', { cwd: root, onlyDirectories: true });
      await Promise.all(mediaDirs.map(async (dir) => {
        const from = join(root, dir);
        const to = join(distRoot, dir);
        await fs.mkdir(to, { recursive: true });
        await fs.cp(from, to, { recursive: true });
      }));

      // hp-sim-3d fetches the Wasm solver plus the public/ files the machine catalogue
      // names (scenes, preset command streams). Copying all of public/ would push the
      // site past GitLab Pages' 1 GB limit.
      const catalogText = await fs.readFile(resolve(__dirname, 'machines/catalog.json'), 'utf8');
      const publicFiles = new Set(catalogText.match(/public\/[^"]+/g));
      publicFiles.add('public/wasm/cable_solver.wasm');
      await Promise.all([...publicFiles].map(async (file) => {
        const source = resolve(__dirname, file);
        const target = join(distRoot, file.slice('public/'.length));
        if (file.endsWith('.can')) {
          await fs.mkdir(dirname(target), { recursive: true });
          await pipeline(createReadStream(source), createGzip(), createWriteStream(target + '.gz'));
        } else {
          await fs.cp(source, target);
        }
      }));

      // hp-sim-3d fetches these config files at runtime to map RRF drivers to axes.
      const rrfConfigSrc = resolve(__dirname, 'RRF/run/vsd/sys');
      const rrfConfigDist = resolve(distRoot, 'RRF/run/vsd/sys');
      const rrfConfigFiles = await fg('config_*.g', { cwd: rrfConfigSrc, onlyFiles: true });
      await fs.mkdir(rrfConfigDist, { recursive: true });
      await Promise.all(rrfConfigFiles.map((file) => (
        fs.copyFile(join(rrfConfigSrc, file), join(rrfConfigDist, file))
      )));
    },
  });

  return {
    // Important bits for a standalone site at a custom domain:
    root: __dirname,
    base: '/',                   // no '/hp-sim5/' — serve from the domain root
    define: { 'import.meta.env.GZIP_CAN': JSON.stringify(command === 'build') },
    publicDir: command === 'serve' ? 'public' : false, // copied selectively in production
    appType: 'mpa',
    server: {
      watch: {
        ignored: [
          '**/target/**', '**/build/**', '**/dist*/**', '**/output/**',
          '**/.venv/**', '**/__pycache__/**', '**/autocal/data/**',
          '**/ai_docs/externally_captured_reference_data/**',
          resolve(__dirname, 'RRF/**'), resolve(__dirname, 'klipper/**'),
        ],
      },
    },
    build: {
      outDir: resolve(__dirname, 'dist-hangprinter-org'), // separate output
      emptyOutDir: true,
      rollupOptions: {
        input: inputs,
        output: {
          // Keep doc media at its original URL. The copy above would otherwise
          // duplicate the same videos under hashed asset names (~82 MiB).
          assetFileNames(asset) {
            const media = asset.originalFileNames.find(name => /^hangprinter-org\/doc\/.*\/media\//.test(name));
            return media ? media.slice('hangprinter-org/'.length) : 'assets/[name]-[hash][extname]';
          },
        },
      },
      assetsDir: 'assets'
    },
    // Keep your special formats working:
    assetsInclude: [
      '**/*.usda',
      '**/*.usda.txt',
      '**/*.usdc',
      '**/*.gcode',
      '**/*.serial',
      '**/*.txt',
    ],
    plugins: [
      {
        name: 'hangprinter-site-root',
        apply: 'serve',
        async configureServer(server) {
          // Mirror the production page layout without moving the simulator or its imports.
          const entries = new Set(await fs.readdir(root));
          server.middlewares.use((req, _res, next) => {
            const first = req.url.slice(1).split(/[/?]/, 1)[0];
            if (!first || entries.has(first)) req.url = '/hangprinter-org' + req.url;
            next();
          });
        },
        handleHotUpdate({ file, server }) {
          // Use the browser's site-relative URLs for page and stylesheet updates.
          const prefix = normalizePath(root) + '/';
          if (!file.startsWith(prefix)) return;
          const path = '/' + file.slice(prefix.length);
          if (path.endsWith('.html')) {
            server.ws.send({ type: 'full-reload', path });
            return [];
          } else if (path.endsWith('.css')) {
            // A CSS update for /style.css also matches /hp-sim-3d/style.css in the iframe.
            server.ws.send({ type: 'full-reload' });
            return [];
          }
        },
      },
      copyExtrasPlugin(),
    ],
  };
});
