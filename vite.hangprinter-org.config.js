// vite.hangprinter-org.config.js
// Builds ONLY the embedded hp-sim-3d simulator and its runtime catalog assets
// for deployment into the standalone ../hangprinter-org static website repo.
import { defineConfig } from 'vite';
import { dirname, resolve, join } from 'path';
import { existsSync, promises as fs } from 'fs';
import { createReadStream, createWriteStream } from 'node:fs';
import { pipeline } from 'node:stream/promises';
import { createGzip } from 'node:zlib';
import fg from 'fast-glob';

export default defineConfig(({ command }) => {
  const copySimulatorExtrasPlugin = () => ({
    name: 'copy-hangprinter-org-simulator-extras',
    apply: 'build',
    closeBundle: async () => {
      const distRoot = resolve(__dirname, 'dist-hangprinter-org');

      // hp-sim-3d fetches the Wasm solver plus the public/ files the machine catalogue
      // names (scenes, preset command streams). Copying all of public/ would push the
      // site past GitLab Pages' 1 GB limit.
      const catalogText = await fs.readFile(resolve(__dirname, 'machines/catalog.json'), 'utf8');
      const publicFiles = new Set(catalogText.match(/public\/[^"]+/g));
      publicFiles.add('public/wasm/cable_solver.wasm');
      const missing = [...publicFiles].filter((file) => !existsSync(resolve(__dirname, file)));
      if (missing.length > 0) {
        throw new Error(
          `Missing ${missing.length} catalog asset(s) (e.g. ${missing[0]}). `
          + 'Run `.venv/bin/python scripts/fetch_assets.py --group commands` before building.',
        );
      }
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
    root: __dirname,
    base: '/',
    define: { 'import.meta.env.GZIP_CAN': JSON.stringify(command === 'build') },
    publicDir: command === 'serve' ? 'public' : false,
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
      outDir: resolve(__dirname, 'dist-hangprinter-org'),
      emptyOutDir: true,
      rollupOptions: {
        input: { 'hp-sim-3d/index.html': resolve(__dirname, 'hp-sim-3d/index.html') },
      },
      // Keep simulator chunks isolated under hp-sim-3d/assets/ so deploying into
      // ../hangprinter-org never collides with the website's own /assets/ directory.
      assetsDir: 'hp-sim-3d/assets',
    },
    assetsInclude: [
      '**/*.usda',
      '**/*.usda.txt',
      '**/*.usdc',
      '**/*.gcode',
      '**/*.serial',
      '**/*.txt',
    ],
    plugins: [copySimulatorExtrasPlugin()],
  };
});
