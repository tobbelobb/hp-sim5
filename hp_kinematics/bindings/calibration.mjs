import { execFileSync } from 'node:child_process';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

// Resolve the backend when the collector starts, before it takes control of
// any motor. A requested native backend must either load or fail explicitly.
function loadController() {
  const backend = process.env.HP_KINEMATICS_CALIBRATION ?? 'javascript';
  if (backend === 'javascript') return null;
  if (backend !== 'native') throw new Error(`Unknown calibration backend ${backend}`);
  const root = fileURLToPath(new URL('../', import.meta.url));
  execFileSync('make', ['-s', '-C', root, 'calibration-node'], { stdio: ['ignore', 2, 2] });
  return createRequire(import.meta.url)('../build/hp_calibration.node');
}

export const calibration = loadController();
