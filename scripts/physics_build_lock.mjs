import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';

export function lockPhysicsBuild(script) {
  // The launcher keeps the lock while the builder and any PGO children run.
  if (process.env.HP_SIM5_PHYSICS_BUILD_LOCKED === '1') return;
  const root = fileURLToPath(new URL('../', import.meta.url));
  const localPython = fileURLToPath(new URL('../.venv/bin/python', import.meta.url));
  execFileSync(fs.existsSync(localPython) ? localPython : 'python3', [
    'scripts/physics_build_lock.py', process.execPath, fileURLToPath(script), ...process.argv.slice(2),
  ], { cwd: root, stdio: 'inherit', env: { ...process.env, HP_SIM5_BUILD_CWD: process.cwd() } });
  process.exit(0);
}
