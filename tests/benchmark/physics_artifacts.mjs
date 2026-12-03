import { execFileSync } from 'node:child_process';
import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const root = new URL('../../', import.meta.url);

export function preparePhysicsArtifacts(...artifacts) {
  const localPython = fileURLToPath(new URL('.venv/bin/python', root));
  execFileSync(existsSync(localPython) ? localPython : 'python3',
    ['scripts/build_test_artifacts.py', ...artifacts], { cwd: root, stdio: 'inherit' });
}
