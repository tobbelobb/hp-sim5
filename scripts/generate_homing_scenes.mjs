#!/usr/bin/env node
// Write the start scenes of the homing tests to tests/fixtures/homing: machines as they look when
// they are switched on, with the nozzle resting on the bed somewhere off the origin and slack lines.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { displacedScene } from '../hp-sim-3d/app/scene/moverStart.mjs';

const ROOT = fileURLToPath(new URL('..', import.meta.url));
export const FOLDER = path.join(ROOT, 'tests/fixtures/homing');
// Slack per spool in mm, in the order A B C D (I)
const STARTS = {
  hp3: { shiftMm: [-200, 120, 0], slackMm: [10, 45, 25, 60] },
  hp4: { shiftMm: [60, 210, 0], slackMm: [50, 5, 30, 20] },
  hp5: { shiftMm: [150, -100, 0], slackMm: [30, 12, 40, 8, 55] },
};

export function homingScenes() {
  return Object.fromEntries(Object.entries(STARTS).map(([machine, start]) => [`${machine}.usda`,
    displacedScene(fs.readFileSync(path.join(ROOT, `public/usd_scenes/${machine}.usda`), 'utf8'), start)]));
}

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  fs.mkdirSync(FOLDER, { recursive: true });
  for (const [name, scene] of Object.entries(homingScenes())) fs.writeFileSync(path.join(FOLDER, name), scene);
}
