// Feed the real collection adapters observations from stdin. No machine I/O.
import { readFileSync } from 'node:fs';
import { findEdgeForce } from '../../../autocal/control/behaviors/force_tuning.mjs';
import { probeSpoolInterval } from '../../../autocal/control/behaviors/spool_reserve.mjs';
import { calibration } from '../../../hp_kinematics/bindings/calibration.mjs';

const { edges, probes } = JSON.parse(readFileSync(0, 'utf8'));
const output = { backend: calibration ? 'native' : 'javascript', edges: [], probes: [] };
for (const { readings, ...options } of edges) {
  let index = 0;
  const result = await findEdgeForce(null, {
    ...options,
    trialFn: async () => {
      if (index >= readings.length) throw new Error('Unrecorded force request');
      const [travelDeg, moved, fixedDriftDeg] = readings[index++];
      return { travelDeg, moved, fixedDriftDeg };
    },
  });
  output.edges.push(result);
}

const sample = ([drive, sensor, sigmaDrive, sigmaSensor]) => ({
  muByMotorDeg: [sensor, drive],
  sigmaByMotorDeg: [sigmaSensor, sigmaDrive],
});
for (const { initial, readings, ...options } of probes) {
  const targets = [];
  try {
    const result = await probeSpoolInterval(async (target) => {
      const row = readings[targets.length];
      targets.push(target);
      if (!row) throw new Error('Interrupted');
      return sample(row);
    }, {
      ...options, driveAnchor: 1, sensorAnchor: 0, mmPerDeg: [1, .5],
      startSample: initial ? sample(initial) : null,
    });
    output.probes.push({ targets, result });
  } catch (error) {
    output.probes.push({ targets, error: error.message });
  }
}
process.stdout.write(JSON.stringify(output));
