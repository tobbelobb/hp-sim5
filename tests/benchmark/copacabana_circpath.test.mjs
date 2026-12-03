// Exercise the solver built from this checkout in the slow integration CI lane.
import test from 'node:test';
import { cases, contract, readCase, score, checkLimits } from '../../scripts/reference_data/circpath_contract.mjs';
const root = new URL('../../', import.meta.url);
const { simulate } = await import(new URL(contract.layers['hp-sim-3d'].entry, root));

for (const spec of cases) {
  test(spec.id, t => {
    const recording = readCase(spec.id);
    const result = score(recording, simulate(recording.drive));
    t.diagnostic(JSON.stringify(result));
    checkLimits(result, 'hp-sim-3d');
  });
}
