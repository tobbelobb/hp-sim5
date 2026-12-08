import { runCopacabanaReplay, planeALimitFailures } from '../../../scripts/reference_data/validate_4614_replay.mjs';

describe('COPacabana PlaneA replay numerical regression', () => {
  test('planeATargets tracks XML targets with moving swivel pulleys and closed-loop motors', async () => {
    const res = await runCopacabanaReplay('planeATargets');
    expect(res.kinematic_motors).toBe(false);
    expect(res.samples).toBe(1214);
    expect(res.settled).toHaveLength(5);
    expect(planeALimitFailures(res)).toEqual([]);
  });

  test('planeAEncoders animates spools kinematically to machine precision', async () => {
    const res = await runCopacabanaReplay('planeAEncoders');
    expect(res.kinematic_motors).toBe(true);
    expect(res.samples).toBe(1214);
    expect(res.settled).toHaveLength(5);
    expect(planeALimitFailures(res)).toEqual([]);
  });
});
