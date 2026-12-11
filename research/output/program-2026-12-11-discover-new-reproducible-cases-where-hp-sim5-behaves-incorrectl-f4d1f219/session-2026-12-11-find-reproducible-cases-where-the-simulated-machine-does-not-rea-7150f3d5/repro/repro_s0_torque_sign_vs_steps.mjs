// M569 P43.0 S0 (reversed driver D on HP3): RRF negates the M569.4 torque it sends (main-board
// direction handling, HangprinterKinematics::ComputeODrive3TorqueFromForceInternal), and real
// RRF also negates the M569.3 encoder reply (ReadODrive3Encoder). Step direction is applied on
// the remote board. The simulator applies none of the direction-dependent handling except the
// already-negated torque it receives, so under S0 position moves/encoder replies are unchanged
// while a "pull" torque command drives the spool the opposite way.
// Oracle: for one physical motor, the direction setting must act consistently on steps, torque
// and encoder readback (all reversed, or - if it compensates reversed wiring - all equivalent).
// Check: in each config, the D spool's response to a positive M569.4 force must have the same
// sign as its response to a G1 move that shortens D (both reel line in).
import path from 'node:path';
import { startSim, REPO, parseCounts, parseEncoderReply } from './_harness.mjs';
const { captureFlightRecorderSnapshot } = await import(path.join(REPO, 'hp-sim-3d/app/flightRecorderSnapshot.js'));
const eff = (w) => captureFlightRecorderSnapshot(w, { geometryDetail: 'compact' }).frames.find((f) => f.kind === 'effector').position;

async function trial(s0) {
  const sim = await startSim({ editConfig: (t) => (s0 ? t.replace(/^M569 P43\.0 S1.*$/m, 'M569 P43.0 S0') : t) });
  try {
    await sim.gcode('G28');
    await sim.gcode('M569.3 P40.0:41.0:42.0:43.0 S');
    const d0 = sim.truth('D').encoder;
    await sim.gcode('G1 Z20 F600'); // raising the mover shortens the top (D) line
    const counts = parseCounts(await sim.gcode('M114'));
    const encMove = parseEncoderReply(await sim.gcode('M569.3 P40.0:41.0:42.0:43.0'));
    const d1 = sim.truth('D').encoder;
    const z1 = eff(sim.world)[2];
    const reply = await sim.gcode('M569.4 P40.0:41.0:42.0:43.0 T0:0:0:5');
    const tq = sim.truth('D');
    await sim.advance(0.5);
    const d2 = sim.truth('D').encoder;
    const z2 = eff(sim.world)[2];
    const encTorque = parseEncoderReply(await sim.gcode('M569.3 P40.0:41.0:42.0:43.0'));
    return { s0, countsD: counts[3], encMoveD_deg: encMove[3], dMove: d1 - d0, torqueReply: reply.trim(), simTorqueNm: tq.targetTorque,
      dTorque: d2 - d1, encTorqueD_deg: encTorque[3], dz_torque_mm: (z2 - z1) * 1000 };
  } finally { sim.stop(); }
}
const rows = [await trial(false), await trial(true)];
let fail = false;
for (const r of rows) {
  const consistent = Math.sign(r.dMove) === Math.sign(r.dTorque);
  fail ||= !consistent;
  console.log(`${r.s0 ? 'S0' : 'S1'}: G1 Z20 -> D count ${r.countsD}, D encoder ${r.dMove.toFixed(4)} rad (reply ${r.encMoveD_deg} deg)`);
  console.log(`    M569.4 T5 on D -> reply "${r.torqueReply}", sim torque ${r.simTorqueNm} N·m; 0.5 s later D encoder moved ${r.dTorque.toFixed(4)} rad, mover dz ${r.dz_torque_mm.toFixed(2)} mm  [${consistent ? 'reels in like the shortening move' : 'OPPOSITE to the shortening move'}]`);
}
console.log(fail ? 'FAIL' : 'PASS');
process.exit(fail ? 1 : 0);
