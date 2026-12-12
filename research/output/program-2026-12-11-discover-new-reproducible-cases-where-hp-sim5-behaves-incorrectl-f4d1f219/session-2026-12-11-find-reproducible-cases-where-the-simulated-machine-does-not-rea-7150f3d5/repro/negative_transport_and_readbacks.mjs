// Negative-result checks on the RRF -> bridge -> simulator transport and readbacks (HP3, unlayered):
//  1. Step transport: after every move in a long random/reversing sequence (incl. many tiny
//     moves), sim motor target == M114 Count * 2*pi/3200 (tolerance 1e-9 rad), i.e. no lost,
//     duplicated, sign-flipped or drifting steps.
//  2. M569.3 reply == simulator EncoderComponent (deg, minus S reference) to the 0.005 deg
//     print resolution; S sets the reference so the same reply reads 0.00.
//  3. M569.4 T: replied/applied torque == -|F|/U * R[mm]/1000 * L/H (forward driver), T0 -> position mode.
import { startSim, parseCounts, parseEncoderReply, STEP_ANGLE_RAD } from './_harness.mjs';
const AX = ['A', 'B', 'C', 'D'];
const P = 'P40.0:41.0:42.0:43.0';
let rng = 12345; const rand = () => ((rng = (rng * 1103515245 + 12345) % 2147483648) / 2147483648);
const sim = await startSim();
let fail = false;
const t0 = Date.now();
try {
  await sim.gcode('G28');
  await sim.gcode(`M569.3 ${P} S`);
  const ref = AX.map((a) => sim.truth(a).encoder);
  const zero = parseEncoderReply(await sim.gcode(`M569.3 ${P}`));
  let maxStep = 0, maxEncReply = 0, maxLag = 0, n = 0;
  const moves = [];
  for (let i = 0; i < 25; i++) moves.push(`G1 X${(rand() * 600 - 300).toFixed(3)} Y${(rand() * 600 - 300).toFixed(3)} Z${(rand() * 300).toFixed(3)} F${[600, 3000, 9000][i % 3]}`);
  for (let i = 0; i < 40; i++) moves.push(`G1 X${(i % 2 ? 0.05 : -0.05) + 0.01 * i} Y${-0.03 * i} Z${0.02 * i} F1200`); // tiny reversing moves
  for (let i = 0; i < 6; i++) moves.push(`G1 X${i % 2 ? 250 : -250} Y${i % 2 ? -150 : 150} Z${i % 2 ? 200 : 10} F12000`); // fast reversals
  for (const m of moves) {
    await sim.gcode(m);
    const counts = parseCounts(await sim.gcode('M114'));
    const reply = parseEncoderReply(await sim.gcode(`M569.3 ${P}`));
    AX.forEach((a, k) => {
      const t = sim.truth(a);
      maxStep = Math.max(maxStep, Math.abs(t.target - counts[k] * STEP_ANGLE_RAD));
      maxEncReply = Math.max(maxEncReply, Math.abs(reply[k] - (t.encoder - ref[k]) * 180 / Math.PI));
      maxLag = Math.max(maxLag, Math.abs(t.encoder - t.target));
    });
    n++;
  }
  const ok1 = maxStep < 1e-9, ok2 = maxEncReply <= 0.0051 && zero.every((v) => v === 0);
  console.log(`1. ${n} moves: max |sim target - Count*2pi/3200| = ${maxStep.toExponential(2)} rad [${ok1 ? 'ok' : 'BAD'}]`);
  console.log(`2. S reply ${JSON.stringify(zero)}; max |M569.3 reply - (encoder-ref)| = ${maxEncReply.toFixed(4)} deg [${ok2 ? 'ok' : 'BAD'}]; (physical: max |encoder - target| at rest = ${maxLag.toFixed(4)} rad)`);
  const reply = await sim.gcode(`M569.4 ${P} T0:0:7.5:2`);
  const tqC = sim.truth('C'), tqD = sim.truth('D');
  const expC = -7.5 / 1 * 30 / 1000 * 20 / 20, expD = -2 / 1 * 30 / 1000;
  const reported = reply.match(/-?[\d.]+(?= Nm)/g).map(Number);
  await sim.gcode(`M569.4 ${P} T0:0:0:0`);
  const back = AX.every((a) => !sim.truth(a).torqueMode);
  const ok3 = Math.abs(tqC.targetTorque - expC) < 1e-6 && Math.abs(tqD.targetTorque - expD) < 1e-6 && Math.abs(reported[0] - expC) < 1e-6 && back;
  console.log(`3. M569.4 reply "${reply.trim()}"; sim torques C ${tqC.targetTorque} D ${tqD.targetTorque} (expected ${expC}, ${expD}); T0 -> all position mode: ${back} [${ok3 ? 'ok' : 'BAD'}]`);
  fail = !(ok1 && ok2 && ok3);
} finally { sim.stop(); }
console.log(`wall ${((Date.now() - t0) / 1000).toFixed(1)} s, sim steps ${sim.step}`);
console.log(fail ? 'FAIL' : 'PASS');
process.exit(fail ? 1 : 0);
