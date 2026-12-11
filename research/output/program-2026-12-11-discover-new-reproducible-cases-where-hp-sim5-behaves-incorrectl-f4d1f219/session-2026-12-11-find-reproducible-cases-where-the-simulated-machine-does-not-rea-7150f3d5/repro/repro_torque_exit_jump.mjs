// Leaving torque mode (M569.4 T0) must hold the motor where it is. Both real drive paths do this:
//  - RRF ODrive path: HangprinterKinematics::SetODrive3PosMode sends MSG_SET_INPUT_POS = current
//    encoder estimate before switching to position control;
//  - Duet 1HCL closed loop: ClosedLoop::ExitTorqueMode() calls SetTargetToCurrentPosition().
// The RRF host build only logs "T,<addr>,0"; the simulator's SetPositionMode keeps the stale
// pre-torque step target, so the rotor is pulled to the nearest equivalent of that old target:
// a jump of up to half an electrical cycle (pi/50 rad, 1.9 mm of line at r = 30 mm).
// Check: rotor motion in the 1 s after T0 should be ~0 (only load-angle settling, < 0.005 rad).
import { startSim, StepperMotorComponent } from './_harness.mjs';
const TOL = 0.01; // rad (0.3 mm of line). With the target set to the rotor angle (control rows) the residual settling is 0.001-0.006 rad.
let fail = false;
for (const closedLoop of [false, true]) {
  for (const [T, control] of [[3, false], [5, false], [10, false], [20, false], [3, true], [10, true]]) {
    const sim = await startSim({ closedLoop });
    try {
      await sim.gcode('G28'); await sim.gcode('G1 Z20 F600'); await sim.advance(0.5);
      await sim.gcode(`M569.4 P40.0:41.0:42.0:43.0 T0:0:0:${T}`); await sim.advance(1.0);
      const b = sim.truth('D');
      if (control) {
        // Control: emulate the drives' SetTargetToCurrentPosition before T0.
        const m = sim.world.getComponent(sim.entity('D'), StepperMotorComponent);
        m.deltaAngle = m.commandedAngle - b.encoder;
      }
      await sim.gcode('M569.4 P40.0:41.0:42.0:43.0 T0:0:0:0');
      const held = sim.truth('D');
      await sim.advance(1.0);
      const c = sim.truth('D');
      const jump = c.encoder - b.encoder;
      const bad = Math.abs(jump) > TOL;
      if (!control) fail ||= bad;
      console.log(`${control ? 'CONTROL target:=rotor ' : ''}${closedLoop ? 'closed' : 'open  '}-loop T${String(T).padEnd(2)}: rotor at T0 ${b.encoder.toFixed(4)} rad; hold target after T0 ${held.target.toFixed(4)} rad (stale by ${(held.target - b.encoder).toFixed(4)}); 1 s later ${c.encoder.toFixed(4)}: jump ${jump.toFixed(4)} rad = ${(jump * 30).toFixed(2)} mm of line [${bad ? 'JUMP' : 'ok'}]`);
    } finally { sim.stop(); }
  }
}
console.log(fail ? 'FAIL' : 'PASS');
process.exit(fail ? 1 : 0);
