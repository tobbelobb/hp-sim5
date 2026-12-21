# How a longer nozzle changes print accuracy

**Established:** Raising the cable assembly and extending the tool equally preserves the level home position and cable lengths.

**Remaining:** Measure how tilt, contact, added weight and bending change tip motion and settling.

[Gap A24](../../PHYSICS_implementation_map.md#a24) covers the raised print installation. Start with HP4. The [installation table](../../hp-sim-3d/CABLE_CLEARANCE.md) gives the other lifts. At `ad374a6f5` the HP4 carriage centre went from 100 to 250 mm above the bed at home. The tool is rigid and the mass distribution is unchanged. The [earlier roll study](../../research/output/session-2026-11-18-hp4-autocal-dz-bias/report.md) used different reeving and calibration loads. Its angles cannot predict this print.

## Start with the lever arm · tool-mechanics/lever-arm

Run the existing baseline from the repository root.

```sh
node_modules/.bin/jest --runInBand tests/js/hp-sim-3d/{printInstallation,printContact,headlessWorld}.test.js
```

Add a Tier 0 paired pose test beside [printInstallation.test.js](../../tests/js/hp-sim-3d/printInstallation.test.js). Use the same carriage orientation R in both worlds and shift the raised carriage by h along world up **z**. The added local tool offset is −h **z**. Before contact, the predicted change in tip position is

    Δtip = h (z − R z)

Check signed components under positive and negative roll and pitch, combined rotation, yaw alone and zero lift. At 1° pure pitch and h = 150 mm, the horizontal shift has magnitude 2.618 mm and the tip rises 0.02285 mm. This is a test input. Compare the independent prediction to both [machineTips](../../hp-sim-3d/app/hangprinter_extruder.js) and the [contact point](../../hp-sim-3d/app/printContact.js) reconstructed from the body's pose and local offset. Check whether each scene actually installs a contact tool.

At fixed applied force **F**, the change in moment about the translated body centre is (−h R **z**) × **F**. A level tool under 1 N of lateral drag gains 0.15 N·m on HP4. A centred vertical force adds zero at level. Extend the [isolated sliding contact test](../../src/wasm/cable_solver/tests/contact.rs) to check the sign under reversal and verify angular impulse on a body with known inertia. Separate normal and friction impulses. The recorded bed and material normal loads alone cannot recover sliding torque. Finish when pose, contact and impulse tests agree with the independent calculations within stated numerical tolerances. Reduce any mismatch to a failing fixture before changing the solver.

<a id="paired-prints"></a>

## Replay the same moves · tool-mechanics/paired-prints

Use [HP4 Logo stability](../../tests/benchmark/hp4_logo_stability.test.mjs) and its [10,000-step command prefix](../../tests/benchmark/hp4_logo_commands.mjs) for the first Tier 2 comparison. Its original body-height assertion belongs to the original scene. Keep that test intact. Build two fresh worlds per case. This setup runs with `node --input-type=module` from the repository root.

```js
import fs from 'node:fs';
import { printInstallation } from './hp-sim-3d/app/printInstallation.js';
import { createHeadlessWorld } from './hp-sim-3d/app/headlessWorld.js';

const original = fs.readFileSync('public/usd_scenes/hp4.usda', 'utf8');
const raised = printInstallation('hp4.usda', original);
for (const printContact of [false, { material: { friction: 0, bedFriction: 0 } }, true]) {
  const pair = [original, raised].map(source =>
    createHeadlessWorld(source, { lineLayeringEnabled: true, printContact }));
  console.log(printContact, pair.map(({ world }) => world.getResource('printContact')?.tools.size ?? 0));
  // Replay the same command prefix in each world here.
  for (const { world } of pair) world.getResource('cableSolverBackend')?.dispose();
}
```

The [headless loader](../../hp-sim-3d/app/headlessWorld.js) uses the supplied scene, so apply the lift explicitly once. The snippet checks setup only. For replay, use matching CAN and firmware config. Pass the job's bead metadata in `printContact.bead` for both contact cases when available. Keep the 2 ms command clock fixed. Compare contact off, frictionless contact and the interactive settings. Check for any other bed probes and record the enabled tools. Repeat the worst window with four physics substeps and browser Wasm. Preserve the lead-in or restore all winding, motor, material and contact state.

- With contact off, subtract the lift from carriage trajectories. Compare orientations, tensions, payout and missed steps. Apply the pose formula to the original trace. Report any residual beyond solver repeatability.
- With contact on, report the remaining tip displacement after that same prediction. Track tilt separately from yaw. Report lateral and vertical tip error against the commanded path, bed and bead loads, contact duration, settling after reversals, slack duration per strand and missed steps. Keep travel separate from extrusion. Report peak, 95th percentile, time of the worst sample, solver failures and runtime.
- Save a replay command, paired summary and a synchronized trace or deterministic replay hook for [clearance](print-clearance.md). Include step, body pose, tip, cable tangency points, radii, per-span tension and rest length, deposition events and bed bounds. Keep step and substep conventions explicit. Check that the selected windows contain contact and rapid changes of direction. Add a controlled contact case if the prefix misses either.

Finish when the report separates geometric amplification, contact feedback and numerical sensitivity, including unresolved differences. The prefix establishes a bounded comparison only.

## Test the unchanged mass assumption · tool-mechanics/tool-load

First look for measured tool mass, balance point, stiffness and mounting dimensions. Record what the original body already includes. Compare the deployed rigid extension with replacing the original tool by a longer one. Change total mass, centre of mass and inertia about the new centre consistently, using the parallel-axis theorem. Keep cable attachments and nozzle geometry fixed in the carriage frame when changing the mass frame. Verify weight, centre of mass, principal moments and acceleration under a known wrench. Avoid counting the original tool twice.

Use separate sensitivity runs for added weight, a shifted mass distribution and possible lateral bending. If data are absent, state assumed ranges and report the mass or compliance at which a print tolerance is exceeded. Compare a rigid lever with measured or assumed tip deflection under the same lateral load. Keep tool bending separate from rope stretch and anchor compliance. Report changes in tip error, rocking frequency, settling, peak motor load and tension margin. Only propose a new flex model if measurements can distinguish it from rigid rotation or mount motion.

<a id="held-out"></a>

## Predict an unseen print · tool-mechanics/held-out

Before tuning, declare the acceptable additional lateral and vertical error from the job's bead width, layer height and intended accuracy, plus settling and missed-step limits. Record the numerical uncertainty from repeats and step refinement. Where tolerances are unknown, report break-even limits and leave suitability open.

Use HP4 Squares corners for development. Reserve HP5 pulley reduced Logo and a high Benchy layer with travel for prediction. Test both winding modes with matching commands. Use Four High Anchors as a zero-lift control. Compare the original, deployed and plausible loaded cases. Report any untested scenes or motions. Pass the error budget and tested load cases to the [lift review](print-clearance.md). If a result changes with step size or exceeds budget, retain the first failing trace and add a lower-tier regression. A24 needs a bounded result or a tested correction for the claimed range.

## Hardware follow-up · tool-mechanics/hardware

Hardware collection is [deferred](../../research/topics/cdpr-physics-gaps.md#future-hangprinter-hardware-validation). When available, measure mass properties and tip deflection versus force independently. Track carriage pose and tip on one clock during free moves and controlled contact. Reserve a load and motion for prediction. Compare measured relative motion against the rigid prediction before attributing residuals to bending. Keep hardware claims open until then.

## Evidence and calibration

Store a reproducible [research report](../../research/README.md) with revision, scene and stream hashes, lift, tool assumptions, backend, settings, error budgets and raw evidence location. Add the source to [evidence.json](../evidence.json) and update [milestones](../status.json) and the map. Run `npm run test:kinematics` after any transform or physics changes and [check the dashboard](../README.md#maintenance). Separate simulation sensitivity from hardware validation.

Keep historical Autocal runs on their authored installations. Changed weight or settling may affect new collection. If proposing such a change, compare paired fresh sweeps and held-out anchor errors under separate installation fingerprints. Use the existing [observation contract](../autocal_observation.md). Instrumented poses, cable forces and contact traces stay in evaluation. [A8, A23 and EX4](omissions.md) retain their own acceptance criteria.
