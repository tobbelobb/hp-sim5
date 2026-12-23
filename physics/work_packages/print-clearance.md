# Cable clearance during printing

**Established:** Straight cable spans clear the bed in the raised, level geometry of all 12 scenes in both winding modes.

**Remaining:** Find the smallest gap to the bed and earlier layers during motion, including tilt, slack and sag.

[Gap A25](../../PHYSICS_implementation_map.md#a25) asks how much lift each machine needs. The companion [tool mechanics package](tool-mechanics.md) measures the accuracy cost of that lift. A low anchor outside the bed can sit below its surface while the span over the bed stays clear.

## Baseline · print-clearance/level-bed

Run `node_modules/.bin/jest --runInBand tests/js/hp-sim-3d/printInstallation.test.js`. At `65b18a366` this checks the initial cable endpoints, rest lengths and tip height, then bounds straight centre lines over a 1.6 m square bed for ±600 mm level travel. Its 10 mm regression threshold applies to that calculation alone. It omits line thickness, loaded motion and deposited material. The [original Logo crossings](../../hp-sim-3d/CABLE_CLEARANCE.md) supply positive controls for interference.

## Build the geometry check · print-clearance/swept-gap

Start here independently of the dynamics work. Build an offline Tier 0–1 checker. It should report signed surface separation in mm, the closest pair of points, span identity and time. Positive means clearance. Zero or negative means touching or penetrating.

1. Clip each span to the finite bed footprint expanded by its radius. Check the sides and top of the slab. Use the actual job dimensions from [the workshop](../../src/js/cable_joints_3d/workshop_3d.js). The solver's nozzle contact plane extends beyond the visible bed. Include spans between guides and the return paths.
2. Sweep between successive tangent-point pairs. Compare a cable of finite radius against only the material deposited by that time. Use [landed bead positions and dimensions](../../hp-sim-3d/app/printContact.js). Keep the commanded toolpath as a separate reference. Include travel, crossings between samples and changes in routing. Refine near minima and report the bound on missed separation.
3. Test a span entirely outside the bed, an edge graze, a crossing between clear samples and a move over a bead before and after deposition. Reproduce both original Logo centre-line crossings with the documented nominal geometry. At the same level poses the raised span must move up by the installation lift. Compare the accelerated search with a brute-force check on small fixtures.

Finish with deterministic tests for both signs, a documented distance tolerance and a reproducible fixture for each failure. This is diagnostic work. The simulator's own contact of lines with the bed edge and printed parts ([E4](../../PHYSICS_implementation_map.md#a23)) alters the motion, so measure clearance with Collisions off.

## Bound sag and slack · print-clearance/sag

[EX1](../../PHYSICS_implementation_map.md#ex1) bounds payout error. A small change in length can accompany a much larger vertical displacement. Treat the [rendered slack curve](../../src/js/cable_joints_3d/cable_shape.js) as a visual comparison only.

For a taut, shallow span check the midpoint drop against w L² / (8 H), using weight per metre, horizontal distance and horizontal tension in SI units. Compare with a catenary for unequal endpoint heights. Use measured line mass and diameter where available, label assumed ranges, and test the zero-weight limit. For slack or nearly vertical spans avoid division by tiny tension. Bound reachable points using the available length between the endpoints, or mark the interval unresolved. Do not count slack and mass sag twice. Include an example where a clear chord fails after sag and a slack case whose clearance cannot be certified.

## Check moving prints · print-clearance/print-sweep

Use the [paired replay](tool-mechanics.md#paired-prints) to measure both installations. Check the HP4 Logo prefix first. Include the two original Logo crossing windows, Squares reversals and Benchy travel over earlier layers. Cover every catalogue scene and both winding selections for any claim about the full menu. Identify shared streams and retain the zero-lift control. Record exactly which steps ran, preserving all earlier deposits. A sampled window cannot establish a full-print minimum.

Report minimum bed and material gaps separately, first contact, duration, strand, pose, prior bead and time. Show how finite radius, tilt, slack, sag and timing uncertainty change the straight-line result. Recheck the worst interval at finer resolution. A clearance claim requires a positive lower bound after uncertainty over the stated range. Keep unbounded cases visible. Save the smallest reproducible counterexample and add a fast regression for each failure class.

## Choose a lift · print-clearance/lift-review

Compare candidate lifts with the [held-out tool results](tool-mechanics.md#held-out). Re-run close cases at the candidate lift because the contact torque and resulting pose can change. Include the added-load sensitivity cases. For each tested machine report the smallest **tested** lift meeting clearance and the largest tested lift meeting the accuracy budget. Show the actual passing settings if the response is non-monotone. If none pass both checks, recommend a change to the routing, workspace or tool design. Keep the affected range open.

Publish the same [provenance and calibration boundaries](tool-mechanics.md#evidence-and-calibration) as the motion study. Attach per-job results and the worst replay to a research report. Update A25, the evidence registry and dashboard. Scope any conclusion to the tested simulator settings. Physical clearance still requires measured line properties and synchronized measurements of the sagging spans and deposited shape.
