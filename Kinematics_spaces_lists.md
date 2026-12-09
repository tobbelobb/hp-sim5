# Find the mapping from Force Space to the Motor Space

When it starts up the first time, Hangprinter is an uncalibrated, overconstrained, translational cable driven parallel robot.

That means that its end effector is attached to anchors, with lines, from more than three directions.
Also, it doen't know where these lines start and where they end.
So it doesn't know where the end effector is or where the anchors are.

The most basic Hangprinter has no way of finding out.
A human must somehow find the anchor positions and manually take the end effector to a known position.

The smallest possible addition that could make a Hangprinter self-calibrating is by adding
 - A motor control mode, "force mode" that lets us tighten lines with an approximate amount of force, and
 - Encoders to its motors.

Force mode enables us to move around.
Encoders enables us to measure our movements.

# Move Around, Bottom Up Approach

For Hangprinter, "move around" can mean many things.
Let's look at a bottom-up hierarchy of what moving around can mean, and how we might map from one layer to the next,
and what approximations we accumulate along the way.

 0. Variations of "Force".
    1. We can typically apply a known amount of current through a motor. This amperage is usually well known and controlled, and we don't model it as an approxiamtion,
       although in reality there's a measurement error even at this basic stage.
    2. The current creates an approximate torque in the motor. This torque can be very uneven due to friction, magnetic loss, or motor cogging.
       Let's call the unevenness "Approximation 0B", or the "Torque Approximation".
       Some drivers manage to measure and mitigate the unevenness, and make the error of the Torque Approximation really small.
    3. The torque creates an amount of tension in the connected line. It can be more or less complicated to map between torque and tension force, depending on type of
       drive train. The most typical drive train is a belt transmitting force between motor shaft and spool. It typically has low losses and little play.
 1. Motor movement, denoted as radians, degrees, or encoder ticks per motor. This is what we measure with encoders.
    The list of motor positions is sometimes called Motor Space, Joint Space, or Actuator Space. A notable error source here is encoder noise.
 2. Variations of "Line Length".
    Lines are getting wound in or out, denoted in millimeters of line length per anchor.
    All movements can be "relative" or "absolute". For line lengths this plays a big role.
    Also, lines can get longer or shorter even when there's no motor movement, simply by pulling them.
    This is called flex, elongation, softness or compliance.
    The inverse is called stiffness, EA, associated with Young's modulus.
    Lines are quite complicated objects to model, and stiffness can be further divided into fast (spring-like, although not always linear) and slow (viscous, hysteresis, sometimes
    slowly reversing, sometimes non-reversible effects) compliance.
    During machine operation we want lines to be in a controlled elongated (fast, spring-like) state beacuse that means they are tight and the end effector is therefore put under tension.
    Such tension which is balanced from each direction so as to not affect the position of the effector is known as pre-tension, or sometimes null space pre-tension.
    We want some amount of pre-tension for many reasons, not the least for having a controlled way of counteracting gravitational forces, who would create tension and elongate lines in a less controlled way otherwise.
    All in all we end up with 4 ways to quantify movements in line space:
    0. If the machine gears down movements using a block-and-tackle setup (aka reeving, or pulley reduction), then all line lengths need to be multiplied by the gearing factor when translating into absolute or relative spool movements.
       Or vice versa, to get from spool movement to line movement we must divide by the gearing factor.
       We can call the un-divided value the "spool length" or "spool encoder's absolute position". This lets us abstract away the block-and-tackle, and just call whatever's between
       an anchor and an end effector "a line" (although in reality the "line" is sometimes doubled, tripled, or quadrupled by reeving).
    1. Relative line lenghts. Aka relative line positions. This is how much shorter or longer the line is, compared to some sometimes unknown, but always known to be constant, reference length.
       A "line movement" changes the absolute and relative line position equally as much.
       The difference is that the absolute version tells us how far away we are from the anchor, while the relative one does not.
    2. Absolute line lenghts (counting millimeters of straight but not stretched line). Aka absolute line positions.
    3. Geometric distance between end effector and anchor. Such a distance is in general a little longer than the corresponding absolute line length.
       This is because every tight line is a little bit elongated.
 3. Movement of the end effector, denoted in millimeters from the origin points along the Cartesian X, Y, and Z axes.
    The Cartesian space is sometimes called the Tool Space, End-effector Space, or Task Space.

Getting from type 0.3 to type 1 already introduces large approximations.
Just because we know the applied current, or even the motor torque, does not mean we know the line tightness.
The amount of force we apply in force mode is not exact. We don't know the friction and unevenness in the system prior to measurement and calibration.
There are always additional unknowns in the motion system, such as plastic parts flexing, friction acting in unpredictable patterns, or parts such as spools or pulleys being not perfectly round or straight.
We call the unknowns in the mapping from the commanded force to the real tightness in lines "Force Approximation".
Also the encoders themselves introduce unceirtainty in the form of encoder error and encoder noise, ie the encoder might be miscalibrated, mounted mechanically wrong, and the electric signal is not perfect even on a perfectly mounted sensor.

Getting from type 1 to type 2 also introduces unceirtainty.
Just because we know how much the motor moved does not mean we know
how much line was physically pulled out of the volume between the end effector and the anchor,
or even how much of that was wound onto the spool.
There might be an imprecise belt linkage between the motor and the spool, or the retracted line might be in an elongated state, or the elongation state of the line was already on the spool
might have changed before, during, or after the motor movement.
So we can only approximate how motor movements map to line movements.
Call this "Line Position Approximation".
There's even some hysteresis included in the Line Position Approximation because line elongation that gets wound onto a spool tends to stay a bit stretched out due to
friction on the spool, so a bit of non-linear error is "stored" on the spool. Line slack can also get stored on a spool.

Getting from type 2.1 movements to 2.2 movements, from relative line lenghts to absolute line lenghts, is simply a matter of
adding a constant; namely the geometric distance from the reference point to the anchor (maybe plus/minus flex compensation, see comments on 2.2-2.3 mapping).
In reality we will only know the approximate positions of the anchors, so the distances to them will also be approximate.
Call this the "Anchor Position Approximation".

Getting from type 2.2 movements to 2.3 movments, from absolute line lengths to absolute distances is possible,
at least if we know approximate tightness in the line.
We can model how much the lines elongate.
A simple linear spring model gets us a bit of the way there even though it's a crude approximation. Call it "Spring Approximation".
It's not entirely given that we can read all the motors' force settings at the same time.
Some motors might be in position mode and the motor driver might not expose its Ampere setpoints or readings to external users.
This is also a point where the Force Approximation might come back to bite us if the force readings are skewed or noisy.

Lastly comes the the mapping from absolute distances to Cartesian positions, from type 2.3 movements to type 3 movements.
It's a numerical algorithm that has to work well with the noisy and skewed data that compounded approximations create.
Some error accumulates at this stage as well since no algorithm is perfect. Call that "Numerical Approximation".
Any mapping to type 3 movements from a lower type of movement is called a Forward Transform.

## Hierarchy Summary

Reading our hierarchy above we can spot at least twelve different spaces/"lists of things" to keep track of as the effects of our input current travels up the ladder of
physics and abstractions.
The resolution of the hierarchy is a choice, we could have included a higher number of lists. For example we could have included voltages over the motors, or line lengths
between individual routed segments of each line, not just the parts that span between anchor and effector.
Instead of mapping every possible physical quantity we accept that each translation from one list to the next might introduce approximations and errors.

 1.  [current_A, current_B, ...]
 2.  [torque_A, torque_B, ...]
 3.  [motor_encoder_A_relative, motor_encoder_B_relative, ...]
 4.  [motor_encoder_A_absolute, motor_encoder_B_absolute, ...]
 5.  [spool_encoder_A_relative, spool_encoder_B_relative, ...]
 6.  [spool_encoder_A_absolute, spool_encoder_B_absolute, ...]
 7.  [tension_A_no_bearing_friction, tension_B_no_bearing_friction, ...] on the segment line immediately connected to spool
 8.  [tension_A_on_spanned_line, tension_B_on_spanned_line, ...] on the segment line in tension between effector and anchor
 9.  [line_length_A_relative, line_length_B_relative, ...]
 10. [line_length_A_absolute, line_length_B_absolute, ...]
 11. [geometric_distance_A, geometric_distance_B, ...]
 12. [X, Y, Z]

### Where phenomena enter the hierarchy

The [semantic registry](physics/semantic_registry.md) defines units, physical
stations and datum conventions for the quantities exchanged at these boundaries.

Use this index with the [implementation matrix](PHYSICS_implementation_map.md#overview-matrix) to trace a command or a measurement. The numbers refer to the lists above. A row can affect several lists. The matrix gives its status in each implementation.

| Spaces | Physical dependency | Phenomena to check |
| --- | --- | --- |
| 1–2 and 3–6 | The drive generates torque, moves the rotor and spool, and measures their position relative to an origin. | M1–M7 drive dynamics and losses, S1 gearing, X1–X2 encoder origin and noise, X4 commanded step quantisation |
| 2, 5–8 | Effective radius converts torque to spool-side tension. Routing and losses affect tension delivered to the span. Force readback supplies an observation of this branch. | M8 force realisation, X3 readback, S1–S3 radius and buildup, S8 rope-on-drum friction, S10 fleet-angle drag, B1–B4 guide losses and inertia |
| 5–6 and 9 | Winding converts spool travel to relative rest payout. The stored strain and effective radius can depend on previous loads. | S1–S6 storage model and initial state, S7 dynamic slip, S9 crushing, G2 reeving |
| 9–10 | The home reference relates relative payout to absolute rest length. The encoder epoch, loaded extension and any material intercept have separate meanings. | G1 geometry, X1 epoch, G5 loaded home, G6 residual slack |
| 8 and 10–11 | Span tension and the amount of loaded line determine extension. The supports can move and a massive span can sag. | G2–G3 reeving and spring length, G7 strand sharing, L1–L3 elastic and structural compliance, L5–L9 damping, history, sag and temperature |
| 8, 11–12 | Pose determines routed lengths and exit directions. Load and equilibrium couple the forces across anchors. | G1–G4 geometry and routing, L4 static tension distribution, E1–E3 gravity, rotation and inertia |

## The implemented motion transform

An array index identifies an anchor throughout a motion command. Positive payout
means paying line out from its homed reference. Lengths in the table are in
effector-equivalent millimetres unless the row names a different unit.

| Quantity | Inputs | Meaning | Physics map IDs |
| --- | --- | --- | --- |
| Routed length | Pose and anchor geometry | Absolute path length including the swivel wrap when configured. The exit point also sets the free-span direction. | G1, G4 |
| Direction force (N) | Pose, exit directions, applied load and tension limits | One static equilibrium solve couples all anchors. Each result is the total force in that direction. | G2, L4, E1 |
| Elastic correction | Direction force, routed length, intrinsic rope spring rate (L1), series structural compliance (L3), reeving, parallel line count and home extension | Home extension minus current total span extension (`L1 + L3`). One reeving factor converts direction force to rope tension and the other converts rope extension back to effector travel; L3 structural compliance adds length-independent deflection `C_struct * F` in series and never enters drum storage. | L1, L3, G2, G3, G5 |
| Relative rest payout | Routed length, homed routed length and elastic correction | Change in routed length from home plus elastic correction. | G5, L1 |
| Relative motor-side payout | Relative rest payout, winding tension history (S5), initial storage tension (S6), winding strain and fractional drum radius loss | Rest payout plus the signed LIFO storage correction over wound coils and prewound baseline, or read-only preview for speculative probes | S3, S4, S5, S6 |
| Motor command | Relative motor-side payout and configured spool model | RRF rounds to integer steps. Klipper hands a continuous motor coordinate to its step generator. | S1, S2, X4 |

In the numbered hierarchy, L1 supplies the intrinsic rope spring approximation (`EA`, length-dependent) between absolute rest length (10) and geometric distance (11), using span tension (8). L2 would replace the constant-EA rope law at that boundary with a tension-dependent law. L3 adds constant per-axis series structural compliance (`C_struct` in mm/N: `M666.1 C`, `winch_structural_compliance`, `FlexConfig::structuralCompliance`, `cablePath:seriesCompliance`) in series with L1 at that same span boundary (`c_total(d) = (U·d + Y)/(EA·U²·N) + C_struct`), so total span compliance is a derived quantity and structural compliance never enters S4 strained spool storage (`rho` depends strictly on intrinsic rope `EA`). The [line mechanics inventory](PHYSICS_implementation_map.md#line-mechanics) records the current gates and the evidence needed to distinguish L2 and L3. L6 and L7 add load history to elongation. S5 and S6 track tension history and initial storage tension (`rho_init`) on the drum at the storage step via the shared C99 LIFO `(geom_mm, deficit_mm)` stack (`spool_history.h`) and dual executed/planned checkpoint container (`physics_state.h`) across Sim, Flex, RRF, Klipper, and Autocal.

The [shared force-observation contract](physics/force_observation.md) defines the command and readback quantities at spaces 2 and 5–8, their provenance, and the projection into direction force.

Geometry feeds both the length and force branches. Winding strain and radius
loss use tension in an individual line alongside the stored LIFO coil state. Each
firmware separates read-only speculative queries (`hp_spool_preview_*` in `spool_history.h`,
or explicit frozen `S5` snapshots in Forward `spool_snapshot.hpp`) from committed
execution transitions (`DDARing` `executedState`/`plannedState` in RRF and immutable
main-thread timelines with homing checkpoint reconciliation in Klipper). With flex
disabled the payout reduces to the change in routed length.

For pose evaluation the measured motor positions first become relative
motor-side payouts. Every candidate pose predicts those same payouts without mutating
stored spool history (Flex `hp_spool_preview_enc`, Klipper `m->node.next == NULL`,
Forward `S5` snapshot). The solver gets one signed residual per anchor in millimetres
and minimizes half the sum of their squares. The workspace and equilibrium solves still
depend on the complete anchor set.

The Flex development probe accepts `--line-trace` and `--trajectory` with batched
input so sequential poses commit state transitions across reversals. Each anchor row
gives routed length, elastic correction, storage correction, requested payout and the
signed payout error introduced by rounding to a motor step. This makes the rounding
contribution directly measurable for each command. Identifying physical error sources
such as friction or uncertain stiffness needs independent observations. A forward
residual alone cannot attribute them.

The [relative payout](tests/fixtures/kinematics/relative_payout.csv) and
[spool history](tests/fixtures/kinematics/spool_history.json) reference vectors specify
the signs, units, LIFO coil stack behavior, partial pops, and capacity bounds at the branch joins.
The [line transform](tests/python/test_line_transforms.py) and
[kinematics contract](tests/python/test_kinematics_contract.py) tests run Sim, Flex, Fwd,
RRF, Klipper, and Autocal kernels at their native precision.

### Physical-State Lifecycle Contract (`physics_state.h`)

History-dependent spool storage (`S5`/`S6`, shared with future B1 sheave-contact and L6/L7 creep states) follows a 6-operation firmware-independent lifecycle contract across Flex, RRF, and Klipper under the invariant that **software operations must never turn unknown physical history into known physical history**:

1. **Firmware startup & speculative preview** (`hp_spool_preview_enc` / `hp_spool_preview_rest`): real firmware (`RRF` `HangprinterKinematics::Init` and `Klipper` `recalc_origin`) initializes storage history with `HP_PHYSICS_FLAG_UNCERTAIN` set as an advisory, non-blocking flag (even when S6 defaults to `0 N`). Solver/Jacobian/IK preview queries evaluate payout corrections without mutating any state or coil stack.
2. **Committed motion**: executed motion advances physical drum state using the actually executed trajectory and strand tension, **even when payout compensation output is disabled (`M666 F0`)**.
3. **Compensation toggle** (`M666 F0`/`F1`): switches compensation output only and reconciles executed motor positions; toggling must never wipe tracked winding history or clear `HP_PHYSICS_FLAG_UNCERTAIN`.
4. **Coordinate rebase & ordinary homing** (`G92`, RRF `G28` / `homeall.g`, Klipper `home()`, `SET_KINEMATIC_POSITION`): shifts coordinates via `hp_physics_state_rebase_enc` (`F0`) or `hp_physics_state_rebase_rest` (`F1`) while preserving all stored coils, material deficit (`rest_mm - enc_mm`), and any sticky `HP_PHYSICS_FLAG_UNCERTAIN`. Ordinary homing does not physically wind drums to baseline storage tension (`M666 Z` / `winch_initial_storage_tension`) and therefore never initializes storage state.
5. **Parameter updates, motion reconciliation & uncertainty**: compatible or identical parameter updates (`M669` geometry/swivels, `M666 W`/`I`/`X`/`Y`/`T`/`E`/`C`/`B`/`P`, `M666.1 C` L3 structural compliance, Klipper `winch_home_tension` / `winch_structural_compliance`, or `M666 S` when `V0`) preserve coils and uncertainty without invalidation; storage-law, step-scale, or axis-count changes (`M666 K`/`V`/`Q`/`Z`/`R`/`U`/`N`/`L`/`H`/`J`, Klipper `winch_initial_storage_tension`, `M666 S` when `V1`, `M669 N`, `M502`) after accumulated motion preserve coils and flag `HP_PHYSICS_FLAG_UNCERTAIN` (without unhoming axes on storage-only `M666 Z`); homing checkpoints/overshoots (`winch_flex_reconcile_pose` / `winch_flex_reconcile_motor_positions`, including restoration from an older certain checkpoint), unreconstructable raw moves (`G1 H2`), non-finite endpoints, or uninterpolated Klipper shutdowns keep `HP_PHYSICS_FLAG_UNCERTAIN` sticky across later reconciliations. `HP_PHYSICS_FLAG_UNCERTAIN` never blocks torque mode, homing, calibration, or printing.
6. **Explicit physical storage init** (`M666 D1` optionally with `M666 Z...` / `WINCH_RESET_SPOOL_HISTORY` optionally with `TENSION=` **only**): initializes uniform baseline preload stacks from `M666 Z` / `winch_initial_storage_tension` (default `0 N`) and clears `HP_PHYSICS_FLAG_UNCERTAIN` under the explicit physical precondition that the machine is at standstill and all drums physically hold uniform prewound material at that baseline tension, without invalidating axis homing (`M666 Z` / `M666 Z... D1`).

## What's Forward, what's Inverse?

Robot are usually commanded by sending Cartesian coordinates (our type 3 movements) to them.
These coordinates get sent to a Motion Solver, often called Inverse Kinematics or the Inverse Transform.

We'll call any mapping from a higher type to a lower type in the hierarchy an "inverse transform".
For example we'll consider, a mapping from distances (type 2.3) to a list of absolute line lengths (type 2.2) as an inverse (sub-)transform.

The Motion Solver covers mappings all the way from 3 to 1, (but usually not to type 0).
The type 1 -> type 0 transform is traditionally handled by a special device called a "motor driver".

The mapping to type 3 from a lower type is is called a Pose Evaluation, Forward Kinematics, or Forward Transform.
A "Pose" is understood to mean "something in Cartesian space".

### What's Forward about a Forward Transform?
Forward is called "Forward" because people imagine the effects of input (often understood as motor movement) to travel "forward" through your robot or motion system, ie
upwards in the 0-3 hierarchy we've defined above.
So the "forward" came from similar reasons that made us name this chapter "..., Bottom Up Approach",
which is meant to imply that we start with raw inputs, things that are easy to physically measure and control, such as raw voltages and currents, and work our way to more abstract concepts, like distances and Cartesian coordinate systems.
So "Upward" is "Forward", although our list has the "bottom layer" on top, as number 0, since we started by describing the "bottom" of our hierarchy.

Klipper and ReprapFirmware has a nice 1->3 forward transform based on [A Quadratic Approximation Approach](https://doi.org/10.1007/978-3-031-94608-0_1) by Mahnke
& Caverly, and is tested to work better than most algorithms on noisy and skewed data from a range of different (simulated) machines.

Let's use "forward" more generally to mean any mapping taking us from lower type numbers to higher type numbers (not just to type 3).
So the bottom-up mappings we described above are all little forward (sub-)transforms, taking us from one space to the next.
We described which approximations are usually made in each little forward sub-transform.
These "approximations" also known as "error sources".

### Where do Errors Come From?
If it's possible to have a change in one list without getting a corresponding or predictable change in the next list in the hierarchy,
then we have an "approximation" or an "error source".
It simply means our physics model (our sequence of lists) is skipping phenomena or processes that are important to our real motion system.
So the approximations are holes in our physics model, missing forward sub-transforms.

An example: a movement in motor space, a type 1 movement, that is a change in the list of type 1 can occur without any line getting wound in or out
if a pair of gears simply absorbed the movement as backlash. Gear movement, and hence their potential backlash, is not covered by any of the lists in our hierarchy/physics model.

### What is Our Kinematics?
The hierarchy of lists + how we choose to map between the lists = our physics model (aka our "kinematics model").

### Why This Text?
The mapping from type 0 (force) to type 1 (motor position) is one I have never seen explicitly formulated or used.
It should be hard but not impossible to tease out of a real Hangprinter.

We really want the anchor positions determined as easily, quickly, robustly, cheaply, and accurately as possible.
That's the biggest challenge in any Cable Motion systems.

When we collect auto calibration data, we're sampling from the 0->1 mapping.
Even just a few tens of good samples is enough to determine the position of the anchors down to a small error margin.

Knowing the 0->1 mapping in full would let us know most things about our Cable Motion system.
For example:
 - Line stiffness (both fast and slow).
 - Friction forces in all positions with all kinds of force settings.
 - Anchor positions.
 - Etc.

It's also based on real measurement (encoders, and maybe real forces), so it's the ultimate source of truth about our Cable Motion System.
As good as it can ever get without external measurement.
For an uncalibrated, overconstrained, translational cable driven parallel robot,
it's the ultimate source of truth for anyone who want to bootstrap a Cable Robot's Motion Planner automatically.
It would let us take the step up from saying "Auto Calibration is an attempt to find the parameters/physical constants required in our inverse transform, like the anchor
positions" to saying "Auto Calibration is extracting a Motion Planner out of the 0->1 mapping".
Having it literally and figuratively would take a Cable Robot's kinematics equations from 0 to 1.

We therefore want to know:
 - Given a list of line tightnesses, what motor positions and relative line positions can we expect?

Because of hysteresis effects we might need a list of previous line tightnesses as well...
But that is so complicated, we need to get creative to try and get rid of hysteresis or possibly treat it in a clever way that
makes it feel managable.


# Move Around, Top Down Approach

We're talking about this bottom-up movement hierarchy because we want to be able to traverse it in the opposite direction.
We want a good Motion Solver, aka an Inverse Kinematics that corresponds well with real, measured physics.
We want to map Cartesian positions all the way down to motor currents, as perfectly as we possibly can.

We should always maintain a list the currently relevant mappings for our kinematics model (for example at one time the list might look like 3->2.3, 2.3->2.2, 2.2->2.1, 2.1->2.0, 2.0->1, 1->0.3, 0.3->0.2, 0.2->0.1),
and comment on what Approximations or error we expect.
The currently relevant list might not be exactly like the ones we've already mentioned.

We should comment on how to minimize each of them, particularly in the context of the 0->1 mapping.




# Suggested Experiments (this list is outdated as of Dec 2, 2026).

What can we learn from simply tightening lines while the effector is at the origin point?
 - How much the lines flex. -> An approximation of line stiffness.
 - Noise levels at different tightnesses, both individual tightness and total tightness.
 - If anchors are symmetric or not. Pulling equally hard in all the lines might cause drift in one direction (implying unsymmetric anchor placement, or a difference in
   friction between the anchors). If no unsymmetric movement is recorded, then anchors are symmetrically placed out and/or there are large enough frictional forces at
   play to keep the end effector still.
 - How large the force imbalance at a min force of 0.001N needs to be in order to create a movement tells us something about anchor placement.
   If a different imbalance is required at a min force of 2N then that tells us something about how friction in the system increases with total tightness (at least at the
   origin point).

Can we dampen the hysteresis effects in our collected data by wagging force back and forth around the setpoint, slowly approaching it from both sides, in a structured way
so that we can collect some sort of average collection point?



# Settle Position Hysteresis Challenges (this list is outdated as of Dec 2, 2026)

## Motor Cogging
Right now we have a big challenge that motor cogging affects the "settle position" of the end effector so much that we need a filtering or compensation step
to know where the end effector would have settled if there were no motor cogging.

We could for example know how many "cog jumps"/full cog phases there are per full motor rotation (probably as many as there are rotor or stator magnets).
Then we can fixate two lines (on a Slideprinter), and tighten the third until we know we've flexed past a few cog jumps.
Then we can loosen the third line slowly while collecting data, and approximate a function that smoothens out the cogging,
and use the function to calculate where we would have end up if there was no cogging at all.

## Stiction Forces

## Later: Gravity
