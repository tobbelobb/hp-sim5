# Force observations at the kinematics boundaries

Research recordings can pair a requested pull with a snapshot of the drive and strands at the encoder read. This document defines observation fields, stations and time support for the force quantities in the [semantic registry](semantic_registry.md). The [Autocal observation contract](autocal_observation.md) owns which inputs may enter ordinary calibration. The table follows the motor-to-mover branch in [Kinematics spaces](../Kinematics_spaces_lists.md).

| Quantity | Coordinate, units and provenance | Model owner or consumer |
| --- | --- | --- |
| Requested direction force | RRF Hangprinter `M569.4 T` in N. The controller converts this setpoint to a signed torque using configured radius, gearing, reeving and driver polarity. Zero selects position mode. Sweep `sensor_force_n`, compliance `force_n` and spool trace `forces_n` describe commands. | Controller |
| Commanded motor torque | `commanded_torque_nm`, signed N·m about the motor's positive local rotation axis. The simulator samples the active command at the encoder read. Null in position mode. | Motor input, M3/M8 |
| Realized motor torque | `realized_motor_torque_nm`, signed electromagnetic drive torque on the same axis. In the simulator this is solver state. With a physical current sensor, measured signed current in A and the calibrated motor constant in N·m/A give an **inferred** torque. | Drive output before passive rotor torque, M3–M6 |
| Proximal strand tension | `strands[].tension_n` with `proximal` true, tensile magnitude in N on one free leg adjacent to the drum. Multiple paths on one spool retain separate IDs. Winding and payout have opposite velocities while tensile force remains positive. | Drum contact and winding history, S3–S6. Input to B1 in the payout traversal |
| Distal strand tension | Same field with `distal` true, on a leg crossing the mover boundary. Both ends of a direct leg can qualify it for both roles. A moving pulley can have two distinct distal legs. | B1 transmission and L1/L2/L5–L7 span constitutive laws |
| Total direction force | For unit world pull direction **d**, sum **d**·**u**ᵢ Tᵢ over the complete set of unique distal carrying legs (path, segment), with **u**ᵢ pointing from the mover toward the remote end. In the equal, aligned case this gives reeving × parallel line count × strand tension. Supply the direction and leg membership from the machine geometry. | G2/L4 static equilibrium. [Executable projection](../integrations/shared/forceObservation.js) |
| Tool contact normal forces | Flight-recorder `tools[].forces` (`[bedN, materialN]`, non-negative N along +Z at the nozzle tip against the rigid bed `z = 0` and deposited bead layers). Recorded only in simulator telemetry when `printContact` is active with collisions enabled; illustrative unvalidated contact parameters. Excluded from Autocal and never admitted through the [Autocal observation contract](autocal_observation.md). | Simulator-only diagnostic output, E4 |

Motor torque and joint tension are independent outputs of a dynamics step. In static equilibrium on an ideal drum, the signed net shaft torque times gear ratio balances the sum of signed radius × proximal tension. During acceleration the torque balance includes angular inertia. M4 owns passive motor loss, B1 owns the change across a sheave, and the constitutive law consumes its own segment tension. S5 records the individual proximal tension when material is wound. Applying a single loss correction again at a downstream boundary double-counts it.

## Sample identity and provenance

The v1 simulator snapshot is carried in the structured encoder response as `forceObservation`. Legacy collectors stored it as `force_observation` on sweep points and compliance levels. Current extended recordings keep the raw envelope as research data. Its clock, scene generation, physics step and time in milliseconds identify the sample. The bridge adds `encoder_channels` in reply order, pairing each firmware driver identifier with its mapped axis. Within that generation, `axis` is the spool axis and the motor, path and segment entity IDs identify physical locations. Each drum lists every segment of its path in authored order. A segment between stationary sheaves has both classification flags clear and retains its own tension. For projection, supply the distal legs from one snapshot. The projection counts matching copies of a (path, segment) pair once and returns null for missing IDs or conflicting tensions or tangents. Each distal leg with a resolved tangent carries `pull_unit_xyz` in world XYZ. Each proximal strand also carries `drum_stored_rest_m`, the unstretched material of its path stored on that drum (the path's `stored` entry at that end, in m). It is simulator truth for scoring Autocal's S5/S6 material replay. Autocal never consumes it, and a physical drive has no counterpart. Routes are discovered from drum endpoints and the mover bodies associated with the extruder's center sources. A machine with unresolved mover membership requires an explicit route mapping before aggregating direction force.

`source: "simulator"` identifies modeled drive and cable state. The snapshot represents the last accepted encoder read used in the angle statistic. The independent sample time matters when the statistic averages a window. Older recordings, unsupported readers, clock polls, kinematic playback and a newly reset simulator can lack the snapshot. An absent observation is unavailable. A numeric zero is a reading. The snapshot uses the existing encoder request and adds no integrator state.

Physical measurements must identify the sensor, location, units, sign, sample clock and calibration. Retain the raw sensor quantity alongside any inferred quantity, including conversion scale and assumptions. For example, RRF hardware `M569.8` reports a direction-force estimate from signed current × `M666 C` × spool/motor gear ratio × mechanical advantage / configured radius in metres, with driver polarity applied. Its assumptions include an ideal transmission and nominal radius. A carriage load cell measures force along its own sensing axis. COPacabana's √2 conversion to proximal tension belongs to that mounting geometry. Neither readout independently measures the distal leg.

A firmware torque reply reports the mode/torque it tried to command. RRF's
ODrive CAN send path has no driver acknowledgement in that reply. A trace can
retain the firmware outcome, while the actual drive mode is unknown without
separate observation.

## Spool trace force inputs

The collector's spool trace keeps the M569.4 request as written
(`requested_forces_n`), the firmware reply outcome per driver
(`command_outcomes`: `torque`, `position`, `rejected` or `unreported`) and the
direction-force setpoint in effect (`forces_n`). Both firmwares apply |T| and
select position mode below 0.001 N. A rejected request leaves the previous
setpoint. `setpoint_outcomes` records the reply to the request that set the
setpoint in effect, so a rejection changes `command_outcomes` but not
`setpoint_outcomes`. An `unreported` setpoint was inferred from the request
alone, and Autocal labels it `proxy:command_assumed`. Without
`setpoint_outcomes`, all setpoints are assumed. `clock` names the clock of the
trace's `time_ms`. No trace field records the actual
drive mode. Per-row command state is sampled at retained encoder reads, so
counts of it are counts of trace cells, not of commands.

In simulation the collector saves `force_readings` to a separate `.simulator-forces.json` file for each collection save. Each scene generation gets a `proximal_strand_tension` stream with source `simulator`, keyed by encoder session and retained read numbers. Legacy collections embedded these streams in the sweep dataset. The snapshot contains the physics step of its angles. The diagnostic uses the transport time on a reply-stamped clock such as `headless.collectorClock`, or an independent reply clock sample when it agrees with the trace time. If the collector's clock comes from a later poll, the reading can keep its own clock and time, and instrumented replay labels it `:unaligned`. Stream fields cannot change the encoder row or its time.

Strand membership and sample availability are separate:
- An axis's membership is the set of proximal strand identities, (path,
  segment), on the one motor its encoder channel maps to.
- An axis has no membership when the channel maps to no motor or to several, or
  when a strand identity is missing, non-integer or repeated.
- The first membership seen in a generation becomes the axis location, with the
  motor entity, even if its tensions were unavailable then. All of that
  generation's streams share it, whatever their clock.
- An axis without a membership keeps a null location until a later read
  supplies one.
- A cell has a value only when the read's membership equals the location and
  every member has a finite tension.
- A changed strand set, an unavailable tension, and reads without a snapshot,
  including hardware reads, leave cells empty.

A drum with parallel paths has one proximal strand per path. Its value is their
mean, and every simulator stream declares this reduction in `inference`. Each
strand's tension is kept in `strand_values_n`. Autocal checks that these
per-strand values average to the reading. The negative-value rule applies to
each strand, so a negative strand under a positive mean is rejected or dropped.
The collector does not yet record total direction force or `M569.8`.

Readings in the trace use the same provenance rules as the snapshot above.
Each `force_readings` stream declares:
- its `quantity`
- its `source` (`simulator`, `sensor` or `firmware`) and `instrument`
- per-axis `locations`
- a `clock` and a `sample_time_ms` for every value
- an `alignment_tolerance_ms`

Simulator streams also give the scene `generation` and the physics step of each
value in `sample_ids`. Sensor streams give a `calibration`. Any converted value
carries `inference` with the raw quantity and unit, the conversion and its
assumptions, plus raw values when available. A value reduced from several
strands can list each strand's tension in `strand_values_n`, in the order of
`locations[axis].strands`. Those strands must be unique integer (path, segment)
identities.

When a stream's clock is the trace's `clock`, every sample time must lie
within `alignment_tolerance_ms` of its encoder read, and Autocal rejects the
stream otherwise. A stream on another clock, or in a trace that names none, is
kept with unknown alignment: its labels end in `:unaligned` and the summary
reports it. Asynchronous readings are never treated as synchronized.

Readings are tensile magnitudes, so a negative value, or a negative strand in
`strand_values_n`, is rejected as an offset, polarity or conversion error. A stream can instead declare
`negative_values: "unavailable"` to drop such samples as a stated processing
step; the summary counts them. Readings are never clipped to zero.

Ordinary calibration uses command and encoder history. Instrumented replay uses the station rules below and explicitly opens the raw archive or force sidecar. For example, run `.venv/bin/python -m autocal.tools.spool_replay_diagnostics sweeps.json sweeps.new_002.json.simulator-forces.json` with the sidecar whose rows match the session in the merged dataset. Extended recordings retain the full per-leg snapshots in their raw G-code reply events.

The quantities are:

| Trace quantity | Meaning | Allowed sources | Replay role |
| --- | --- | --- | --- |
| `proximal_strand_tension` | One strand at the drum | simulator, sensor | S5 winding input, used as is |
| `total_direction_force` | Pull on the mover along the axis, from distal legs or a mover-side sensor | simulator, sensor | G2 equilibrium input only |
| `nominal_direction_force` | Direction-equivalent estimate inferred at the drive, such as `M569.8` | firmware, simulator, sensor, with `inference` | Drive-side proxy, like a command |

A current-derived `M569.8` estimate is never a mover observation. With U=N=2 it
can report 80 N while the drum strand carries 20 N, the distal strand 17 N after
guide losses, and the mover 68 N. Static equilibrium takes an observed mover
force when present, otherwise the drive-side proxy (nominal estimate before
command). The winding replay takes, in order:
1. a proximal reading as is
2. the drive-side proxy projected by U·N
3. the equilibrium force projected by U·N

The last two assume ideal aligned reeving, equal parallel strands and no B1
loss. Each winding cell keeps a label naming its quantity and source, for example
`proximal:sensor`, `projected:proxy:nominal:firmware` or
`projected:observed:simulator`. A reading is never inverse-projected.

Each encoder interval winds at the force in effect at its closing read: the
command after that read, or a reading sampled with it. Changes within the
interval are not resolved. Instrumented replay accepts one proximal tension per drum. The legacy `measured_forces_n` field declares neither quantity nor source. Instrumented replay reports its availability without using its values.

When snapshots of one session are merged:
- Every per-row column must be in both and agree over the shorter one.
- Readings are append-only. Every stream of the earlier snapshot must sit at the
  same position in the later one, with the same metadata, and agree over the
  earlier rows.
- An axis location may go from null to known but never changes once known.
- A stream only in the later snapshot, such as a delayed first observation or a
  new scene generation, must be empty over the earlier rows.

The remaining gaps are tracked in
[A3](../PHYSICS_implementation_map.md#a3).

Ordinary calibration estimates loads from commands, encoder measurements and fitted geometry. Its effective parameters carry that force basis and operating envelope. Independently identified EA, bearing
loss and structural compliance require separately justified evidence.

## Executable reference

With holding torque 0.5 N·m, speed limit 100 rad/s and command −0.2 N·m, the drive model gives −0.2 at rest, −0.06 at −20 rad/s and −0.5 at the positive speed limit. These constants follow from command × max(0, 1 − |speed|/limit) − holding × speed/limit. A separate two-leg example has proximal tension 12 N, distal tensions 10 and 9 N and direction cosines 0.8, giving 15.2 N in the specified direction. The `winding_station` vectors carry the U=N=2 audit case and the 80/20/17/68 N case above through the Autocal replay, and `command_state` carries sign, sub-threshold, rejection and missing-reply cases through the collector trace. `snapshot_readings` carries two parallel 19 and 21 N drum strands from simulator encoder replies through the collector to the replay, which winds at their 20 N mean and gives the audit's 19.608 mm. The fixtures exercise signal semantics on synthetic inputs. Physical accuracy and sensor uncertainty require independent measurements.

[Reference vectors](../tests/fixtures/kinematics/force_observation.json) · [Executable checks](../tests/js/rrf/forceObservation.test.js) · [Replay checks](../autocal/tests/test_pose_fit.py) · [Trace checks](../autocal/control/tests/primitives/spool_trace.test.mjs) · [M8/X3 milestones](work_packages/M8-X3.md)
