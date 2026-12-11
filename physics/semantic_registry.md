# Physics semantic registry

We have shared conventions for quantities exchanged between physics transforms.
[PHYSICS.md](../PHYSICS.md) owns human intent, Goals, philosophy, modelling strategy, phenomenon inventory.
[Kinematics_spaces_lists.md](../Kinematics_spaces_lists.md) owns the numbered spaces, transform order and branch joins.
[force_observation.md](force_observation.md) owns force sample fields, station and clock metadata, and diagnostic instrumentation.
[autocal_observation.md](autocal_observation.md) owns admission of observations to ordinary Autocal.
[PHYSICS_implementation_map.md](../PHYSICS_implementation_map.md) owns the description of what currently works, and where gaps remain.

These documents apply the shared conventions below.

Length is in mm, angle in rad, time in s, mass in kg, force in N and torque in N·m at these boundaries. Convert native units explicitly. Positive payout releases material. Angle and torque use the right-hand rule about the named shaft. State the device, route, frame, reference event and sample clock where applicable. Keep commands, readings, sensor inferences, configured values, fits and simulator state distinguishable. Unknown and zero are different values. An encoder-window statistic and its last force reading can have different sample times.

| Quantity | Physical reference and owner |
| --- | --- |
| Driver current and torque | Current in A with stated phase/RMS convention. Distinguish requested torque, electromagnetic torque from calibrated current or a simulated drive, and net torque transmitted by the shaft. M3–M7 own the drive balance and S1 owns gearing. |
| Shaft angle, encoder zero and steps | Unwrapped reading about the motor shaft, its zeroing event, and the integer command are separate. The decoder owns the reading and epoch (X1/X2), command generation owns steps (X4), and S1 maps the motor angle to drum angle. |
| Drum running radius and arc | Radius in mm at the rope centreline, with a stated occupancy and unloaded or loaded condition. Drum rotation gives nominal arc. Held material can have a different rest length. S1–S3 own radius and arc, and S4 owns the winding strain law. |
| Force command, local tension and mover force | A direction command is a setpoint. Proximal, intermediate and distal tensile magnitudes refer to individual identified legs. The direction resultant is the projection of the unique carrying-leg forces in world coordinates. A direction-equivalent estimate inferred at the drive, such as `M569.8`, is a drive-side proxy and never an observation of the mover force. B1 owns transmission across the guide, G2/L4 own projection and equilibrium, M8 describes force realisation, and X3 owns force inference. [Detailed contract](force_observation.md) |
| Routed length, pose and rest payout | Pose maps tool coordinates to world coordinates, both in mm. Identify guide entry/exit, attachment and measured landmark separately. G1–G4 own the loaded route. S4–S6 transform nominal drum arc and winding state to unstretched material payout from a stated epoch. Declare the projection for axis-equivalent mm. |
| Rope rigidity and structural compliance | L1 owns local rope extension. Intrinsic EA in N is a force per unit axial strain at a stated material regime, with tangent/secant specified for L2. L3 owns support deflection. Path compliance in mm/N of strand tension and direction compliance in mm/N of direction force are separate. For identical independent parallel paths and ideal aligned reeving only, `C_axis = C_path/(U²N)`. |
| Home extension and range intercept | G5 owns reversible extension at a specified mechanical home pose and home load. A fitted additive range intercept can absorb multiple effects. G6 denotes physical slack at that reference when independently identified. X1 owns encoder zero. |
| Winding and material state | S5 owns stored drum occupancy and rest material by winding interval, using proximal tension or a declared proxy. S6 owns the prewound baseline and its uncertainty. L6/L7 own recoverable strain and long-term material length change. A coordinate rebase alone establishes neither load nor material history. |

## Maintainer approval

The maintainer approved this registry and requires explicit approval for changes to physical meaning, units, sign, station, frame, reference, provenance or transform ownership.
Update this file and the affected contract in the same PR.
State the changed meaning in one sentence and link a case that varies the affected quantity independently.
Reinterpreting a saved field also requires approval.
Implementation, evidence, and coverage changes within the existing contract use the normal workflow.
[Decision record](../research/output/session-2026-12-08-physics-semantic-integrity-audit/report.md#maintainer-decisions)

`.github/CODEOWNERS` routes changes to the contract documents and the ownership file. Expanding permissible Autocal observations requires the explicit approval defined in the Autocal contract.
The maintainer is responsible for allowing a semantic change to merge once their explicit decision on the specific change is recorded in the PR.
The maintainer can state the decision in the PR or in a supervised conversation.
In the latter case, quote the decision in the PR, link the conversation when available, and identify the wording or contract it covers.
Agents may transcribe that decision.
An agent's activity under the maintainer's account, an automated review, or a merge cannot establish human approval.

GitHub code-owner review can supplement this record when a separate reviewer is available. The PR author cannot approve their own PR through GitHub review. [GitHub CODEOWNERS](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/customizing-your-repository/about-code-owners) · [Required reviews](https://docs.github.com/en/pull-requests/how-tos/review-pull-requests/approving-a-pull-request-with-required-reviews)
