# B1 sheave friction in the transforms and firmware (working spec, rest of A2)

Status: draft. The model, the reeving counts and the autocal side are in
PHYSICS_implementation_map.md (B1 section). This file keeps only the levels that do not have it yet.
Delete it once Flex, Fwd, RRF and Klipper implement D.

## Parameter

One value per axis, `D = Delta * sum(n_k)`, the saturated force loss per line (N). Default 0 means
off, a consistent opt-in at every level, like G4. Autocal already exports it per axis as
`sheave_friction` in its summary. `D` is exactly what Flex, Fwd and firmware need: `T0 = (F_line + s*D)/U`.

What the exported D is worth:
- It is a saturated estimate. It assumes every moving line slips by the full band, which a wheel
  sticking inside its band does not.
- Its accuracy rests on the compliance probe. The pair gaps also carry line stretch, so Δ moves
  with the fitted EA, about +0.34 N per unit log EA on the worn HP5r run (`d_delta_d_log_ea_n` in
  the fit output).
- At the true anchors and EA, the worn HP5r pairs give Δ = 0.3073 N against 0.3077 N. The probe's
  EA is the weak link: it is 33% high with worn wheels (A2 in the map).
- Autocal fits and exports it only on machines whose wheel counts are verified against the scene,
  which for now means only HP5r.

| Level | Name |
| --- | --- |
| Flex / Fwd | `sheaveFriction[axis]` = D (N per line) |
| RRF | `M666 D` = D per axis (letter currently unused) |
| Klipper | `winch_sheave_friction` = D per axis |

## Where each level uses it

- Flex: when computing spool-side tension `T0` from the solved effector force (guy stretch, K, V),
  using the line's direction of motion for the move. Strand stretch unchanged.
- RRF `M569.4` (force -> torque) and `M569.8` (torque -> force): convert with the direction-aware
  relation (sign from the requested/last motion; document what is used when static).

Position-mode (printing) effect at fixed effector force: equal parallel strands keep their summed
stretch, and only `T0` changes, by `s*D/U` (0.31 N lower, 0.77 N top on HP5r). That gives about
4 um of guy stretch and 22/56 um per metre of travel through K/V. That is small, but nonzero.

## Acceptance

Transform T0: `D = 0` is bit-identical to today; T0 shift `s*D/U` feeds guy/K/V; config round-trip;
force command and readback units and signs. T1: cross-level parity with a fixed branch.
