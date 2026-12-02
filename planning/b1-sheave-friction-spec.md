# B1 sheave friction: one model at every level (working spec, closes A2)

Status: draft. Delete this file once the content has moved into PHYSICS_implementation_map.md (B1 row and section).

## Physics

A passive sheave whose bearing has friction torque `tau_b` and line radius `r` can only hold a
tension difference `|T_in - T_out| <= Delta`, where

    Delta = tau_b / r        [N]   (Coulomb; independent of line tension)

This is exactly the simulator's model: `transport()` in `engine.rs` holds a passive wheel with
`bearing:frictionTorque` to `T_hi - T_lo <= min(tau_b/r, (e^{mu theta} - 1) T_lo)` on the step's
tensions (plus a wheel-inertia term that vanishes at rest). Inside that band the wheel sticks.

Rejected alternative: a proportional efficiency `eta` per sheave (ball-bearing load `~2T`). The
COPacabana 3.6 %/12.8 % numbers were fitted to static force closure only and do not distinguish a
constant from a proportional loss. The simulator is Coulomb. Pick Coulomb now; revisit if hardware
force readback (X3) shows load-proportional loss.

## Topology (reviewed)

Each force-carrying strand `k` of a path has passed `n_k` lossy wheels, counted from the spool. The
counts follow from the reeving and are not derivable from `U` alone:

| Path | Spans, spool to end (wheels passed) | Strand counts `n_k` | `sum n_k` |
| --- | --- | --- | --- |
| HP5r lower, U=2 | spool -> anchor (0, guy) -> effector pinhole (0, strand) -> effector wheel (0) -> effector wheel (1) -> effector pinhole (2) -> anchor (2, strand) | [0, 2] | 2 |
| HP5r top, U=4 | spool -> anchor wheel (0, guy) -> effector wheel (1) -> anchor wheel (2) -> effector wheel (3) -> attachment (4) | [1, 2, 3, 4] | 10 |

Pinholes and eyelets have no loss (B2 is mu = 0 in Hangprinter scenes; an assumption, see A10). The
guy segment has count 0 on both, so it carries the spool-side tension `T0`.

During bearing-limited travel with direction `s` of the line at the spool (+1 reeling in):
`T_k = T0 - s*n_k*Delta`. Per line (rope):

    F_line = U*T0 - s*Delta*sum(n_k) = U*T0 - s*D,    D = Delta*sum(n_k)

The line radius is the effective one: wheel radius plus half the cable width when layering is on.
HP5r (`tau_b` = 0.002 N·m, r = 6.5 mm): Delta = 0.3077 N with layering off (the archived runs) and
0.2667 N with the 7.5 mm layering default. At 0.3077 N: D = 0.62 N per lower line and 3.08 N per
top line; with 2 and 4 lines per axis the whole-axis saturated loss at fixed spool torque is 1.23 N
lower and 12.3 N top.

At rest the wheels stick and each tension difference can be anywhere inside its band. The last
resolved motion of the line is only a proxy, and a torque step can leave wheels stuck or reverse
them. Where the direction is unresolved, treat `s` as unknown (0, or an interval).

Position-mode (printing) effect at fixed effector force: equal parallel strands keep their summed
stretch, and only `T0` changes, by `s*D/U` (0.31 N lower, 0.77 N top). That gives about 4 um of guy
stretch and 22/56 um per metre of travel through K/V. That is small, but nonzero.

## Parameter and names

Physical parameter: `Delta` (N per lossy wheel). Transform and firmware parameter: one per axis,
`D = Delta * sum(n_k)`, the saturated force loss per line (N), default 0 (off; consistent opt-in at
every level, like G4). `D` is exactly what Flex, Fwd and firmware need (`T0 = (F_line + s*D)/U`).

| Level | Name |
| --- | --- |
| Sim | `bearing:frictionTorque` on each Wheel prim (existing); `Delta = tau_b / radius` |
| Flex / Fwd | `sheaveFriction[axis]` = D (N per line) |
| RRF | `M666 D` = D per axis (letter currently unused) |
| Klipper | `winch_sheave_friction` = D per axis |
| Autocal | `PosePhysicalModel.sheave_friction_n` = Delta (fit one shared value); export `D` per axis using the per-axis `sum(n_k)` |

## Where each level uses it

- Flex: when computing spool-side tension `T0` from the solved effector force (guy stretch, K, V),
  using the line's direction of motion for the move. Strand stretch unchanged.
- RRF `M569.4` (force -> torque) and `M569.8` (torque -> force): convert with the direction-aware
  relation above (sign from the requested/last motion; document what is used when static).
- Autocal: predicted per-point strand tension from commanded torque and per-line direction, used in
  the stretch model, VarPro, covariance and planning through `PosePhysicalModel`.

## Acceptance

1. Simulator T0: a wheel chain with `bearing:frictionTorque` reproduces `T_k = T0 - s*n_k*tau_b/r`
   in both saturated directions; sub-limit stick after reversal; zero-loss links unchanged. T1 on
   the HP5r topology: span tensions and total spool torque during reel-in, payout and a held-spool
   force step.
   Transform T0: `D = 0` is bit-identical to today; T0 shift `s*D/U` feeds guy/K/V; config round-trip;
   force command and readback units and signs. T1: cross-level parity with a fixed branch.
2. Offline replay of `hp5r-ts-20261201-abl-bearing-only` with oracle `Delta = 0.002/0.0065 = 0.3077 N` (layering off):
   `|top Z| <= 1.15 mm` (the abl-clean-ea09 reference). Then with `Delta` fitted.
3. No regression on clean machines (Delta fitted near 0 on abl-clean-ea09).
