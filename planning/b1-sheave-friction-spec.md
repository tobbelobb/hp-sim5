# B1 sheave friction: one model at every level (working spec, closes A2)

Status: draft. Delete this file once the content has moved into PHYSICS_implementation_map.md (B1 row and section).

## Physics

A passive sheave whose bearing has friction torque `tau_b` and line radius `r` can only hold a
tension difference `|T_in - T_out| <= Delta`, where

    Delta = tau_b / r        [N]   (Coulomb; independent of line tension)

This is exactly the simulator's model: `friction()` in `engine.rs` caps the capstan ratio across a
passive wheel with `bearing:frictionTorque` at `1 + (tau_b/r)/T`, i.e. `T_hi - T_lo <= tau_b/r`
(plus a wheel-inertia term that vanishes at rest). Below the cap the wheel grips (sticks).

Rejected alternative: a proportional efficiency `eta` per sheave (ball-bearing load `~2T`). The
COPacabana 3.6 %/12.8 % numbers were fitted to static force closure only and do not distinguish a
constant from a proportional loss. The simulator is Coulomb. Pick Coulomb now; revisit if hardware
force readback (X3) shows load-proportional loss.

## Topology assumption shared by all levels

A path with mechanical advantage `U` is modelled as a canonical block-and-tackle:

    spool --(guy segment, tension T0)--> sheave 1 --strand 1--> sheave 2 --strand 2--> ... sheave U --strand U--> attachment

so strand `k` (k = 1..U) has passed `k` lossy sheaves. Pinholes and eyelets have no loss (B2 is
mu = 0 in Hangprinter scenes; stated as an assumption, see A10).

With motion direction `s` of the line at the spool:
- `s = +1`: line moving toward the spool (reeling in). Friction opposes, tension falls away from the spool: `T_k = T0 - k*Delta`.
- `s = -1`: paying out: `T_k = T0 + k*Delta`.
- At rest the wheels stick, and the profile stays where the last motion left it (the band is
  `|T_k - T_{k-1}| <= Delta`). Use the last nonzero direction; `s = 0` (equal tensions) only when no
  history is known.

Consequences, for a path with motor-side tension `T0`:
- Force on the effector along the path: `F = U*T0 - s*Delta*U(U+1)/2`.
- Strand stretch: `sum_k T_k * d_k / EA`. With equal strand lengths `d`, this is `F*d/EA`, so the
  strand stretch for a *given effector force* is unchanged; the guy segment and spool-side terms
  (S3/S4) see `T0 = (F + s*Delta*U(U+1)/2)/U` instead of `F/U`.
- For a *given motor torque* (torque mode, autocal collection, `M569.4`), the effector force and the
  strand stretch both drop by `s*Delta*U(U+1)/2`. This is the main autocal bias: HP5r top axis
  (U=4, Delta = 0.002/0.0065 = 0.31 N) loses about 3.1 N of about 40 N while reeling in.

The topology must be checked against the simulator scenes (which rolling links are anchor-side vs
effector-side) before relying on `k` counts. If a scene deviates, add a per-axis "sheaves before
strand 1" count rather than a per-scene special case.

## Parameter and names

One parameter per axis: sheave friction force `Delta` in newtons, default 0 (off; consistent opt-in
at every level, like G4).

| Level | Name |
| --- | --- |
| Sim | `bearing:frictionTorque` on each Wheel prim (existing); `Delta = tau_b / radius` |
| Flex / Fwd | `sheaveFriction[axis]` (N) |
| RRF | `M666 D` (N per sheave, per axis; letter currently unused) |
| Klipper | `winch_sheave_friction` (N, per axis) |
| Autocal | `PosePhysicalModel.sheave_friction_n` (fit one shared value; export per axis) |

## Where each level uses it

- Flex: when computing spool-side tension `T0` from the solved effector force (guy stretch, K, V),
  using the line's direction of motion for the move. Strand stretch unchanged.
- RRF `M569.4` (force -> torque) and `M569.8` (torque -> force): convert with the direction-aware
  relation above (sign from the requested/last motion; document what is used when static).
- Autocal: predicted per-point strand tension from commanded torque and per-line direction, used in
  the stretch model, VarPro, covariance and planning through `PosePhysicalModel`.

## Acceptance

1. T0 contract test: a simulator wheel chain with `bearing:frictionTorque` reproduces
   `T_k = T0 - s*k*tau_b/r` within solver tolerance, in both directions.
2. Offline replay of `hp5r-ts-20261201-abl-bearing-only` with oracle `Delta = 0.002/0.0065 N`:
   `|top Z| <= 1.15 mm` (the abl-clean-ea09 reference). Then with `Delta` fitted.
3. No regression on clean machines (Delta fitted near 0 on abl-clean-ea09).
