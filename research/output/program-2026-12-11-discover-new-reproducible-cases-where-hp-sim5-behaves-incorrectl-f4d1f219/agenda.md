# Discover new, reproducible cases where hp-sim5 behaves incorrectly

Base: PR #203 branch `autocal/hardware-observations` at 01071e99, worktree `../hp-sim5-failhunt`, branch `research/sim-failure-hunt`.
Rules: do not fix; each finding needs the smallest reproducer, the expected value with its justification, the observed value, and a novelty check against the catalog, gaps notes and implementation map.

## Acceptance bar for a finding

- Reproduces from a committed script in under ~2 minutes where possible.
- States the oracle (analytic, independent implementation, contract text, or invariant) and why it is authoritative.
- Quantifies the failure (magnitude, threshold, where it starts) and rules out "known, documented limitation".

## Investigations

| Area | Investigation | Status |
| --- | --- | --- |
| A. Solver physical invariants (parity, statics, passivity, symmetry, units) | session-...-0200df0d | done: 2 findings, verified by manager |
| B. Kinematics/flex transform parity RRF / Klipper / JS / Python | session-...-f86e2a55 | done: 7 findings, verified by manager |
| C. Autocal (PR #203) boundary, replay, winding and firmware application | prepared | running |
| D. Firmware–simulator integration and telemetry (does the sim realise what RRF commands and report what hardware would) | prepared | running |

## Current understanding

Verified findings (all reproducers rerun by the manager, all exit 1):

- A1 (medium, latent): a cable group with > 64 constraint rows fails its first step (`Unconverged`) at production stiffness on a light body; worn HP5r reaches 44 rows.
- A2 (low): static tension/pose bias proportional to g·dt² from predicted-pose linearisation.
- B1 (high): RRF reports motor mm as X/Y/Z after a failed forward transform; the next 0.1 mm move commands up to 227 mm of line.
- B2 (high): rejected wrong-count M666 arrays partially apply (−47 mm of line on A); config typos boot an unrequested machine.
- B3 (medium, Autocal-facing): Autocal per-anchor Q export silently truncated by RRF to Q[0]; live state is left modified after Autocal's readback check fails.
- B4 (latent): Klipper drum radius 12.75× too small on geared winches unless `gear_ratio` is used.
- B5 (low): RRF default 1500 mm print radius rejects 1.2–6.6 % of reachable volume Klipper accepts.
- B6 (medium): RRF default tables cover 5 of 8 anchors.
- B7 (low/medium): RRF M666 accepts meaningless values (negative R, H0, W−1, …).

Negative results: native/Wasm parity, mirror/handedness symmetry, energy passivity, RRF–Klipper full force-solver parity, RRF IK→FK round trip all held.

Pattern: firmware parameter ingress (M666) and failure paths are the richest seam; the solver core is robust in the tested regimes.

## Next decision

Run C (Autocal boundary, replay, winding, firmware application) and D (firmware–simulator integration). Then decide whether a second round has enough value.
