# CLI preflight record

Objective: verify the command-line preflight route without moving the attached world.

Source revision: base repository revision `06f190dde4626998f21e75c7634797641fa48fc2` plus the working tree, as recorded by the parent report; no separate CLI-only source snapshot was retained.

Result: passed. The command recorder handshake finalized and its RRD was readable. The associated HP4 world manifest records `end_step: 0`; this is a tooling check, not a calibration result. See the [result JSON](native/preflight/f07eeafd56aa479b8824ce04d19973fc/result.json), [world manifest](native/7cbc9c366958483ab1e7eab24ef78ed2/manifest.json), and [parent report](../report.md).
