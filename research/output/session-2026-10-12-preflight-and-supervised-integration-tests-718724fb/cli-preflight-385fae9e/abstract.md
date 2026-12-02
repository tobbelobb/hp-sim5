# CLI preflight smoke check

Status: complete.

## Abstract

The CLI `--preflight` route completed a non-moving recorder handshake, finalized
the isolated recording and read it back successfully. The checked result is a
tool-health check on the HP4 world at step zero; it does not validate calibration
accuracy. See the parent [preflight report](../report.md) for elapsed time and
the broader integration-test results.

## Topics

CLI preflight, recorder, tool check

## Tested hypotheses

| Hypothesis | Experiment IDs | Outcome | Evidence |
| --- | --- | --- | --- |
| CLI preflight completes without movement and produces readable recorder output | cli-preflight | Supported | [Result](native/preflight/f07eeafd56aa479b8824ce04d19973fc/result.json), [world manifest](native/7cbc9c366958483ab1e7eab24ef78ed2/manifest.json) |

## References

- [Research notebook](research.md)
- [Parent report](../report.md): exact command, timing, broader results and limits.
