# CLI preflight revalidation record

Objective: revalidate the non-moving command-line preflight route after command networking was enabled.

The associated preflight implementation is in revision `30e91632a2243cb215e9bcd87ee99f89ff593580`, as documented in the [parent notebook](../research.md). The world manifest records the loaded Python, JavaScript and bridge source hashes. The exact CLI test checkout is unknown. The [archive report](../../../archive/preflight-tests-verification.md) summarizes the revalidation findings.

Result: passed. The recorder handshake completed, the recording finalized and was readable; the world manifest records `end_step: 0`. See the [result JSON](native/preflight/18e77239896f47879cc8f675d05d334d/result.json), [world manifest](native/9f72214ee1774415a4ff65ac1d6ab73e/manifest.json), and [parent report](../report.md). This tooling check does not validate calibration accuracy.
