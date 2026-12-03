# Research archive

These reports preserve dated implementation decisions, validation, and measurements.
Their claims apply to the code revisions and conditions in the reports. Some
referenced local artifacts were outside Git or were reorganized. Keep their
recorded paths as provenance and use [experiment lookup](../../.agents/skills/experiment-lookup/SKILL.md)
to find retained runs. Start with the [tools guide](../README.md) for current
instructions and the [research catalog](../catalog.md) for findings.

## Research runtime and collection

- [Robium and OmniSim integration rationale](../investigation.md)
- [Initial live integration](verification.md) and [interactive architecture verification](architecture-verification.md)
- Partial architecture sessions: [batch entry](session-architecture-batch/abstract.md), [resume](session-architecture-resume/abstract.md), [Viewer selection](session-architecture-viewer-validation/abstract.md), and [final Viewer check](session-architecture-viewer-final/abstract.md)
- [Failed native world startup with a stale build](session-2026-10-19-interactive-research-050ce13b/abstract.md)
- [Continuing RRF collection](native-collection-verification.md), [configurable worlds](configurable-worlds.md), and [preflight and supervised tests](preflight-tests-verification.md)
- [Headless autocal](headless-autocal-verification.md), [supervised full-autocal](autocal-jobs-verification.md), and [settling and layering follow-up](autocal-settling-review.md)
- Original decision journals: [headless autocal](headless-autocal-validation-notebook.md) and [extended recording validation](headless-extended-autocal-validation-notebook.md); see their provenance notes for unavailable trial artifacts.
- [Collection throughput](collection-performance.md) and [recording costs](autocal-recording-performance.md)

## Physics and performance

- [JavaScript profiling](headless-js-profiling.md) and [attachment reuse](attachment-calculation-reuse.md)
- [PBD constraint hotspot](pbd-constraint-hotspot.md) and [combined headless optimizations](session-2026-10-13-three-optimizations/report.md)
- [Solver-only Wasm](rust-wasm-solver.md), [full Wasm engine](rust-wasm-engine.md), [native Rust engine](rust-native-engine.md), and [native performance](native-performance.md)
- [HP4 Logo stability](hp4-logo-stability.md), [HP4 Squares substep bias](hp4-squares-substeps.md), [experimental motor update](faster-motor-update.md), and [removed pinhole gates](pinhole-gate.md)
- [HP3 reference failure and runtime bottlenecks](session-2026-10-10-improve-encoder-based-cdpr-autocalibration-in-hp-sim5-the-curren-1687b8ed/report.md) and [autocal covariance metrics](session-2026-10-10-improve-encoder-based-cdpr-autocalibration-in-hp-sim5-the-curren-76802a07/report.md)

## Autocal flag audit follow-ups

- [Solver diagnostics and HP3 truth](autocal-solver-lane01-integration.md)
- [Filter controls](autocal-filtering-lane02-integration.md)
- [Spool polish and inner cap](autocal-spool-lane03-integration.md)
- [Ranking and replay](autocal-ranking-lane04-integration.md)
- [Physical model cleanup](../output/session-autocal-physical-model-cleanup/report.md)
- [Planning and stopping](autocal-planning-lane06-integration.md)
