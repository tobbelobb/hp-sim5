# Architectural ossification

Keep this list in impact order. Add a row when callers compensate for a shared defect. Name the observable behavior that would close it. Remove the row in the PR that fixes it and exercises that behavior.

| Known issue | Done when |
| --- | --- |
| [Ellipsoid collection](autocal/ellipsoid_autocal.py) forwards aliases that can replace its planned sweep. | Every spelling of a stage-owned option yields the same effective collection plan and matching dataset metadata. |
| [Cable hysteresis](src/js/cable_joints_3d/rust_physics_engine.js) uses one material for the whole world. | Each cable follows its authored fraction and recovery time regardless of cable order. |
| [Stream origin](hp-sim-3d/app/remoteSpoolSystem.js) is taken from a new session's first `Move` per axis, discarding that move's own steps. | A session's first move after a reset or reconnect reaches its full target. |
| [File player workers](integrations/shared/firmwarePlayerWorker.js) accept a second upload while one still plays, and both share the player's state. | A second upload to a busy player is refused or replaces the first entirely. |
| [Klipper live playback](integrations/klipper/klipperPacerWorker.js) paces API streams by wall clock with its own bucketing, separately from the [MCU log player](integrations/klipper/klipperMcuCommandPlayer.js). | A Klipper API session and its MCU log produce the same per-step inputs. |
| [Machine selection](autocal/control/primitives/machine_type.mjs) duplicates the catalogue. | Python and Node select the same firmware variant or report the same unsupported request. |
| [Calibration metadata](autocal/anchor_seed.py) has several readers for historical M666 fields. | Seed, fit and cost calculations resolve conflicting historical fields identically. |
| [Host storage](RRF/host/storage/MassStorageHost.cpp) exposes host path length to launchers. | A deeply nested virtual SD directory works without caller-created short paths. |
| [Research runtime](scripts/research_runtime.py) couples optional browser services to the native world. | Native reset preserves browser service availability and browser exit leaves native health intact. |
| [World configuration](research/architecture.md) overloads spool radii across entry points. | A caller can specify physical radii and estimator assumptions independently and verify both. |
| [Autocal fit dependencies](autocal/slideprinter_2d/filter_pass.py) spread through wildcard imports and module-level patches. | A test can supply the evaluator at one boundary and exercise the production evaluation path. |
