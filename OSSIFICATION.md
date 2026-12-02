# Architectural ossification

Keep this list in impact order. Add a row when callers compensate for a shared defect. Name the observable behavior that would close it. Remove the row in the PR that fixes it and exercises that behavior.

| Known issue | Done when |
| --- | --- |
| [Ellipsoid collection](autocal/ellipsoid_autocal.py) forwards aliases that can replace its planned sweep. | Every spelling of a stage-owned option yields the same effective collection plan and matching dataset metadata. |
| [Cable hysteresis](src/js/cable_joints_3d/rust_physics_engine.js) uses one material for the whole world. | Each cable follows its authored fraction and recovery time regardless of cable order. |
| [Klipper live playback](integrations/klipper/klipperPacerWorker.js) paces API streams by wall clock with its own bucketing, separately from the [MCU log player](integrations/klipper/klipperMcuCommandPlayer.js). | A Klipper API session and its MCU log produce the same per-step inputs. |
| [Machine selection](autocal/control/primitives/machine_type.mjs) duplicates the catalogue. | Python and Node select the same firmware variant or report the same unsupported request. |
| [Calibration metadata](autocal/anchor_seed.py) has several readers for historical M666 fields. | Seed, fit and cost calculations resolve conflicting historical fields identically. |
| [Klipper sessions](hp-sim-3d/app/externalCommandSocket.js) resume after a requested world change from the motion the page has queued. Klipper's count also includes motion still in the pacer worker, which the change discards. | A setting that rebuilds the world while a Klipper command still plays leaves the next command moving by its own steps. |
| [Host storage](RRF/host/storage/MassStorageHost.cpp) exposes host path length to launchers. | A deeply nested virtual SD directory works without caller-created short paths. |
| [Research runtime](scripts/research_runtime.py) couples optional browser services to the native world. | Native reset preserves browser service availability and browser exit leaves native health intact. |
| [World configuration](research/architecture.md) overloads spool radii across entry points. | A caller can specify physical radii and estimator assumptions independently and verify both. |
| [Autocal fit dependencies](autocal/slideprinter_2d/filter_pass.py) spread through wildcard imports and module-level patches. | A test can supply the evaluator at one boundary and exercise the production evaluation path. |

The research-agent and research-program related markdown files are a bit hard to maintain due to unclear ownership.
Ideally, the long-term ownership should be:

|Information	Authoritative source|
|Tool inputs, units and supported values	Runtime schemas|
|Physics and service ownership	Architecture document (research/architecture.md)|
|How to conduct research	Research skills|
|How to launch research	research/README.md|
|Current scientific understanding	Topic syntheses|
|Historical results	Original reports and archive|
