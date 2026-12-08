# Architectural ossification

Keep this list in impact order. Add a row when callers compensate for a shared defect. Name the observable behavior that would close it. Remove the row in the PR that fixes it and exercises that behavior.

| Known issue | Done when |
| --- | --- |
| [Autocal material payout](physics/work_packages/S5-S6.md) uses sweep LIFO, probe-local LIFO and instantaneous probe corrections for the same drum coordinates. | Sweep fit, VarPro and compliance use one material replay boundary and agree on the same recorded motion and known preload. Missing history carries an observable uncertainty or declared bound. |
| [Autocal force trace](physics/work_packages/M8-X3.md) bypasses the typed observation path and reinterprets proximal readings as direction force. | The same proximal tension reaches storage exactly once through either a measured-leg input or an explicitly projected ideal direction proxy. The trace distinguishes command, firmware reply and observed mode. |
| [Autocal home reference](physics/work_packages/S5-S6.md#open-gaps) has separate point-fit, VarPro stiffness and probe geometry terms. | At loaded home, changing EA affects neither zero material payout nor the reconstructed range. A separate range intercept is applied once and the legacy HP3 fallback has an explicit data gate. |
| [Span and drum limits](physics/work_packages/L1-L3-S3-S4.md) use rope EA to gate separate physical effects. The scene baker can also charge structural home deflection twice on mixed authored and derived inputs. | Independent span and radius effects survive the rigid-rope limit. Copying a derived rest length into the source leaves the other rest lengths and startup load unchanged. |
| [Ellipsoid collection](autocal/ellipsoid_autocal.py) forwards aliases that can replace its planned sweep. | Every spelling of a stage-owned option yields the same effective collection plan and matching dataset metadata. |
| [Cable hysteresis](physics/work_packages/L6-L7.md) uses one material for the whole world and includes structural deflection in the strain proxy. | Each cable follows its authored fraction and recovery time regardless of cable order or support deflection at fixed local strain. |
| [Forward and Klipper noise comparison](PHYSICS_implementation_map.md#a6) duplicates a 1:1 angular conversion for range noise. | Both runners use the supported per-axis transform or are retired in favour of the independent range-perturbation tests. |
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
