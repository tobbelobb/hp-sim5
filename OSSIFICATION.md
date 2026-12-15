# Architectural ossification

Keep this list in impact order. Add a row when callers compensate for a shared defect. Name the observable behavior that would close it. Remove the row in the PR that fixes it and exercises that behavior.

| Known issue | Done when |
| --- | --- |
| [Autocal material payout](physics/work_packages/S5-S6.md) uses sweep LIFO, probe-local LIFO and instantaneous probe corrections for the same drum coordinates. | Sweep fit, VarPro and compliance use one material replay boundary and agree on the same recorded motion and known preload. Missing history carries an observable uncertainty or declared bound. |
| [Autocal force trace](physics/work_packages/M8-X3.md) bypasses the typed observation path and reinterprets proximal readings as direction force. | The same proximal tension reaches storage exactly once through either a measured-leg input or an explicitly projected ideal direction proxy. The trace distinguishes command, firmware reply and observed mode. |
| [Autocal home reference](physics/work_packages/S5-S6.md#open-gaps) has separate point-fit, VarPro stiffness and probe geometry terms. | At loaded home, changing EA affects neither zero material payout nor the reconstructed range. A separate range intercept is applied once and the legacy HP3 fallback has an explicit data gate. |
| [Span and drum limits](physics/work_packages/L1-L3-S3-S4.md) use rope EA to gate separate physical effects. The scene baker can also charge structural home deflection twice on mixed authored and derived inputs. | Independent span and radius effects survive the rigid-rope limit. Copying a derived rest length into the source leaves the other rest lengths and startup load unchanged. |
| [Cable hysteresis](physics/work_packages/L6-L7.md) uses one material for the whole world and includes structural deflection in the strain proxy. | Each cable follows its authored fraction and recovery time regardless of cable order or support deflection at fixed local strain. |
| [Forward and Klipper noise comparison](PHYSICS_implementation_map.md#a6) duplicates a 1:1 angular conversion for range noise. | Both runners use the supported per-axis transform or are retired in favour of the independent range-perturbation tests. |
| [Klipper live playback](tests/fixtures/klipper_failed_script/README.md) shares MCU log playback's physics buckets. The bridge buffers a whole script and rejects motion windows that risk history expiration. | Paired captures cover consecutive commands and a world rebuild. Longer scripts have measured limits for first-motion latency and memory while preserving history checks. |
| [Machine selection](autocal/control/primitives/machine_type.mjs) duplicates the catalogue. | Python and Node select the same firmware variant or report the same unsupported request. |
| [Calibration metadata](autocal/anchor_seed.py) has several readers for historical M666 fields. | Seed, fit and cost calculations resolve conflicting historical fields identically. |
| [Host storage](RRF/host/storage/MassStorageHost.cpp) exposes host path length to launchers. | A deeply nested virtual SD directory works without caller-created short paths. |
| [Research runtime](scripts/research_runtime.py) couples optional browser services to the native world. | Native reset preserves browser service availability and browser exit leaves native health intact. |
| [World configuration](research/architecture.md) overloads spool radii across entry points. | A caller can specify physical radii and estimator assumptions independently and verify both. |
| [Autocal fit dependencies](autocal/slideprinter_2d/filter_pass.py) spread through wildcard imports and module-level patches. | A test can supply the evaluator at one boundary and exercise the production evaluation path. |
