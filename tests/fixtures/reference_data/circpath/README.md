# COPacabana circular-path reference

The [contract](contract.json) connects the physical cases, their observable and the hp-sim-3d acceptance limits to the [implementation map](../../../../PHYSICS_implementation_map.md#executable-hardware-references). The recordings cover STD and APC25/50/75 with 13.9 and 29.1 kg total moving mass. Reichenbach, Clar, Pott and Verl recorded the eight winches and an independently tracked reflector. These CSVs are derived from their CC BY 4.0 [replication data](https://doi.org/10.18419/darus-4614) for the [2025 investigation](https://doi.org/10.1007/978-3-031-94608-0_17).

## Run a case

From the repository root, run one case with the shipped WASM solver or rebuild it to test a solver change.

```sh
npm run build:wasm
node scripts/reference_data/replay_4614_circpath.mjs 20_Std_Load13900
```

CI runs all eight uncalibrated cases against the rebuilt solver with `node --test tests/benchmark/copacabana_circpath.test.mjs` and the headline calibrated held-out score (fit frame scale, home offset and encoder scale on `20_Std_Load13900` PlaneA, then score blind on the 7 other PlaneA runs and all 8 CircPath runs) with `node --test tests/benchmark/copacabana_calibrated.test.mjs`. The Physics Completion workflow records both for every main commit with `scripts/reference_data/measure_iso9283.mjs` and plots the calibrated held-out score as the headline on the [published dashboard](https://tobbelobb.github.io/hp-sim5/physics/). Each test prints its physical errors and fails on an incomplete drive or an exceeded limit. The absolute uncalibrated limits are 35 mm RMS and 65 mm peak over a roughly 1.7 m diameter trajectory. Each case must also stay within 0.5 mm RMS and 1 mm peak of its recorded WASM result. These one-sided engineering allowances preserve the observed gains while admitting small numerical shifts and improvements. The baseline revision, binary hash and eight measured error pairs are in the contract. Those bounds allow model discrepancy on this machine. A passing run establishes neither individual parameter accuracy nor printer positioning tolerance.

## Inputs and comparison

- **Drive.** Each [case](cases.json) includes a 597-sample, 100 Hz window from the start of robot Export 1. The eight signed payout columns are measured encoder displacements in metres relative to sample zero. Axis order is A, B, C, D, I, J, L, O. The reference adapter divides by the scene drum radius and linearly interpolates onto the production 2 ms solver clock. It verifies realised angles on every driven step.
- **Initial conditions.** The circle recording begins away from home. The adapter translates the rigid assembly to the controller’s first reconstructed position, assumes nominal orientation, sets payload mass and seeds each span from its own first winch reading multiplied by √2. It assumes the same tension in stored line and at the platform as at the winch, and settles for one second. Storage history, distal tension, initial twist and payload inertia were not independently measured here. Geometry, rope stiffness and material settings come from the catalog scene for every case.
- **Observable.** Positions are home-relative displacement in metres in machine XYZ. Registration uses the six FARO survey marks and subtracts each experiment’s own mean CircPath_Home_Z600 position. Subtract the reflector’s home position from simulated reflector coordinates. Its physical offset from the platform centre matters when the body rotates.
- **Winch forces.** Each row preserves eight concurrent raw proximal readings in logged newtons. Only the initial values enter the plant. Comparing subsequent readings with predicted distal tension requires the sensor geometry and a transmission model.
- **Clock.** Robot and tracker clocks are independent. For each of ten revolutions, align one descending crossing of workspace-centre X on the positive-Y half-circle to the first revolution of the reconstructed robot pose. Retain the time intervals elsewhere around the circle. This measures shape and timing relative to that landmark and absorbs a constant phase offset there. The scorer compares the driven first lap to the first FARO lap point by point, in millimetres. The controller-pose RMS is a baseline using the robot’s logged reconstructed position translated by the fixed home reflector offset. It shows what a rigid, nominal-orientation reconstruction already explains. The additional landmark metrics compare the mean of ten aligned FARO laps with the first target and report maximum mean distance from the mean plus three sample standard deviations.
- **Publication comparison.** The separate `publication_alignment` measurements follow the authors’ dynamic filter, segmentation, endpoint padding and averaging in `analyze.py` and `main.py:path_accuracy`. The available segment counts used for each metric are recorded. Those hardware accuracy and repeatability measurements describe the closed-loop robot. The solver receives the measured motion produced by the controller and is scored only on its independent reflector prediction.

## Reuse in another layer

Consume the initial conditions and payout columns from the case, predict the same reflector observable, and write a CSV with the header `time_s,x_m,y_m,z_m`. Preserve the 100 Hz clock and all samples. The standalone scorer reads the prediction without loading the simulator.

```sh
node scripts/reference_data/circpath_contract.mjs 20_Std_Load13900 predictions.csv
```

An optional final layer name applies that layer’s registered limits and returns a failing exit status when exceeded. An adapter with a different observable or quasi-static assumptions needs its own applicability and error bound. Register a layer in the contract when its test actually runs. The measured tracker and mean columns are scoring data and must stay out of the prediction inputs.

## Regenerate

The raw files stay outside Git. Pass the directory containing the robot and tracker subdirectories.

```sh
.venv/bin/python scripts/reference_data/extract_4614_circpath.py --base /path/to/exp-apc_darus-upload/experiments
```

The shared registration record in the [case manifest](cases.json) gives the tracker-to-machine rotation, translation in metres and SHA-256 for the reference geometry and six surveyed points. The extractor records raw input hashes per case, checks continuous coverage, and writes the portable fixtures and case index. Regeneration publishes content-addressed CSVs before atomically replacing the manifest. Previous CSVs remain readable by processes using an older manifest. Interrupted runs can leave unreferenced CSVs, which can be removed during offline cleanup. Before checking the current manifest and deleting unreferenced CSVs, stop all readers and publishers using that destination and keep them stopped until cleanup finishes. The acceptance limits are maintained separately from extraction. Changes to limits should explain the change in physical error against the same measurements.
