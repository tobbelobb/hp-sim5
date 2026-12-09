# Physics Completion

[Published dashboard](https://tobbelobb.github.io/hp-sim5/physics/) · [Dashboard snapshot](dashboard.md) · [Agent JSON](dashboard.json) · [Semantic registry](semantic_registry.md) · [Implementation map](../PHYSICS_implementation_map.md) · [Shared kinematics fixtures](../tests/fixtures/kinematics/README.md)

The [phenomenon inventory](dashboard.md#phenomenon-inventory) covers every ID in PHYSICS.md, including implemented transforms, diagnostics and omissions. Map links expose gaps even for phenomena without an active package. Use the [space-by-space index](../Kinematics_spaces_lists.md#where-phenomena-enter-the-hierarchy) to locate a mechanism on the command or measurement path. CI checks the inventory against the overview matrix even for rows without an active package.

Each work package has a parent issue. Link contributing PRs with `Refs #NUMBER` and record decisions in the package. Edit layer coverage in the overview matrix of the detailed map. Record package membership, stage, parity and physical validation in `status.json`. Cite evidence by ID from `evidence.json`. Record what was measured, on which machine or fixture, with which revision and units. Keep historical values scoped to their original conditions.

Run `python3 scripts/generate_physics_dashboard.py` from the checkout to regenerate `dashboard.md` and `dashboard.json`. CI runs the same command with `--check` to validate references and detect stale outputs. To preview the HTML page, write it to another directory, e.g. `--output-dir /tmp/physics`. Add `--additional-history`, `--autocal-history` and `--coverage-history` to preview it with the branch histories, as in `scripts/physics_publish.sh render`. A change to the requested scientific scope belongs in the map and contract before promotion across implementations.

The six workflow stages describe the current activity. A new integration gap can
move a package back to integration while leaving verified parity for its existing
reference vectors intact. A maintainer can accept the model, reject it, or
approve a scoped exception. Follow the [physics development protocol](../.agents/skills/research-program/SKILL.md#physics-development-protocol)
for semantic changes. The implementation map and this dashboard record evidence
and decisions using the existing package and issue workflow.

## Progress and benchmark history

The dashboard lives at https://tobbelobb.github.io/hp-sim5/physics/. The Physics Completion workflow renders it from the registry and the benchmark branches and publishes it as `physics/index.html` on `deploy_flipper`. It also deploys the redirect in `physics/dashboard.html` for old links. `deploy.sh` preserves the dashboard across Vite deployments. The committed `dashboard.md` and `dashboard.json` contain the registry snapshot, so `--check` stays reproducible.

### What progress means

The **Progress plots** viewer at the bottom of the page plots the project's success criteria over the history of main. A tab per question, one track below, and a menu of its plots. A link to `#chart-ID` opens that plot.

| Track | Question | Measured by | Stored in |
|---|---|---|---|
| Simulator vs COPacabana ISO 9283 runs | How closely does hp-sim-3d reproduce the DaRUS-4614 FARO measurements? | [`measure_iso9283.mjs`](../scripts/reference_data/measure_iso9283.mjs): the eight [CircPath](../tests/fixtures/reference_data/circpath/README.md) cases (path accuracy) and the PlaneA cycle through ISO poses P1–P5, replayed from measured encoders and from firmware commands | `measurements.json` on `physics-benchmark-history` |
| Phenomenon coverage | How many phenomena does PHYSICS.md define, and how many does each layer model? | The overview matrix of the implementation map, replayed over the first-parent history of main ([`physics_progress.py`](../scripts/physics_progress.py)). A layer counts a phenomenon when its cell has an implemented (●) or gated (◐) clause. Mitigations, diagnostics, interfaces, exceptions and gaps do not count, so autocal excludes disturbances it only tolerates. Flex and forward-transform dev repos are hidden until selected | Git history (computed at render time) |
| Autocal accuracy | Are the applied firmware parameters right? | [`autocal_benchmark.py`](../autocal/tools/autocal_benchmark.py) in the Node.js CI benchmark lanes: largest anchor coordinate error, each anchor's distance from truth, and applied `M666 S` against the scene's elastic EA (L1) | `results.jsonl` on `benchmark-history` |
| Autocal robustness | Does autocal stay accurate when reality misbehaves? | [`robustness_benchmark.py`](../autocal/tools/robustness_benchmark.py) on recorded sweeps with pushed lines, outliers and encoder noise, plus the full-autocal benchmark machines with injected hysteresis, stick-slip and bearing friction | Both branches |
| Autocal speed | How long does a good calibration take? | Simulated machine time to finish and to reach 2 mm, and CI wall time, from the same benchmark runs | `results.jsonl` on `benchmark-history` |

Each progress metric is registered in `evidence.json` with a `track`. Its scope text is the chart note. The **Package metrics** section is a scorecard of the acceptance measurements behind individual work packages, grouped by package: each row gives the goal, the latest result per series with its limit outcome, the baseline and where the numbers come from, and expands to the scope, evidence and every recorded result. Most are single results transcribed from research reports into `history.json`, so they are not plotted over time. One of them is the blind COPacabana payload sag: the platform's elastic drop from 13.9 to 29.1 kg at PlaneA P1 (L1–L4 line stretch, not L8 catenary sag). CI still measures it on every commit, but it is a package check, not a headline track.

Parameter accuracy depends on every parameter having one definition. Each truth is named in the chart notes. When a fitted parameter absorbs an unmodelled phenomenon, such as `M666 S` taking up line hysteresis (L6), the absorption appears as an error on that parameter rather than hiding in a combined score.

### How CI records and publishes

On every pull request and push to main, three jobs measure the checkout independently: payload sag (Rust test), ISO 9283 (rebuilt WebAssembly solver) and recorded-sweep robustness (Python). Each job leaves its result and exit code even when it fails. [`physics_publish.sh`](../scripts/physics_publish.sh) appends one row per expected series with [`collect_physics_measurements.py`](../scripts/collect_physics_measurements.py). A missing or invalid value becomes an `error` row with its reason. A row has a numeric value, a status (`passed` and `failed` against the test limits, `reported` where no limit exists), the tested commit and its date, and a protocol fingerprint. The fingerprint covers the harness and fixture files, and for robustness also the exact sweeps, truth anchors and acceptance rule. Each observable is one line. A line never joins two protocols: it breaks where the fingerprint changes, and a marker at that revision names the protocol inputs that differ (for example an edited harness script). A revision measured under two protocols shows the newest successful attempt and names the other value. Revisions where every run failed are hatched bands; a latest run that failed shows as `failed` in the legend, which otherwise gives each line's latest value. Revisions before a chart's first value are left out of the plot but kept in its data table and CSV. Charts plot one equal step per main revision rather than calendar time, so bursts of commits do not compress into spikes. Autocal values that a successful run could not provide, such as a fit that never reached 2 mm or a parameter scored only later, are explicit gaps with their reason in the data table.

Pull requests upload a review dashboard that shows the candidate after the main history. On main, recording and rendering are scheduled differently. Recording is not replaceable work, so the `record` job has no concurrency group: GitHub keeps only one pending job per group and cancels the others. It appends to the tip of `physics-benchmark-history` and, if another writer pushed first, starts again from the new tip. The `render` job is replaceable, because each render reads whatever history exists when it runs. It shares a concurrency group with other renders, so a newer render may replace a pending one. It renders from the latest main registry with the autocal and coverage histories, stores the dashboard beside the measurements and publishes it to Pages, retrying on a moved branch. The dashboard artifact is uploaded after Pages, and acceptance is enforced last, so neither can stop publication.

Several attempts can measure one commit under one protocol: a CI rerun, or a backfill retry. The chart shows a measured value over an execution error, then the latest `recorded_at`. The note on that point counts the other failed attempts. History order carries no meaning.

The autocal accuracy and speed history is produced by `.github/workflows/nodejs.yml` (see [autocal/README.md](../autocal/README.md#headless-benchmark-history)). This workflow only reads it. Node.js CI usually finishes after Physics Completion, so its completion on main triggers a render-only run that republishes the page from the saved histories without measuring again. A manual dispatch with `render_only` does the same.

### Filling earlier history

Two scripts populate history from before the tracks existed. They write locally until `--publish`.

- `scripts/backfill_autocal_parameters.py` adds per-anchor and `M666 S` errors to earlier `benchmark-history` rows from the original local benchmark runs and CI artifacts. Use `--keep-downloads` to reuse fetched artifacts. Truth for stiffness and impaired scenarios comes from a scene that reproduces the hash in the run's manifest. Early nominal CI archives with only a log can supply anchors using the final coordinates in the log and the historical firmware config. The recomputed anchors must reproduce the recorded `accuracy_mm`. Enriched fields merge individually.
- `scripts/backfill_physics_measurements.py` measures earlier main commits for the ISO 9283 and robustness tracks. It runs today's harness against each commit's code in a temporary worktree and skips commits that changed none of the measured code. A commit is measured again until every expected observation of the chosen protocol has a value. Each attempt keeps its own rows.

Dispatch Physics Completion with `backfill` to run bounded shards and collect `physics-backfill-*` artifacts for review. Each includes the measurement rows and per-commit logs. Publish the reviewed rows to `physics-benchmark-history` and dispatch `render_only` on main to update Pages.

### Adding a metric

Register the metric in `evidence.json` with its unit, direction, scope, evidence and `map_ids`. Robustness metrics may leave `map_ids` empty because their disturbances are not phenomena. Give it a `track` to plot it under Progress. Add its producer to `collect_physics_measurements.py` so every expected series gets a row on every attempt. Only measured values are plotted. An unknown value or tolerance belongs in the metric's baseline. Use separate series for different machines, protocols, seeds or fixture revisions. Rows transcribed from reports go in `history.json` with a full tested commit and the inputs behind them.

#

### Recovering publication

If validation fails, the last published dashboard stays online and the next successful run includes the saved attempt. To recover after an interrupted deployment, rerun the Physics Completion workflow on main. To restore a specific snapshot, copy `dashboard.html` from the chosen `physics-benchmark-history` commit to `physics/index.html` on `deploy_flipper`, then rebuild Pages.

## How layer coverage is calculated

The generator reads the six implementation columns in the [overview matrix](../PHYSICS_implementation_map.md#overview-matrix). Each package selects its phenomena by `map_ids`. For each layer the dashboard reports the common mark across those phenomena. A layer with multiple marks is **mixed**, including a cell with separate marked clauses such as the diagnostic and gated terms in M6 autocal. Expand **Mechanisms and activation gates** in the HTML dashboard for the original cells.

| Mark | Coverage |
| --- | --- |
| ● | implemented |
| ◐ | gated |
| ≈ | mitigation or indirect compensation |
| ↗ | external driver interface |
| ◇ | diagnostic |
| ○ | missing |
| ⊘ | exception |
| ⊘? | proposed-exception |
| — | not-applicable |

For example, B1 is gated in the simulator. S5 and S6 have different simulator marks, so the winding package reports mixed. A gated model may run only during an injection experiment. A planning mitigation, diagnostic estimate or command to an external driver has its own mark. Its cell text identifies the precise capability. Package maturity, validation and the next milestone are separate assessments.
