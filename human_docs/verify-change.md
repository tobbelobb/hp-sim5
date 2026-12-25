# Compare a change against published measurements

Use the repository's existing acceptance checks for recorded Autocal fits, blind payload sag and ISO 9283. The tool reads the local Git history ref once and writes each run to a fresh directory under `output/verification`. Fetch both refs before comparing against the latest published results.

```bash
git fetch origin main physics-benchmark-history
.venv/bin/python scripts/verify_change.py --suite recorded
.venv/bin/python scripts/verify_change.py --suite physics
.venv/bin/python scripts/verify_change.py --suite all --base origin/main
```

The recorded suite fits every clean, disturbed and noisy dataset. The physics suite runs the Rust sag test and rebuilds the tracked Wasm binary before replaying the measured paths. That build may change the working tree. Fresh measurements exercise the current checkout including local edits. The report lists the initial Git status and HEAD revision. Commit changes before running for reproducible provenance. Keep the normal integration tests and live Autocal benchmarks for changes affecting collection, firmware or convergence.

The recorded suite divides the machines between two scorer processes. The combined suite runs one scorer alongside the sag and Wasm checks. The two Cargo commands run in sequence. In `comparison.json`, `elapsed_s` measures wall time through comparison, including history lookup. The per-producer durations in `seconds` can overlap. Use the shell's `time` command to include interpreter startup and writing the final report.

To review two previously measured revisions without rebuilding or replaying anything, use their exact revisions. The archive retains the original commit IDs from before the December 25 rewrite. Use a full ID or a unique prefix of at least seven characters. This example compares the last original main revision with the slim checkout. Earlier runs may predate some required measurements.

```bash
.venv/bin/python scripts/verify_change.py --suite physics --base 7387b38a --archived c7baac42
```

Each line shows the candidate status and candidate minus baseline in that metric's original units. Inspect the two values, acceptance details, protocol and attempt in `comparison.json`. A negative error delta means a smaller error. Tiny floating-point differences or one passing measurement alone do not establish improvement. The tool does not infer a statistical threshold.

- Exit 0 means all expected series were comparable and candidate checks passed.
- Exit 1 indicates a candidate failure or measurement error.
- Exit 2 indicates incomplete baseline coverage or incompatible protocols when the candidate did not fail.

The comparison uses the latest attempt for each producer on each exact commit. An incomplete attempt cannot borrow earlier successes. A changed scoring protocol prevents a delta. Local logs and raw measurements are retained separately from published history. No network request or publication is part of the comparison.
