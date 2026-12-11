# Reproduce the paired experiments

Use Linux with Node 24.14.1 and the repository Python environment (3.12.3 in these runs). Run from the repository root. The full matrix needs space for separate native logs, sweep traces and firmware readback for each case. Each case must start in a fresh output directory.

## Closed loop

The calibration implementation is commit `1b5107ed8a143e57f2dbdf5557066dede6e72ae9`. The control starts from `12f6364be91135be9f68636e82884649b1ef9e60` and uses the same winding input boundary. Set up both checkouts with the repository dependencies. Build the firmware and physics once and reuse the exact binaries in the control. The experiment runner resolves the binaries at the two paths shown below.

```bash
repo=$PWD
evidence=$repo/research/output/session-2026-12-11-autocal-path-validation/evidence
baseline=$(mktemp -d)
git worktree add --detach "$baseline" 12f6364be91135be9f68636e82884649b1ef9e60
git show 6463814c:autocal/spool_replay.py > "$baseline/autocal/spool_replay.py"
.venv/bin/python scripts/build_test_artifacts.py rrf native
ln -s "$repo/.venv" "$baseline/.venv"
ln -s "$repo/node_modules" "$baseline/node_modules"
ln -s "$repo/RRF/build" "$baseline/RRF/build"
ln -s "$repo/src/wasm/cable_solver/target" "$baseline/src/wasm/cable_solver/target"
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cases=(hangprinter_3 hangprinter_3_hyst_stickslip hangprinter_5_pulley_reduced_hyst_stickslip held3 held4 held5r fresh3 fresh4 fresh5r confirm5r)
.venv/bin/python "$evidence/closed_loop.py" output/path-validation "${cases[@]}"
(cd "$baseline" && .venv/bin/python "$evidence/closed_loop.py" output/path-validation "${cases[@]}")
```

All scored simulator runs used native solver SHA-256 `fa41799835fe93e71cf983179b40d59babc7b9d05de2c579f3ca88ab826301f5` and firmware `1e19344f6aa5bb1ff999473637b7127068fd60f207da6702b61a4b792ccf875e`. Rebuilding with another toolchain can change trajectories. Each local run writes its input scene, full sweep data, log, headless manifest and result under its case name. The committed summary includes baked scene and firmware configuration hashes for matching the arms.

## Full change against unmodified main

The three standard cases use the entire calibration from main at `94e1c9fb` and the rebased PR implementation at `3b9b996d`. Start in the PR checkout. The external runner imports each checkout's calibration and launches a fresh headless controller for each case. Both arms share the prebuilt firmware and physics artifacts from the preceding section.

```bash
repo=$PWD
evidence=$repo/research/output/session-2026-12-11-autocal-path-validation/evidence
main_tree=$(mktemp -d)
git worktree add --detach "$main_tree" 94e1c9fb
for rel in .venv node_modules RRF/build src/wasm/cable_solver/target; do
  ln -s "$repo/$rel" "$main_tree/$rel"
done
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
standard=(hangprinter_3 hangprinter_3_hyst_stickslip hangprinter_5_pulley_reduced_hyst_stickslip)
(cd "$main_tree" && .venv/bin/python "$evidence/closed_loop.py" output/pr202-main "${standard[@]}")
.venv/bin/python "$evidence/closed_loop.py" output/pr202-candidate "${standard[@]}"
```

## Archived data

The two compressed JSON files in this PR contain the recorded measurements, winding history and fit settings. Run all four comparisons directly from the checkout.

```bash
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
evidence=$PWD/research/output/session-2026-12-11-autocal-path-validation/evidence
mkdir -p output
.venv/bin/python "$evidence/replay.py" "$evidence/hp3-2f337256.json.xz" output/old-replay.json
.venv/bin/python "$evidence/replay.py" "$evidence/hp3-a6d10e83.json.xz" output/current-replay.json
.venv/bin/python "$evidence/replay.py" "$evidence/hp3-a6d10e83.json.xz" output/biased-replay.json --bias-mm 1.5
.venv/bin/python "$evidence/replay.py" "$evidence/hp3-a6d10e83.json.xz" output/delayed-replay.json --bias-mm -1 --after-active 3
```

To audit provenance or repeat the timing on the original JSON, download the source CI artifacts. GitHub Actions artifact access requires an authenticated account and is subject to retention. Compare the source file hashes with [the input manifest](evidence/recording_inputs.json). The packer removes simulator load snapshots and retains only the initial fitter settings from the log.

```bash
mkdir -p output/path-validation-inputs
for pair in 2f337256:48608087524 a6d10e83:48659499172; do
  rev=${pair%:*}
  gh run download "${pair#*:}" -R tobbelobb/hp-sim5 -p 'benchmark-hangprinter_3_hyst_stickslip-1' \
    -D "output/path-validation-inputs/$rev"
  source_dir=$(dirname "$(find "output/path-validation-inputs/$rev" -name sweeps.json -print -quit)")
  .venv/bin/python "$evidence/pack_recording.py" "$source_dir" "output/hp3-$rev.json.xz"
  cmp "$evidence/hp3-$rev.json.xz" "output/hp3-$rev.json.xz"
done
current=$source_dir
source_file=$repo/$current/sweeps.refining_bootstrap.json
.venv/bin/python "$evidence/planning_cost.py" "$source_file" output/candidate-cost.json
(cd "$baseline" && .venv/bin/python "$evidence/planning_cost.py" "$source_file" output/control-cost.json)
```

The previous-policy replay calls the same point fitter with the rough-path stopping signal disabled. It uses the pre-existing newest-trusted-jackknife selection at termination. The online comparisons instead run the separate control checkout and choose their own next moves.
