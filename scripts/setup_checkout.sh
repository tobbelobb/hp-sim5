#!/usr/bin/env bash
# Make a fresh clone or Git worktree ready for every test. Safe to repeat: it
# only adds what is missing. A worktree borrows from the main checkout.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
git_dir="$(git rev-parse --path-format=absolute --git-common-dir)"
main="$(dirname "$git_dir")"

if [[ ! -e .venv && -d "$main/.venv" ]]; then
  ln -s "$main/.venv" .venv
elif [[ ! -e .venv ]]; then
  python3 -m venv .venv
  .venv/bin/python -m pip install -r requirements.txt -r requirements-lint.txt -r autocal/requirements-jax-cpu.txt
fi

[[ -e node_modules ]] || npm ci

# The same submodules as in .github/workflows/nodejs.yml.
for path in klipper RRF/ReprapFirmware RRF/RRFLibraries RRF/CANlib \
    autocal/auto-calibration-simulation-for-hangprinter \
    forward-transform-dev/hangprinter-forward-transform \
    flex-compensation-dev/hangprinter-flex-compensation; do
  [[ -z "$(ls -A "$path")" ]] || continue
  copy=()
  [[ ! -d "$git_dir/modules/$path" ]] || copy=(--reference "$git_dir/modules/$path" --dissociate)
  git submodule update --init "${copy[@]}" -- "$path"
done

.venv/bin/python scripts/fetch_assets.py --group ci
.venv/bin/python scripts/build_test_artifacts.py native wasm
