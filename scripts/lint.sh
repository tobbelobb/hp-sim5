#!/usr/bin/env bash
# Include new files locally, but never descend into submodules or archived runs.
set -euo pipefail
cd "$(dirname "$0")/.."

sources() {
  git ls-files -z --cached --others --exclude-standard -- "$@" \
    ':!research/output/**' ':!research/archive/**' ':!ai_docs/**' ':!human_docs/**' |
    while IFS= read -r -d '' file; do
      if [[ -f "$file" ]]; then printf '%s\0' "$file"; fi
    done
}

sources '*.js' '*.mjs' '*.cjs' '*.ts' | xargs -0 node_modules/.bin/oxlint --type-aware --tsconfig tsconfig.lint.json --deny-warnings --
sources '*.py' | xargs -0 .venv/bin/python -m ruff check --
sources '*.sh' | xargs -0 .venv/bin/shellcheck --severity=warning --
cargo clippy --locked --manifest-path src/wasm/cable_solver/Cargo.toml --all-targets -- \
  -A clippy::all -D clippy::correctness -D clippy::suspicious
