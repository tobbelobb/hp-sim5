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

# Run every tool even after one fails, so a single run reports all findings.
status=0
sources '*.js' '*.mjs' '*.cjs' '*.ts' | xargs -0 node_modules/.bin/oxlint --type-aware --tsconfig tsconfig.lint.json --deny-warnings -- || status=1
sources '*.py' | xargs -0 .venv/bin/python -m ruff check -- || status=1
sources '*.sh' | xargs -0 .venv/bin/shellcheck --severity=warning -- || status=1
SHELLCHECK_OPTS=--severity=warning .venv/bin/actionlint -shellcheck .venv/bin/shellcheck || status=1
cargo clippy --locked --manifest-path src/wasm/cable_solver/Cargo.toml --all-targets -- \
  -A clippy::all -D clippy::correctness -D clippy::suspicious || status=1
exit "$status"
