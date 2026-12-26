#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python="$(cd ../../.. && pwd)/.venv/bin/python"
make -C ../.. forward
"$python" test_forward.py
"$python" test_workspace.py

if [[ "${1:-}" == --compare ]]; then
  make -C ../.. comparisons
  "$python" run_tests.py
fi
