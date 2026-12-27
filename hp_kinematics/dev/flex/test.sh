#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python="$(cd ../../.. && pwd)/.venv/bin/python"
make -C ../.. flex
"$python" test_forces.py
"$python" test_swivel.py
