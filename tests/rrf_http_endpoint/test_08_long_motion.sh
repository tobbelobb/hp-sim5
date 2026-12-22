#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
if [[ "${RRF_SIM_PREBUILT:-0}" != 1 ]]; then
    .venv/bin/python scripts/build_test_artifacts.py rrf
fi
source tests/rrf_http_endpoint/_wait_ready.sh
PORT="${PORT:-8094}"
endpoint="http://127.0.0.1:$PORT/machine/code"
tmp=$(mktemp -d)
RRF/build/rrf_simulator --vsd RRF/run/vsd -c sys/config_hp4.g --server -p "$PORT" >"$tmp/server.log" 2>&1 &
pid=$!
cleanup() {
    kill "$pid" 2>/dev/null || true
    wait "$pid" || true
    rm -rf "$tmp"
}
trap cleanup EXIT
wait_for_rrf_http_ready "$endpoint" "$pid"

post() {
    curl -fsS --max-time 30 "$endpoint" -H 'Content-Type: text/plain' -d "$1"
}

for command in 'M109 S200' M83 'G92 X0 Y0 Z0' 'G1 Z50 F6000' 'G1 X-800'; do
    post "$command" >/dev/null
done

# curl checks Content-Length. Sum HP4's extruder rows to catch a lost prefix
# even if the server advertises the length of the shortened capture.
post 'G1 X800 F3000 E30' >"$tmp/move"
awk -F, '/^[0-9]+,/ { rows++; if ($2 == 44) e += $7 / 95.922 }
    END { print rows, "motion rows,", e, "mm extruded"
          exit !(rows > 10000 && e > 29.99 && e < 30.01) }' "$tmp/move"
post M114 | grep -q 'X:800.000'
echo 'PASS: long HP4 motion reply'
