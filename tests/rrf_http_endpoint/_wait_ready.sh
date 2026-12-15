#!/usr/bin/env bash
# Poll the local rrf_simulator HTTP endpoint until it responds (fast replacement for `sleep 3`).
wait_for_rrf_http_ready() {
    local endpoint="$1"
    local server_pid="${2:-}"
    local attempts="${3:-200}"
    local i
    for ((i = 0; i < attempts; i++)); do
        if [[ -n "$server_pid" ]] && ! kill -0 "$server_pid" 2>/dev/null; then
            return 1
        fi
        if curl -sf --max-time 1 "$endpoint" -d "M115" -H "Content-Type: text/plain" >/dev/null 2>&1; then
            return 0
        fi
        sleep 0.05
    done
    return 1
}
