#!/bin/bash
# Shared steps of the Physics Completion workflow, runnable locally with the same arguments.
#
#   physics_publish.sh candidate RESULT_DIR HISTORY.json ATTEMPT COMMIT
#       Append the sag, iso9283 and robustness results in RESULT_DIR (KIND.json + KIND.exit)
#       to HISTORY.json. A pull request starts from a copy of the main-branch history so the
#       review dashboard shows the candidate beside it. Writes accepted=true|false to
#       $GITHUB_OUTPUT when set.
#   physics_publish.sh render HISTORY.json OUTPUT_DIR REVISION
#       Render dashboard.{html,json,md} with the autocal history from benchmark-history and
#       the coverage history of the current checkout (needs full Git history).
set -euo pipefail
cd "$(dirname "$0")/.."

case "$1" in
  candidate)
    result_dir=$2 history=$3 attempt=$4 commit=$5
    if [[ ! -e "$history" ]]; then
      if git ls-remote --exit-code origin refs/heads/physics-benchmark-history >/dev/null; then
        git fetch --depth=1 origin refs/heads/physics-benchmark-history
        git show FETCH_HEAD:measurements.json > "$history"
      else
        echo '[]' > "$history"
      fi
    fi
    accepted=true
    for kind in sag iso9283 robustness; do
      exit_code=$(cat "$result_dir/$kind.exit" 2>/dev/null || echo 1)
      output=$(python3 scripts/collect_physics_measurements.py "$kind" "$result_dir/$kind.json" "$history" \
        --exit-code "$exit_code" --attempt "$attempt" --commit "$commit")
      echo "$output"
      [[ "$output" == *"accepted=True" ]] || accepted=false
    done
    if [[ -n "${GITHUB_OUTPUT:-}" ]]; then
      echo "accepted=$accepted" >> "$GITHUB_OUTPUT"
    fi
    ;;
  render)
    history=$2 output=$3 revision=$4
    autocal=$(mktemp)
    if git ls-remote --exit-code origin refs/heads/benchmark-history >/dev/null; then
      git fetch --depth=1 origin refs/heads/benchmark-history
      git show FETCH_HEAD:results.jsonl > "$autocal"
    fi
    python3 scripts/generate_physics_dashboard.py --revision "$revision" --output-dir "$output" \
      --additional-history "$history" --autocal-history "$autocal" --coverage-history
    rm -f "$autocal"
    ;;
  *)
    echo "usage: $0 candidate|render ..." >&2
    exit 2
    ;;
esac
