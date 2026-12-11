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
#   physics_publish.sh preview OUTPUT_DIR
#       Render the current checkout with both published histories, without pushing anything.
#   physics_publish.sh history-worktree DIR
#       Check out physics-benchmark-history (or start it) as a worktree in DIR.
#   physics_publish.sh push-history DIR MESSAGE
#       Commit measurements.json and dashboard.* in DIR when changed and push the branch.
#   physics_publish.sh pages DASHBOARD.html
#       Publish physics/index.html and the old URL's redirect, then request a Pages build.
#   physics_publish.sh record RESULT_DIR ATTEMPT COMMIT
#       Append measurements to physics-benchmark-history without a concurrency group:
#       fetch the tip, append, push, and start again from the new tip if another
#       writer pushed first. Recording is never queued behind or cancelled by a render.
#   physics_publish.sh publish-dashboard REVISION
#       Render from the latest histories, store the dashboard beside them (with the same
#       retry) and publish it to Pages. Replaceable: a newer render supersedes it.
set -euo pipefail
cd "$(dirname "$0")/.."

fetch_history() {
  local branch=$1 file=$2 dest=$3 ref revision
  ref=$(git ls-remote --exit-code origin "refs/heads/$branch") || return
  read -r revision _ <<< "$ref"
  if ! git cat-file -e "$revision:$file" 2>/dev/null; then
    git fetch --no-write-fetch-head --depth=1 origin "$revision" || return 1
  fi
  git show "$revision:$file" > "$dest"
}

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
  render|preview)
    scratch=$(mktemp -d)
    trap 'rm -rf "$scratch"' EXIT
    if [[ $1 == preview ]]; then
      history=$scratch/measurements.json output=$2 revision=$(git rev-parse HEAD)
      fetch_history physics-benchmark-history measurements.json "$history"
    else
      history=$2 output=$3 revision=$4
    fi
    autocal=$scratch/results.jsonl
    touch "$autocal"
    autocal_status=0
    fetch_history benchmark-history results.jsonl "$autocal" || autocal_status=$?
    if [[ $autocal_status != 0 && ( $autocal_status != 2 || $1 == preview ) ]]; then
      echo "Could not read the Autocal benchmark history." >&2
      exit 1
    fi
    python=.venv/bin/python
    [[ -x "$python" ]] || python=python3
    "$python" scripts/generate_physics_dashboard.py --revision "$revision" --output-dir "$output" \
      --additional-history "$history" --autocal-history "$autocal" --coverage-history
    ;;
  history-worktree)
    dir=$2
    if git ls-remote --exit-code origin refs/heads/physics-benchmark-history >/dev/null; then
      git fetch origin physics-benchmark-history
      git worktree add --detach "$dir" FETCH_HEAD
    else
      git worktree add --orphan -b physics-benchmark-history "$dir"
    fi
    ;;
  push-history)
    dir=$2 message=$3
    git -C "$dir" add measurements.json $(cd "$dir" && ls dashboard.* 2>/dev/null)
    if ! git -C "$dir" diff --cached --quiet; then
      git -C "$dir" -c user.name=github-actions -c user.email=github-actions@github.com commit -q -m "$message"
    fi
    git -C "$dir" push origin HEAD:refs/heads/physics-benchmark-history
    ;;
  pages)
    page=$(realpath "$2")
    for try in 1 2 3 4 5; do
      site=$(mktemp -d)/site
      git fetch --depth=1 origin deploy_flipper
      git worktree add --detach --no-checkout "$site" FETCH_HEAD
      git -C "$site" sparse-checkout set --no-cone /physics/index.html /physics/dashboard.html
      git -C "$site" checkout -q
      install -D "$page" "$site/physics/index.html"
      install -Dm644 physics/dashboard.html "$site/physics/dashboard.html"
      git -C "$site" add physics/index.html physics/dashboard.html
      pushed=true
      if ! git -C "$site" diff --cached --quiet; then
        git -C "$site" -c user.name=github-actions -c user.email=github-actions@github.com \
          commit -q -m "Publish physics dashboard for $(git rev-parse HEAD)"
        git -C "$site" push origin HEAD:refs/heads/deploy_flipper || pushed=false
      fi
      git worktree remove --force "$site"
      [[ $pushed == true ]] && break
      [[ $try == 5 ]] && exit 1
      echo "deploy_flipper moved; publishing again ($try/5)" >&2
      sleep $((try * 5))
    done
    # Pushes made with GITHUB_TOKEN need an explicit branch-site rebuild.
    if [[ -n "${GITHUB_REPOSITORY:-}" ]]; then
      gh api --method POST "repos/$GITHUB_REPOSITORY/pages/builds" --silent
    fi
    ;;
  record)
    result_dir=$2 attempt=$3 commit=$4
    for try in 1 2 3 4 5; do
      dir=$(mktemp -d)/history
      "$0" history-worktree "$dir" >/dev/null
      # Appending to a fresh tip never duplicates rows: each attempt is recorded once per tip.
      "$0" candidate "$result_dir" "$dir/measurements.json" "$attempt" "$commit"
      if "$0" push-history "$dir" "Physics measurements for $commit"; then
        git worktree remove --force "$dir"
        exit 0
      fi
      git worktree remove --force "$dir"
      echo "physics-benchmark-history moved; retrying from its new tip ($try/5)" >&2
      sleep $((try * 5))
    done
    exit 1
    ;;
  publish-dashboard)
    revision=$2
    for try in 1 2 3 4 5; do
      dir=$(mktemp -d)/history
      "$0" history-worktree "$dir" >/dev/null
      "$0" render "$dir/measurements.json" "$dir" "$revision"
      if "$0" push-history "$dir" "Render physics dashboard for $revision"; then
        cp "$dir"/dashboard.* "${PHYSICS_DASHBOARD_OUT:-$(dirname "$dir")}/" 2>/dev/null || true
        "$0" pages "$dir/dashboard.html"
        git worktree remove --force "$dir"
        exit 0
      fi
      git worktree remove --force "$dir"
      echo "physics-benchmark-history moved; rendering again from its new tip ($try/5)" >&2
      sleep $((try * 5))
    done
    exit 1
    ;;
  *)
    echo "usage: $0 candidate|render|preview|record|publish-dashboard|history-worktree|push-history|pages ..." >&2
    exit 2
    ;;
esac
