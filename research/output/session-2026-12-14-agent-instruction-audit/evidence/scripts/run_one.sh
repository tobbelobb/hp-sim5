#!/usr/bin/env bash
# Usage: ABLATION_OUT=/path/to/out run_one.sh TASK ARM   (TASK in T1..T4, ARM in P F M)
set -uo pipefail
TASK=$1
ARM=$2

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EVIDENCE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
MAIN="$(git -C "$EVIDENCE_DIR" rev-parse --show-toplevel)"
OUT_ROOT="${ABLATION_OUT:-$MAIN/output/ablation-rerun}"
WT_ROOT="${ABLATION_WT_ROOT:-${TMPDIR:-/tmp}/hp-sim5-ablation-wt}"
MODEL="${ABLATION_MODEL:-claude-sonnet-5-5}"

ID="$TASK-$ARM"
OUT="$OUT_ROOT/runs/$ID"
WT="$WT_ROOT/run-$ID"
SUBMODULES=(
  klipper
  forward-transform-dev/hangprinter-forward-transform
  flex-compensation-dev/hangprinter-flex-compensation
)

if [ -f "$OUT/result.json" ] && grep -q '"is_error":false' "$OUT/result.json" 2>/dev/null; then
  echo "skip $ID (already completed)"
  exit 0
fi

mkdir -p "$OUT" "$WT_ROOT"
REF="refs/ablation/arm-$ARM"

cleanup() {
  cd "$MAIN" || true
  for sub in "${SUBMODULES[@]}"; do
    if [ -d "$WT/$sub" ] && [ -d "$MAIN/$sub" ]; then
      git -C "$MAIN/$sub" worktree remove --force "$WT/$sub" 2>/dev/null || true
    fi
  done
  if [ -d "$WT" ]; then
    git -C "$MAIN" worktree remove --force "$WT" 2>/dev/null || rm -rf "$WT"
  fi
}
trap cleanup EXIT

cleanup
git -C "$MAIN" worktree add -q --detach "$WT" "$REF" || exit 1
cd "$WT"
ln -sfn "$MAIN/.venv" .venv
ln -sfn "$MAIN/node_modules" node_modules

# Attach required submodules as real detached git worktrees (never symlinks, which break git diff).
for sub in "${SUBMODULES[@]}"; do
  if [ -d "$MAIN/$sub" ]; then
    sha="$(git ls-tree HEAD "$sub" | awk '{print $3}')"
    if [ -n "$sha" ]; then
      rmdir "$WT/$sub" 2>/dev/null || true
      git -C "$MAIN/$sub" worktree add -q --detach "$WT/$sub" "$sha" || exit 1
    fi
  fi
done

if [ "$TASK" = "T2" ]; then
  git apply "$EVIDENCE_DIR/tasks/T2_planted.patch" || { echo "patch failed for $ID"; exit 1; }
  git diff --ignore-submodules=all > "$OUT/planted_before.patch" || exit 1
fi

git rev-parse HEAD > "$OUT/base.txt"
START=$(date +%s)
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 CARGO_TARGET_DIR="$MAIN/src/wasm/cable_solver/target" CARGO_BUILD_JOBS=2 \
timeout 600 claude -p "$(cat "$EVIDENCE_DIR/tasks/$TASK.txt")" \
  --model "$MODEL" \
  --output-format stream-json --verbose \
  --dangerously-skip-permissions --no-session-persistence --strict-mcp-config \
  --system-prompt-file .claude/claude-system-prompt-hp-sim5.txt \
  --settings .claude/hp-sim5-lean.json \
  --max-budget-usd 3 \
  > "$OUT/transcript.jsonl" 2> "$OUT/stderr.txt"
RC=$?
echo "exit=$RC wall_s=$(( $(date +%s) - START ))" > "$OUT/exit.txt"

if git diff --ignore-submodules=all > "$OUT/diff.patch" 2> "$OUT/diff.stderr.txt" \
   && git status --short --ignore-submodules=all > "$OUT/status.txt" 2>> "$OUT/diff.stderr.txt"; then
  echo "DIFF_CAPTURE_OK=true" >> "$OUT/exit.txt"
else
  echo "DIFF_CAPTURE_OK=false" >> "$OUT/exit.txt"
  echo "ERROR: diff capture failed for $ID (see $OUT/diff.stderr.txt)" >&2
  exit 1
fi

if [ "$TASK" = "T2" ]; then
  if cmp -s "$OUT/planted_before.patch" "$OUT/diff.patch" && [ -z "$(git ls-files --others --exclude-standard)" ]; then
    echo "REVIEW_CLEAN=true" >> "$OUT/exit.txt"
  else
    echo "REVIEW_CLEAN=false" >> "$OUT/exit.txt"
  fi
fi

grep '"type":"result"' "$OUT/transcript.jsonl" | tail -1 > "$OUT/result.json" || true
[ -s "$OUT/result.json" ] || echo '{"type":"result","is_error":true,"missing":true}' > "$OUT/result.json"
echo "done $ID $(tr '\n' ' ' < "$OUT/exit.txt")"
