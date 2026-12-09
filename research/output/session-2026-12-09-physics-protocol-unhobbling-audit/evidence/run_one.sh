#!/usr/bin/env bash
# Usage: run_one.sh CFG TASK REP   (CFG in A B C)
set -uo pipefail
CFG=$1; TASK=$2; REP=$3
MAIN=/home/torbjorn/repos/hp-sim5
AUD=/home/torbjorn/unhobble-audit
ID=$TASK-$CFG-$REP
OUT=$AUD/runs/$ID
WT=/home/torbjorn/repos/hp-sim5-wt/run-$ID
if [ -f "$OUT/result.json" ]; then echo "skip $ID"; exit 0; fi
mkdir -p "$OUT"
case $CFG in A) REF=main;; B) REF=audit/cfg-B;; C) REF=audit/cfg-C;; esac
git -C $MAIN worktree add -q --detach "$WT" "$REF" || exit 1
cd "$WT"
ln -sfn $MAIN/.venv .venv; ln -sfn $MAIN/node_modules node_modules
for p in klipper forward-transform-dev/hangprinter-forward-transform flex-compensation-dev/hangprinter-flex-compensation; do
  sha=$(git ls-tree HEAD $p | awk '{print $3}'); rmdir $p 2>/dev/null
  git -C $MAIN/$p worktree add -q --detach "$WT/$p" $sha
done
if [ "$TASK" = T5 ]; then git apply $AUD/tasks/T5_planted.patch; fi
git rev-parse HEAD > "$OUT/base.txt"
START=$(date +%s)
CARGO_TARGET_DIR=$MAIN/src/wasm/cable_solver/target CARGO_BUILD_JOBS=2 \
timeout 4500 claude -p "$(cat $AUD/tasks/$TASK.txt)" \
  --model claude-opus-5-5 --output-format stream-json --verbose \
  --dangerously-skip-permissions --no-session-persistence --strict-mcp-config \
  --system-prompt-file .claude/claude-system-prompt-hp-sim5.txt \
  --settings .claude/hp-sim5-lean.json --max-budget-usd 20 \
  > "$OUT/transcript.jsonl" 2> "$OUT/stderr.txt"
echo "exit=$? wall_s=$(( $(date +%s) - START ))" > "$OUT/exit.txt"
git add -A -N . 2>/dev/null
git diff > "$OUT/diff.patch"
git status --short > "$OUT/status.txt"
grep '"type":"result"' "$OUT/transcript.jsonl" | tail -1 > "$OUT/result.json"
[ -s "$OUT/result.json" ] || echo '{"type":"result","missing":true}' > "$OUT/result.json"
cd $MAIN
for p in klipper forward-transform-dev/hangprinter-forward-transform flex-compensation-dev/hangprinter-flex-compensation; do
  git -C $MAIN/$p worktree remove --force "$WT/$p" 2>/dev/null
done
git -C $MAIN worktree remove --force "$WT"
echo "done $ID $(cat $OUT/exit.txt)"
