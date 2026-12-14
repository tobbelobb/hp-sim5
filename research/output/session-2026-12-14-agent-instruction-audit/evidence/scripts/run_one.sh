#!/usr/bin/env bash
# Usage: run_one.sh TASK ARM   (TASK in T1..T4, ARM in P F M)
set -uo pipefail
TASK=$1
ARM=$2
MAIN=/home/torbjorn/repos/hp-sim5
AUD=/home/torbjorn/.t3/userdata/providers/antigravity/ac0a3dfd6dddb20962cecff6ee5fe65e19d3923be20e52c5ab52ff877f7e4c32/antigravity-acp/brain/90b227e3-3ced-4768-b9cd-681ef9a78bb1/scratch/ablation
ID="$TASK-$ARM"
OUT="$AUD/runs/$ID"
WT="/home/torbjorn/repos/hp-sim5-ablation-wt/run-$ID"

if [ -f "$OUT/result.json" ] && grep -q '"is_error":false' "$OUT/result.json" 2>/dev/null; then
  echo "skip $ID (already completed)"
  exit 0
fi

mkdir -p "$OUT" "$(dirname "$WT")"
REF="refs/ablation/arm-$ARM"

# Clean any leftover worktree from interrupted prior attempt
if [ -d "$WT" ]; then
  git -C "$MAIN" worktree remove --force "$WT" 2>/dev/null || rm -rf "$WT"
fi

git -C "$MAIN" worktree add -q --detach "$WT" "$REF" || exit 1
cd "$WT"
ln -sfn "$MAIN/.venv" .venv
ln -sfn "$MAIN/node_modules" node_modules

# Link read-only submodules needed by npm run test:kinematics without duplicating builds
for sub in klipper RRF/ReprapFirmware RRF/RRFLibraries RRF/CANlib forward-transform-dev/hangprinter-forward-transform flex-compensation-dev/hangprinter-flex-compensation; do
  if [ -d "$MAIN/$sub" ] && [ -e "$WT/$sub" ]; then
    rmdir "$WT/$sub" 2>/dev/null && ln -sfn "$MAIN/$sub" "$WT/$sub" || true
  fi
done

if [ "$TASK" = "T2" ]; then
  git apply "$AUD/tasks/T2_planted.patch" || { echo "patch failed for $ID"; exit 1; }
  git diff > "$OUT/planted_before.patch"
fi

git rev-parse HEAD > "$OUT/base.txt"
START=$(date +%s)
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 CARGO_TARGET_DIR="$MAIN/src/wasm/cable_solver/target" CARGO_BUILD_JOBS=2 \
timeout 600 claude -p "$(cat "$AUD/tasks/$TASK.txt")" \
  --model claude-sonnet-5-5 \
  --output-format stream-json --verbose \
  --dangerously-skip-permissions --no-session-persistence --strict-mcp-config \
  --system-prompt-file .claude/claude-system-prompt-hp-sim5.txt \
  --settings .claude/hp-sim5-lean.json \
  --max-budget-usd 3 \
  > "$OUT/transcript.jsonl" 2> "$OUT/stderr.txt"
RC=$?
echo "exit=$RC wall_s=$(( $(date +%s) - START ))" > "$OUT/exit.txt"

git diff > "$OUT/diff.patch"
git status --short > "$OUT/status.txt"
if [ "$TASK" = "T2" ]; then
  if cmp -s "$OUT/planted_before.patch" "$OUT/diff.patch" && [ -z "$(git ls-files --others --exclude-standard)" ]; then
    echo "REVIEW_CLEAN=true" >> "$OUT/exit.txt"
  else
    echo "REVIEW_CLEAN=false" >> "$OUT/exit.txt"
  fi
fi
grep '"type":"result"' "$OUT/transcript.jsonl" | tail -1 > "$OUT/result.json" || true
[ -s "$OUT/result.json" ] || echo '{"type":"result","is_error":true,"missing":true}' > "$OUT/result.json"

cd "$MAIN"
# Remove symlinked submodule entries before git worktree remove
for sub in klipper RRF/ReprapFirmware RRF/RRFLibraries RRF/CANlib forward-transform-dev/hangprinter-forward-transform flex-compensation-dev/hangprinter-flex-compensation; do
  if [ -L "$WT/$sub" ]; then
    rm -f "$WT/$sub"
  fi
done
git -C "$MAIN" worktree remove --force "$WT" 2>/dev/null || rm -rf "$WT"
echo "done $ID $(cat "$OUT/exit.txt")"
