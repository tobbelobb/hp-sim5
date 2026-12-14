#!/usr/bin/env bash
set -euo pipefail

MAIN=/home/torbjorn/repos/hp-sim5
BASE_HEAD=$(git -C "$MAIN" rev-parse HEAD)
TMP_DIR=$(mktemp -d)
trap 'rm -rf "$TMP_DIR"' EXIT

# 1. Snapshot exact current post-audit working tree as arm-F (without touching real index)
export GIT_INDEX_FILE="$TMP_DIR/idx-F"
git -C "$MAIN" read-tree HEAD
# Stage all tracked modifications/deletions plus our new files
git -C "$MAIN" add -u
git -C "$MAIN" add tests/python/test_agent_instructions.py .github/pull_request_template.md
TREE_F=$(git -C "$MAIN" write-tree)
COMMIT_F=$(git -C "$MAIN" commit-tree "$TREE_F" -p "$BASE_HEAD" -m "ablation: arm-F (post-audit streamlined instructions)")
git -C "$MAIN" update-ref refs/ablation/arm-F "$COMMIT_F"

# 2. Build arm-P: post-audit code/tests + pre-audit instruction files from BASE_HEAD
export GIT_INDEX_FILE="$TMP_DIR/idx-P"
git -C "$MAIN" read-tree "$TREE_F"
git -C "$MAIN" rm -q --cached --ignore-unmatch .github/pull_request_template.md
# Restore pre-audit instruction surfaces from BASE_HEAD into this temp index
for path in AGENTS.md CLAUDE.md OSSIFICATION.md physics/README.md research-program/README.md skills-lock.json .gitignore; do
  git -C "$MAIN" ls-tree "$BASE_HEAD" -- "$path" | git -C "$MAIN" update-index --index-info
done
git -C "$MAIN" ls-tree -r "$BASE_HEAD" -- .agents/skills .claude/skills research-program/learned-wisdom | git -C "$MAIN" update-index --index-info
TREE_P=$(git -C "$MAIN" write-tree)
COMMIT_P=$(git -C "$MAIN" commit-tree "$TREE_P" -p "$BASE_HEAD" -m "ablation: arm-P (pre-audit instructions on post-audit code)")
git -C "$MAIN" update-ref refs/ablation/arm-P "$COMMIT_P"

# 3. Build arm-M: post-audit code/tests + empty AGENTS.md/CLAUDE.md + no repo-specific skills or PR template
export GIT_INDEX_FILE="$TMP_DIR/idx-M"
git -C "$MAIN" read-tree "$TREE_F"
EMPTY_BLOB=$(printf '' | git -C "$MAIN" hash-object -w --stdin)
git -C "$MAIN" update-index --cacheinfo 100644 "$EMPTY_BLOB" AGENTS.md
git -C "$MAIN" update-index --cacheinfo 100644 "$EMPTY_BLOB" CLAUDE.md
git -C "$MAIN" rm -q --cached --ignore-unmatch \
  .github/pull_request_template.md \
  .agents/skills/experiment-lookup/SKILL.md \
  .agents/skills/research-corpus/SKILL.md \
  .agents/skills/research-program/SKILL.md \
  .agents/skills/research-program/agents/openai.yaml \
  .claude/skills/experiment-lookup \
  .claude/skills/research-corpus \
  .claude/skills/research-program
TREE_M=$(git -C "$MAIN" write-tree)
COMMIT_M=$(git -C "$MAIN" commit-tree "$TREE_M" -p "$BASE_HEAD" -m "ablation: arm-M (zero AGENTS.md + no repo skills on post-audit code)")
git -C "$MAIN" update-ref refs/ablation/arm-M "$COMMIT_M"

echo "Built ablation refs:"
echo "  arm-P: $COMMIT_P"
echo "  arm-F: $COMMIT_F"
echo "  arm-M: $COMMIT_M"
