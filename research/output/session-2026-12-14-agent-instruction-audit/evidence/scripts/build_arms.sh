#!/usr/bin/env bash
# Build reproducible detached git refs (refs/ablation/arm-{P,F,M}) on any checkout.
# Usage: build_arms.sh [BASE_REF] [CANDIDATE_REF]
#   BASE_REF      Pre-audit instruction commit (default: 35d7d9945d757ce3525f22555d4cb66cc09e761c)
#   CANDIDATE_REF Post-audit commit to use as arm-F (default: HEAD)
set -euo pipefail

MAIN="$(git rev-parse --show-toplevel)"
BASE_REF="${1:-35d7d9945d757ce3525f22555d4cb66cc09e761c}"
CANDIDATE_REF="${2:-HEAD}"
BASE_HEAD="$(git -C "$MAIN" rev-parse --verify "$BASE_REF^{commit}")"
CAND_HEAD="$(git -C "$MAIN" rev-parse --verify "$CANDIDATE_REF^{commit}")"
TREE_F="$(git -C "$MAIN" rev-parse "$CAND_HEAD^{tree}")"

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

# 1. arm-F: candidate post-audit tree
COMMIT_F="$(git -C "$MAIN" commit-tree "$TREE_F" -p "$CAND_HEAD" -m "ablation: arm-F (post-audit streamlined instructions)")"
git -C "$MAIN" update-ref refs/ablation/arm-F "$COMMIT_F"

# 2. arm-P: post-audit code/tests + pre-audit instruction surfaces from BASE_HEAD
export GIT_INDEX_FILE="$TMP_DIR/idx-P"
git -C "$MAIN" read-tree "$TREE_F"
git -C "$MAIN" rm -q --cached --ignore-unmatch .github/pull_request_template.md
for path in AGENTS.md CLAUDE.md OSSIFICATION.md physics/README.md research-program/README.md skills-lock.json .gitignore; do
  git -C "$MAIN" ls-tree "$BASE_HEAD" -- "$path" | git -C "$MAIN" update-index --index-info
done
git -C "$MAIN" ls-tree -r "$BASE_HEAD" -- .agents/skills .claude/skills research-program/learned-wisdom \
  | git -C "$MAIN" update-index --index-info
TREE_P="$(git -C "$MAIN" write-tree)"
COMMIT_P="$(git -C "$MAIN" commit-tree "$TREE_P" -p "$CAND_HEAD" -m "ablation: arm-P (pre-audit instructions on post-audit code)")"
git -C "$MAIN" update-ref refs/ablation/arm-P "$COMMIT_P"

# 3. arm-M: post-audit code/tests + empty AGENTS.md/CLAUDE.md + no repo-specific skills or PR template
export GIT_INDEX_FILE="$TMP_DIR/idx-M"
git -C "$MAIN" read-tree "$TREE_F"
EMPTY_BLOB="$(printf '' | git -C "$MAIN" hash-object -w --stdin)"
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
TREE_M="$(git -C "$MAIN" write-tree)"
COMMIT_M="$(git -C "$MAIN" commit-tree "$TREE_M" -p "$CAND_HEAD" -m "ablation: arm-M (zero AGENTS.md + no repo skills on post-audit code)")"
git -C "$MAIN" update-ref refs/ablation/arm-M "$COMMIT_M"

echo "Built ablation refs from candidate=$CAND_HEAD base=$BASE_HEAD:"
echo "  arm-P: $COMMIT_P"
echo "  arm-F: $COMMIT_F"
echo "  arm-M: $COMMIT_M"
