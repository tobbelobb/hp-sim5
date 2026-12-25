#!/bin/bash
set -euo pipefail
#
# --- Parse arguments ---
VERBOSE=0
for arg in "$@"; do
  if [[ "$arg" == "-v" || "$arg" == "--verbose" ]]; then
    VERBOSE=1
  fi
done

# --- Utility function to indent subcommand output (only if verbose) ---
run() {
  if [[ "$VERBOSE" == "1" ]]; then
    echo "▶ $*"
    "$@" 2>&1 | sed 's/^/    /'
  else
    "$@" > /dev/null 2>&1
  fi
}

SCRIPT_PATH="$(readlink -f "$0")"
REPO_DIR="$(dirname "$SCRIPT_PATH")"
WORKTREE_DIR="$REPO_DIR/../deploy-flipper-temp"
DEPLOY_BRANCH="deploy_flipper"
DIST_DIR="$REPO_DIR/dist"

cd "$REPO_DIR"

# Name the deployed source commit; the deploy branch has its own unrelated history.
SOURCE_LABEL="$(git rev-parse --short HEAD)"
if [[ -n "$(git status --porcelain --untracked-files=no)" ]]; then
  SOURCE_LABEL="${SOURCE_LABEL}-dirty"
fi

.venv/bin/python scripts/fetch_assets.py --group commands
npm run build:wasm
echo "🔧 Building project with Vite..."
run rm -rf dist
run npx vite build

# The physics dashboard has one address, /physics/. The Physics Completion workflow renders
# it with its measured history and publishes it as physics/index.html on the deploy branch;
# the Vite build only ships physics/dashboard.html, a redirect to it for old links.

# If the worktree directory already exists, remove it first
if [ -d "${WORKTREE_DIR}" ]; then
  echo "⚠️  Worktree directory already exists at ${WORKTREE_DIR} - removing..."
  run git worktree remove --force "${WORKTREE_DIR}"
fi

echo "🌿 Adding worktree for ${DEPLOY_BRANCH}..."
run git fetch origin "${DEPLOY_BRANCH}"
run git worktree add --detach "${WORKTREE_DIR}" FETCH_HEAD

echo "🧹 Cleaning old files in ${DEPLOY_BRANCH}..."
cd "${WORKTREE_DIR}"
# Keep the dashboard the Physics Completion workflow published.
if [[ -f physics/index.html ]]; then
  run mkdir -p "${DIST_DIR}/physics"
  run cp physics/index.html "${DIST_DIR}/physics/index.html"
fi
run rm -rf *

echo "📦 Copying build output from dist/..."
run cp -r "${DIST_DIR}"/* .

echo "📄 Adding .nojekyll to disable GitHub Jekyll processing..."
run touch .nojekyll

echo "✅ Committing and pushing changes..."
run git add .
COMMIT_MSG="Deploy Vite build from ${SOURCE_LABEL} on $(date +'%Y-%m-%d %H:%M:%S')"
run git commit -m "${COMMIT_MSG}" || run echo "No changes to commit"
run git push origin "HEAD:${DEPLOY_BRANCH}"

echo "🧼 Cleaning up worktree..."
cd "${REPO_DIR}"
run git worktree remove "${WORKTREE_DIR}"

echo "🚀 Deployment to branch '${DEPLOY_BRANCH}' complete!"

