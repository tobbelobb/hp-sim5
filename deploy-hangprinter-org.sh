#!/usr/bin/env bash
#
# Deploy the embedded hp-sim-3d simulator bundle and its runtime catalog assets
# into the standalone ../hangprinter-org static website repository.
# Website pages, CSS, JS, and media are maintained directly in ../hangprinter-org.

set -euo pipefail

cd "$(dirname "$0")"
if [[ ! -e "../hangprinter-org/.git" ]]; then
  echo "ERROR: ../hangprinter-org git repo not found; clone hangprinter-org next to hp-sim5 first." >&2
  exit 1
fi

UNCOMMITTED=$(git status --porcelain --untracked-files=no)
if [[ -n "$UNCOMMITTED" ]]; then
  echo "ERROR: hp-sim5 has uncommitted changes; commit or stash them before deploying:" >&2
  echo "$UNCOMMITTED" >&2
  exit 1
fi
git fetch origin main
if ! git merge-base --is-ancestor origin/main HEAD; then
  echo "ERROR: hp-sim5 lacks commits from origin/main; pull or merge them before deploying." >&2
  exit 1
fi

# Do not publish unrelated website work or overwrite edits under simulator paths.
check_site() {
  if [[ "$(git -C ../hangprinter-org branch --show-current)" != master ||
        -n "$(git -C ../hangprinter-org status --porcelain)" ]]; then
    echo "ERROR: ../hangprinter-org must be clean and on master." >&2
    exit 1
  fi
}
check_site
# Pick up website edits made in ../hangprinter-org so the push below is not rejected.
if ! git -C ../hangprinter-org pull --ff-only origin master; then
  echo "ERROR: could not fast-forward ../hangprinter-org; aborting before build/rsync." >&2
  exit 1
fi

# Ensure externalized RRF/Klipper catalog command streams are present and verified.
.venv/bin/python scripts/fetch_assets.py --group commands

npm run build:wasm
npx vite build --config vite.hangprinter-org.config.js

# Sync ONLY simulator directories so website HTML/CSS/images in ../hangprinter-org stay untouched.
check_site
if [[ "$(git -C ../hangprinter-org rev-parse HEAD)" != "$(git -C ../hangprinter-org rev-parse origin/master)" ]]; then
  echo "ERROR: publish local website commits separately before deploying the simulator." >&2
  exit 1
fi
synced=()
for dir in hp-sim-3d wasm usd_scenes gcode RRF_CAN_commands mcu_commands klipper RRF; do
  if [[ -d "dist-hangprinter-org/${dir}" ]]; then
    synced+=("$dir")
    mkdir -p "../hangprinter-org/${dir}"
    rsync -av --delete "dist-hangprinter-org/${dir}/" "../hangprinter-org/${dir}/"
  fi
done

COMMIT_HASH=$(git describe --always --dirty --exclude='*' --abbrev=6)
COMMIT_MSG=$(git log -1 --pretty=%B)
FULL_MSG="hp-sim5 ${COMMIT_HASH}: ${COMMIT_MSG}"

cd ../hangprinter-org
git add -- "${synced[@]}"
if git diff --cached --quiet; then
  echo "No changes to commit."
  exit 0
fi
git commit -m "$FULL_MSG" -- "${synced[@]}"
git push origin HEAD:master
