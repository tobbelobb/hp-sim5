#!/usr/bin/env bash
#
# Observe: this script assumes there's a ../hangprinter-org repo
# to copy files into and commit inside. If that repo isn't there
# then this script won't make sense.

set -euo pipefail

for video in hp5r.mp4 where-the-lines-meet.mp4 makers.mp4 homing-{hp3,hp4,hp5,guess,tuning}.mp4; do
  if [[ ! -s "hangprinter-org/images/${video}" ]]; then
    echo "ERROR: missing video hangprinter-org/images/${video}; aborting before build/rsync." >&2
    exit 1
  fi
done

npm run build:wasm
npx vite build --config vite.hangprinter-org.config.js

rsync -av --delete \
  --exclude='.git' \
  --exclude='.git/**' \
  --exclude='.github' \
  --exclude='.github/**' \
  --exclude='.well-known' \
  --exclude='.well-known/**' \
  --exclude='.gitlab-ci.yml' \
  --exclude='.htaccess' \
  --exclude='.gitignore' \
  --exclude='.DS_Store' \
  --exclude='robots.txt' \
  --exclude='sitemap.xml' \
  --exclude='site.webmanifest' \
  --exclude='favicon.ico' \
  --exclude='favicon-16x16.png' \
  --exclude='favicon-32x32.png' \
  --exclude='apple-touch-icon.png' \
  --exclude='android-chrome-192x192.png' \
  --exclude='android-chrome-512x512.png' \
  --exclude='safari-pinned-tab.svg' \
  --exclude='mstile-150x150.png' \
  --exclude='browserconfig.xml' \
  --exclude='LICENSE' \
  --exclude='README.md' \
  --exclude='/resources/dont_do_it.gcode' \
  --exclude='logo_orange.svg' \
  --exclude='logo_orange.svg' \
  --exclude='hangprinter4_small.jpeg' \
  dist-hangprinter-org/ ../hangprinter-org/

# Get latest commit message + short hash from hp-sim5, marked -dirty with uncommitted changes
COMMIT_HASH=$(git describe --always --dirty --exclude='*' --abbrev=6)
COMMIT_MSG=$(git log -1 --pretty=%B)
FULL_MSG="hp-sim5 ${COMMIT_HASH}: ${COMMIT_MSG}"

# Commit in hangprinter-org repo
cd ../hangprinter-org
git add .
git commit -m "$FULL_MSG" || echo "No changes to commit."
git push
