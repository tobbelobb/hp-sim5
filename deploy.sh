#!/usr/bin/env bash
# Publish the committed main site and the latest physics dashboard together.
set -euo pipefail
cd "$(dirname "$0")"
if [[ -n "$(git status --porcelain --untracked-files=no)" ||
      "$(git rev-parse HEAD)" != "$(git ls-remote --exit-code origin refs/heads/main | cut -f1)" ]]; then
  echo 'Publish from a clean checkout of the current origin/main. Push any changes first.' >&2
  exit 1
fi
gh workflow run pages.yml --ref main
