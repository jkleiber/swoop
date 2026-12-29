#!/usr/bin/env bash
# Makes git run .githooks/pre-commit before each commit in this clone. Undo with `git config --unset core.hooksPath`.
set -euo pipefail
cd "$(dirname "$0")/.."

current=$(git config core.hooksPath || true)
if [ -n "$current" ] && [ "$current" != .githooks ]; then
  echo "git already uses the hooks in $current. Nothing was changed." >&2
  exit 1
fi
git config core.hooksPath .githooks
