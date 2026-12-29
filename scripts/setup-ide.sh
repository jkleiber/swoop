#!/usr/bin/env bash
# Prepares everything a clangd-based editor needs: the clang tools in .tools/clang, the
# downloaded C++ libraries, and build/compile_commands.json. Safe to run again at any time;
# it takes about a second when nothing has changed.
set -euo pipefail
cd "$(dirname "$0")/.."

# Reinstall when the pinned versions may have changed.
if [ ! -e .tools/clang/.installed ] || [ scripts/setup-clang-tools.sh -nt .tools/clang/.installed ]; then
  ./scripts/setup-clang-tools.sh
fi

# Without the preset, a build folder set to Debug stays that way.
cmake -S . -B build
