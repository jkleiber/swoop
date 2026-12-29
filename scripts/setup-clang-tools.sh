#!/usr/bin/env bash
# Installs pinned clang-format, clang-tidy and clangd into .tools/clang (git-ignored, no root needed).
# Needs uv, or Python 3 with venv. Run CMake again afterwards so that it finds them.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DIR="$ROOT/.tools/clang"
PACKAGES=(clang-format==18.1.8 clang-tidy==23.1.8 clangd==22.1.1)
if command -v uv > /dev/null; then
  uv venv --quiet --clear "$DIR"
  uv pip install --quiet --python "$DIR" "${PACKAGES[@]}"
else
  python3 -m venv --clear "$DIR"
  "$DIR/bin/pip" install --quiet --disable-pip-version-check "${PACKAGES[@]}"
fi
"$DIR/bin/clang-format" --version
"$DIR/bin/clang-tidy" --version
"$DIR/bin/clangd" --version
touch "$DIR/.installed"
