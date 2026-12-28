#!/usr/bin/env bash
# Installs a pinned Emscripten SDK into .tools/emsdk (git-ignored, no root needed).
set -euo pipefail
VERSION="${EMSDK_VERSION:-7.0.5}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DIR="$ROOT/.tools/emsdk"
if [ ! -d "$DIR" ]; then
  git clone --depth 1 --branch "$VERSION" https://github.com/emscripten-core/emsdk "$DIR"
fi
"$DIR/emsdk" install "$VERSION"
"$DIR/emsdk" activate "$VERSION"
