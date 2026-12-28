#!/usr/bin/env bash
# Builds the C++ core to WebAssembly for the visualizer. Uses emcmake from PATH,
# else the SDK installed by scripts/setup-emsdk.sh.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
if ! command -v emcmake >/dev/null; then
  [ -f "$ROOT/.tools/emsdk/emsdk_env.sh" ] || { echo "Run scripts/setup-emsdk.sh first." >&2; exit 1; }
  EMSDK_QUIET=1 source "$ROOT/.tools/emsdk/emsdk_env.sh"
fi
emcmake cmake -S "$ROOT" -B "$ROOT/build-wasm" -DCMAKE_BUILD_TYPE=Release
cmake --build "$ROOT/build-wasm" --parallel
